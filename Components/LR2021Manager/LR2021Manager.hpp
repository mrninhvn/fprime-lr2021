// ======================================================================
// \title  LR2021Manager.hpp
// \author v.ninhdh4
// \brief  hpp file for LR2021Manager component implementation class
//
// F Prime manager for the Semtech LR2021 (LR20xx) transceivers. One
// component instance manages both radio modules of the board on the shared
// SPI bus (each module has its own chip select and GPIO set). It owns the
// lr20xx_driver C driver; the driver's opaque context pointer is a
// RadioSlot, which carries the manager back-pointer plus the radio index,
// so the HAL bridge (LR2021Hal.cpp) can reach the right SPI/GPIO ports.
// ======================================================================

#ifndef LR2021_LR2021Manager_HPP
#define LR2021_LR2021Manager_HPP

#include "Components/LR2021Manager/LR2021ManagerComponentAc.hpp"

#include <Fw/Types/BasicTypes.hpp>
#include <Os/RawTime.hpp>
#include <Os/Task.hpp>
#include <Os/Console.hpp>
#include <Fw/Types/String.hpp>

// Console debug lines (DEBUG()) and per-packet hex dumps (logHex): 1 = on, 0 = off.
// Off for throughput: at S-band rates each line costs ~4 ms on the 115200-baud console.
#define DEBUG_CONSOLE 0

#if DEBUG_CONSOLE
#define DEBUG(msg, ...) do { \
    char _dbg_buf[128]; \
    snprintf(_dbg_buf, sizeof(_dbg_buf), "[LR2021] %s: " msg "\n", __func__, ##__VA_ARGS__); \
    Fw::String _dbg_str(_dbg_buf); \
    Os::Console::write(_dbg_str); \
} while(0)
#else
#define DEBUG(msg, ...) do { } while(0)
#endif

namespace LR2021 {

class LR2021Manager final : public LR2021ManagerComponentBase {
  public:
    //! Maximum size of a single SPI transaction issued by the HAL, in bytes.
    //! Large enough for a command header plus a full 256-byte FIFO transfer.
    static constexpr FwSizeType HAL_BUFFER_SIZE = 512;

    //! Chip TX FIFO capacity: the 1024-byte FIFO set up in radioInit holds
    //! 1020 bytes (the default 256-byte one saturated at 255 on FW 0x18).
    static constexpr FwSizeType TX_FIFO_SIZE = 1020;

    //! Largest FLRC burst frame: the frame on the air and the staged one
    //! must fit in the TX FIFO together.
    static constexpr FwSizeType BURST_FRAME_MAX = TX_FIFO_SIZE / 2;

    //! Minimum interval between die-temperature reads of a radio. The read
    //! (MU ADC conversion, ~210 us) sits on the TX->RX turnaround of every
    //! frame, so it is rate-limited instead of done per frame.
    static constexpr U32 TEMP_PUBLISH_PERIOD_US = 1000000;

    //! Default time to wait for the BUSY line to go low, in microseconds.
    static constexpr U32 BUSY_TIMEOUT_US = 100000;

    //! Number of radio modules managed by this component.
    static constexpr FwIndexType NUM_RADIOS = 2;

    //! Route-table target meaning "send out the byte-stream driver (UART)"
    //! instead of a radio. One past the last radio index.
    static constexpr FwIndexType UART_RADIO = NUM_RADIOS;

    //! Route-table target meaning "send out sdrOut (the SDR)". One past UART.
    static constexpr FwIndexType SDR_RADIO = UART_RADIO + 1;

    //! Route-table target meaning "send out hostOut (the host OBC)". One past SDR.
    static constexpr FwIndexType HOST_RADIO = SDR_RADIO + 1;

    //! Route-table target meaning "do not send": frames are discarded. One past HOST.
    static constexpr FwIndexType DISABLED_RADIO = HOST_RADIO + 1;

    //! Band of a frequency: the HF RX path / PA from 1 GHz up, the LF ones
    //! below (the split fskInit / flrcInit make). One band per mode: the TX
    //! and RX frequencies of a radio must be in the same one.
    static bool isHfBand(U32 freq_hz) { return freq_hz >= 1000000000U; }

    //! Number of synchronous send retries on the byte-stream driver.
    static constexpr FwIndexType UART_RETRY_LIMIT = 3;

    //! Largest BER-test payload, in bytes (max of the FSK / FLRC payloads).
    static constexpr U16 BER_MAX_PAYLOAD = 511;

    //! Upper bound on the BER-test packet count (keeps the bit tallies within
    //! U32: BER_MAX_PACKETS * BER_MAX_PAYLOAD * 8 < 2^32).
    static constexpr U32 BER_MAX_PACKETS = 1000000;

    //! Grace period after the last BER packet is sent, letting stragglers
    //! arrive before the result is tallied, in milliseconds.
    static constexpr U32 BER_DRAIN_MS = 2000;

    //! RadioBerTest tx_radio / rx_radio value for a far end outside this
    //! component (the ground SDR modem): only the other side is driven here.
    static constexpr FwIndexType BER_EXTERNAL = 255;

    //! Receive-only BER test (tx_radio = BER_EXTERNAL): how long to wait for
    //! the first packet before giving up, in milliseconds.
    static constexpr U32 BER_RX_START_TIMEOUT_MS = 30000;

    //! Period of the Ber* telemetry while a test runs, in milliseconds.
    static constexpr U32 BER_TLM_PERIOD_MS = 1000;

    // ----------------------------------------------------------------------
    // Radio-level types
    // ----------------------------------------------------------------------

    //! Active modulation / packet engine of one radio. CW is a bench-test
    //! state (unmodulated carrier, no packet engine): run()/dataIn treat it
    //! like NONE (service/TX no-ops via their switch default), so a radio
    //! holding a carrier never gets IRQ-serviced or handed a downlink frame.
    enum class RadioMode { NONE, FLRC, FSK, CW };

    //! Destination for received (uplink) packets.
    //!   DATA_OUT: the Svc.Com dataOut port (frame accumulator / deframer);
    //!             the flight default.
    //!   UART:     straight out drvSendOut to the byte-stream (UART) driver,
    //!             raw, for a ground relay that pipes radio RX to a host GDS.
    enum class RxSink { DATA_OUT, UART };

    //! Radio module populated on an SPI slot. The modules differ in
    //! clocking (NiceRF: chip-supplied TCXO; RY42F: crystal) and in their
    //! DIO map (IRQ pad and RF-switch tree), so radioInit() branches on it.
    enum class ModuleType { NICERF, RY42F };

    //! CCSDS role of a node on the FSK channel. The spacecraft sends TM
    //! frames on an ASM channel and receives TC frames as CLTUs
    //! (CCSDS 231.0-B); ground is the mirror image.
    enum class CcsdsRole { SPACECRAFT, GROUND };

    //! Listen-before-talk configuration of one radio (see the LBT section of
    //! LR2021Cfg.hpp). Link-aware carrier sense is always on; this selects the
    //! hardware CAD-LBT energy gate and the retry policy.
    struct LbtCfg {
        bool cadEnabled = false;  //!< Gate TX on the LR2021 RSSI CAD (exit mode TX)
        I16 thresholdDbm = -100;  //!< CAD busy threshold, dBm
        U32 listenUs = 5000;      //!< CAD listen window, us
        U16 backoffMinMs = 50;    //!< Random backoff range after a busy channel, ms
        U16 backoffMaxMs = 400;
        U8 maxAttempts = 8;       //!< Busy results per frame before it is sent anyway
        U16 turnaroundMs = 200;   //!< Listen-only gap after each own TX, ms (0 = none)
    };

    //! Per-radio state. A pointer to this struct is the lr20xx_driver
    //! context, so it carries the back-pointer needed by the C HAL bridge.
    struct RadioSlot {
        LR2021Manager* mgr = nullptr;  //!< Owning component (for the HAL)
        FwIndexType idx = 0;           //!< Radio index (selects the port set)
        ModuleType moduleType = ModuleType::NICERF;
        CcsdsRole ccsdsRole = CcsdsRole::SPACECRAFT;
        RadioMode mode = RadioMode::NONE;  //!< Set by the last successful setMode()
        bool poweredOff = false;  //!< Cut by RadioPower OFF: frames dropped, chip not accessed;
                                  //!< mode / freqHz / powerDbm are restored by POWER ON
        U32 freqHz = 0;      //!< Base RF frequency of the last setMode()
        U32 txFreqHz = 0;    //!< TX frequency override; 0 = use freqHz
        U32 rxFreqHz = 0;    //!< RX frequency override; 0 = use freqHz
        U32 progFreqHz = 0;  //!< RF frequency currently programmed on the chip
        Os::RawTime tempReadTime;  //!< Time of the last die-temperature read
        bool tempReadDone = false;  //!< tempReadTime is valid
        I8 powerDbm = 0;     //!< TX power of the last setMode()
        bool rxContinuous = false;  //!< Re-enter RX automatically after each packet
        bool txInFlight = false;    //!< TX (or CAD-LBT + TX) started, not yet finished
        Fw::Buffer workingBuffer;   //!< Frame being sent (in flight or held by LBT)
        ComCfg::FrameContext workingContext;  //!< Frame context of the in-flight TX
        bool relayFrame = false;    //!< workingBuffer came from relayIn: free it when
                                    //!< done (no dataReturnOut / comStatus credit)
        bool beaconFrame = false;   //!< workingBuffer wraps m_beaconFrame: nothing to
                                    //!< free, no dataReturnOut / comStatus credit
        Fw::Buffer pendingFramer;   //!< Framer frame that arrived while this slot sent a
                                    //!< beacon: sent by run() once the slot is free
        ComCfg::FrameContext pendingFramerContext;  //!< Frame context of pendingFramer

        // FLRC burst (LR2021_FLRC_BURST, see LR2021Cfg.hpp): once a framer frame
        // is keyed its buffer and credit go back at once; the next framer frame
        // is written into the TX FIFO behind it and keyed on TX_DONE.
        bool burstInFlight = false;    //!< On air: burst frame (buffer and credit already returned)
        bool burstStaged = false;      //!< Next burst frame waiting in the TX FIFO
        bool burstCreditHeld = false;  //!< Credit of the staged frame, granted when it is keyed
        FwSizeType burstLen = 0;       //!< Payload length of the burst frames
        bool burstEnabled = true;      //!< Burst allowed (RadioSetBurst; no effect without LR2021_FLRC_BURST)

        // Listen-before-talk (see LR2021Cfg.hpp)
        LbtCfg lbt;                 //!< Active LBT configuration
        bool lbtCustom = false;     //!< lbt set by command/topology (setMode keeps it)
        bool cadListening = false;  //!< CAD-LBT running: CAD_DONE pending
        bool txHeld = false;        //!< Channel busy: frame waits for txRetryTime
        Fw::Time txRetryTime;       //!< Earliest retry of the held frame
        U8 txAttempts = 0;          //!< Busy results seen for the current frame
        Fw::Time peerBusyUntil;     //!< Link-aware hold: peer frame on the air until then
        const char* busyCause = "";  //!< What held the last busy channel-access attempt
        Fw::Time txQuietUntil;      //!< Turnaround: no own TX before then (listen only)
        I16 noiseMinDbm = 0;        //!< Lowest idle RSSI in the current report window
        bool noiseValid = false;    //!< noiseMinDbm holds at least one sample
        Fw::Time noiseNextSample;   //!< Next idle-RSSI sample time
        Fw::Time noiseNextReport;   //!< End of the current noise report window

        // Timed PRBS9 TX test (RadioTxTest command). Non-blocking: the carrier
        // is keyed, then run() stops it and restores RX once the deadline
        // passes -- blocking the thread would overflow the async message queue.
        bool txTesting = false;                    //!< A timed test carrier is up on this slot
        Fw::Time txTestEnd;                        //!< Wall-clock deadline to stop it
        RadioMode txTestMode = RadioMode::NONE;    //!< Mode to restore when the test ends
        U32 txTestFreqHz = 0;                      //!< Frequency to restore
        I8 txTestPowerDbm = 0;                     //!< Power to restore
    };

    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct LR2021Manager object
    LR2021Manager(const char* const compName  //!< The component name
    );

    //! Destroy LR2021Manager object
    ~LR2021Manager();

  public:
    //! Handler implementation for dataIn (Svc.Com interface, async)
    //!
    //! Downlink frame to transmit; routed to a radio by context.comQueueIndex
    void dataIn_handler(FwIndexType portNum,
                        Fw::Buffer& data,
                        const ComCfg::FrameContext& context) override;

    //! Handler implementation for dataReturnIn (Svc.Com interface)
    //!
    //! Receives back ownership of buffers sent out on dataOut
    void dataReturnIn_handler(FwIndexType portNum,
                              Fw::Buffer& data,
                              const ComCfg::FrameContext& context) override;

  public:
    // ----------------------------------------------------------------------
    // Helpers used by the HAL bridge (LR2021Hal.cpp), per radio index
    // ----------------------------------------------------------------------

    //! Perform a full-duplex SPI transfer of \p len bytes on radio \p idx.
    //! \p tx and \p rx may point at the same or different buffers.
    //! \return true on success
    bool spiTransfer(FwIndexType idx, const U8* tx, U8* rx, U16 len);

    //! Toggle the active-low NRESET line of radio \p idx.
    void halReset(FwIndexType idx);

    //! Wake radio \p idx from sleep by generating a NSS edge + BUSY wait.
    //! \return true on success
    bool halWakeup(FwIndexType idx);

    //! Poll the BUSY line of radio \p idx until low or timeout.
    //! If no BUSY port is connected this returns true immediately.
    //! \return true when the radio is ready, false on timeout / error
    bool waitOnBusy(FwIndexType idx, U32 timeout_us = BUSY_TIMEOUT_US);

    //! Read the IRQ line of radio \p idx. Returns true when an IRQ is
    //! pending, or when no IRQ port is connected (callers then poll over SPI).
    bool irqPending(FwIndexType idx);

    //! Get chip version of radio \p idx (SPI sanity check).
    void chipVersion(FwIndexType idx);

    // ----------------------------------------------------------------------
    // Radio bring-up / selection (called from the topology and commands)
    // ----------------------------------------------------------------------

    //! Select the module type of radio \p idx. Call before radioInit().
    void setModuleType(FwIndexType idx, ModuleType type);

    //! Select the CCSDS role of radio \p idx on the FSK channel. Takes
    //! effect on the next TX/RX operation; call before setMode().
    void setCcsdsRole(FwIndexType idx, CcsdsRole role);

    //! Manually set the TX RF frequency of radio \p idx, in Hz. 0 (default)
    //! means "use the frequency passed to setMode". Keep it in the same band
    //! as setMode's frequency (the PA / RX path is selected once at init).
    //! Honored by both FSK and FLRC (retune before TX, back for RX).
    void setTxFreq(FwIndexType idx, U32 tx_freq_hz);

    //! Manually set the RX (rest) RF frequency of radio \p idx, in Hz.
    //! 0 (default) means "use the frequency passed to setMode".
    void setRxFreq(FwIndexType idx, U32 rx_freq_hz);

    //! Route downlink frames of ComQueue queue \p comQueueIndex to radio
    //! \p radioIdx. Unconfigured queue indices go to radio 0. Called from
    //! the topology (e.g. route the FILE buffer queue to the S-band radio).
    void setTxRoute(FwIndexType comQueueIndex, FwIndexType radioIdx);

    //! Enable TM framing in this component: the beacon frames built from
    //! beaconIn, and the egress frame-count ownership. \p scid / \p vcid are
    //! those of the F Prime TM frames (the framer's), \p frameSize the fixed
    //! TM frame size. From then on every TM frame of that SCID/VCID sent by
    //! this component (framer frames and beacons, any radio or UART) gets its
    //! master / virtual channel frame counts re-stamped in send order and its
    //! FECF recomputed, so beacons slot into one continuous count sequence.
    //! Without this call beaconIn drops every beacon and framer frames are
    //! sent untouched.
    void setTmFraming(U16 scid, U8 vcid, U16 frameSize);

    //! Select where received packets are forwarded: the Svc.Com dataOut port
    //! (RxSink::DATA_OUT, default / flight) or straight out the byte-stream
    //! (UART) driver via drvSendOut (RxSink::UART, ground relay). Call from the
    //! topology before RX starts.
    void setRxSink(RxSink sink);

    //! Override the listen-before-talk configuration of radio \p idx. Until
    //! this (or the RadioLbtConfig command) is used, each setMode() loads the
    //! defaults of the new mode (LBT_FSK_* / LBT_FLRC_* in LR2021Cfg.hpp).
    void setLbt(FwIndexType idx, const LbtCfg& cfg);

    //! The LR2021Cfg.hpp default LBT configuration of \p mode.
    static LbtCfg lbtDefaults(RadioMode mode);

    //! Initialize the chip of radio \p idx (clocks, DIO/RF-switch map for
    //! its module type, regulator).
    bool radioInit(FwIndexType idx);

    //! Configure radio \p idx for \p mode and enter continuous RX (or, for
    //! RadioMode::CW, key an unmodulated carrier instead). Used for the
    //! startup default (topology) and by the RadioSetMode/RadioReset commands.
    //! Aborts any in-flight TX of that radio, returning its buffer.
    //! \return true on success
    bool setMode(FwIndexType idx, RadioMode mode, U32 freq_hz, I8 power_dbm);

    //! Bench test convenience: key an unmodulated continuous-wave carrier on
    //! radio \p idx at \p freq_hz / \p power_dbm. Thin wrapper around
    //! setMode(idx, RadioMode::CW, freq_hz, power_dbm); stays on until the
    //! next setMode()/RESET.
    //! \return true on success
    bool txCw(FwIndexType idx, U32 freq_hz, I8 power_dbm);

    //! Bench test: key a continuous PRBS9-modulated carrier on radio \p idx
    //! (packet engine selected by \p mode, FSK or FLRC only) at \p freq_hz /
    //! \p power_dbm for \p duration_s seconds. Non-blocking: keys the carrier
    //! and schedules its own stop in run() at the deadline (blocking would
    //! overflow the async message queue). run() restores continuous RX in
    //! \p mode when the deadline passes.
    //! \return true if the carrier was keyed (false if mode is not FSK/FLRC,
    //!         or a radio operation failed -- RX is restored best-effort)
    bool txTest(FwIndexType idx, RadioMode mode, U32 freq_hz, I8 power_dbm, U32 duration_s);

    // ----------------------------------------------------------------------
    // FLRC radio operations (implemented in LR2021Flrc.cpp)
    // ----------------------------------------------------------------------

    //! Maximum FLRC payload handled by this component, in bytes
    static constexpr U16 FLRC_MAX_PAYLOAD = 511;
    //! Minimum FLRC payload allowed by the radio, in bytes
    static constexpr U16 FLRC_MIN_PAYLOAD = 6;

    //! Configure radio \p r for FLRC: packet type, RF frequency, PA/RX
    //! path, modulation / packet params and syncword.
    //! \return true on success
    bool flrcInit(RadioSlot& r, U32 freq_hz, I8 power_dbm);

    //! Transmit \p len bytes (padded up to FLRC_MIN_PAYLOAD if shorter).
    //! \p lbt: key through the hardware CAD-LBT gate when the radio has it
    //! enabled (false for bench traffic and forced sends).
    //! \return true on success
    bool flrcTx(RadioSlot& r, const U8* data, U16 len, bool lbt = true);

    //! Enter RX mode; timeout_ms == 0 selects continuous RX
    //! \return true on success
    bool flrcRx(RadioSlot& r, U32 timeout_ms);

    //! Poll and handle radio IRQs (TX done / RX done / errors).
    void flrcService(RadioSlot& r);

    // ----------------------------------------------------------------------
    // FSK radio operations (implemented in LR2021Fsk.cpp)
    // ----------------------------------------------------------------------

    //! Maximum FSK payload handled by this component, in bytes
    static constexpr U16 FSK_MAX_PAYLOAD = 511;

    //! Configure radio \p r for FSK: packet type, RF frequency, PA/RX path,
    //! modulation / packet params and syncword.
    //! \return true on success
    bool fskInit(RadioSlot& r, U32 freq_hz, I8 power_dbm);

    //! Program the RF center frequency of radio \p r, skipping the SPI
    //! write when the chip is already tuned to it.
    //! \return true on success
    bool fskTune(RadioSlot& r, U32 freq_hz);

    //! Transmit \p len bytes using FSK. \p lbt as for flrcTx().
    //! \return true on success
    bool fskTx(RadioSlot& r, const U8* data, U16 len, bool lbt = true);

    //! Enter FSK RX mode; timeout_ms == 0 selects continuous RX
    //! \return true on success
    bool fskRx(RadioSlot& r, U32 timeout_ms);

    //! Poll and handle radio IRQs (TX done / RX done / errors).
    void fskService(RadioSlot& r);

    //! Raw FSK BER-test TX: send \p len bytes verbatim on the BER syncword,
    //! with no CCSDS coding (implicit fixed length, CRC off so a corrupted
    //! packet is still delivered for the bit-compare). \return true on success
    bool fskBerTx(RadioSlot& r, const U8* data, U16 len);

    //! Enter continuous FSK RX on the BER syncword for fixed-length \p len
    //! packets (raw, no CCSDS coding). \return true on success
    bool fskBerRx(RadioSlot& r, U16 len);

    // ----------------------------------------------------------------------
    // Listen-before-talk (implemented in LR2021Lbt.cpp)
    // ----------------------------------------------------------------------

    //! Final step of fskTx/flrcTx, with the FIFO and packet params loaded:
    //! start the TX directly, or (when \p lbt and the radio's CAD gate is
    //! enabled) start the RSSI CAD with exit mode TX so the chip keys up only
    //! if the channel stays clear. \return true on success
    bool txKey(RadioSlot& r, U32 tx_timeout_ms, bool lbt);

    //! Try to put the slot's working frame on the air: hold it until the
    //! turnaround window after our last TX ends, defer it (random backoff)
    //! while a peer frame is arriving, otherwise hand it to fskTx/flrcTx. Once maxAttempts busy results are reached the frame is
    //! sent with every gate bypassed. \return false on a radio error (the
    //! caller drops the frame)
    bool txSend(RadioSlot& r);

    //! Hold the working frame of \p r for a random backoff (channel busy).
    //! \p why names the gate that found it busy ("peer" link-aware sense, "CAD" energy), for the log.
    void lbtDefer(RadioSlot& r, const char* why);

    //! Open the turnaround window of \p r (listen-only for lbt.turnaroundMs).
    //! Call after our TX_DONE, once RX is re-armed, so the whole window is
    //! actually spent listening.
    void lbtTurnaround(RadioSlot& r);

    //! Link-aware carrier sense: true while a frame of our own link is
    //! arriving on radio \p r (peer preamble / syncword seen, RX not done).
    bool lbtPeerBusy(RadioSlot& r);

    //! Track peer activity from an IRQ status read in the service loop:
    //! PREAMBLE / SYNC detections extend peerBusyUntil, RX_DONE or an RX
    //! error releases it.
    void lbtTrackIrq(RadioSlot& r, U32 irq);

    //! Handle CAD_DONE of a CAD-LBT started by txKey(): on CAD_DETECTED the
    //! TX did not happen, so re-arm RX and defer the frame. Call from the
    //! service loop. \return true when the channel was busy
    bool lbtCadDone(RadioSlot& r, U32 irq);

    //! Per-tick LBT work for slot \p r: retry a held frame when its backoff
    //! ends, and sample the idle-channel RSSI for the noise-floor telemetry.
    void lbtRun(RadioSlot& r);

    //! Drop the working frame of \p r after a radio error: return/free its
    //! buffer (FAILURE status for a downlink frame) and log TxFrameDropped.
    void txDrop(RadioSlot& r);

    // ----------------------------------------------------------------------
    // BER test (implemented in LR2021Ber.cpp)
    // ----------------------------------------------------------------------

    //! Arm a BER test: configure \p txRadio and \p rxRadio for \p mode /
    //! \p freq_hz / \p power_dbm on the dedicated BER channel and start the
    //! non-blocking send/receive state machine driven by run(). \p txRadio
    //! and \p rxRadio must differ; one of them may be BER_EXTERNAL (the far
    //! end is the ground SDR: transmit only / receive only).
    //! \return true if the radio(s) were armed
    bool berStart(FwIndexType txRadio, FwIndexType rxRadio, RadioMode mode, U32 freq_hz,
                  I8 power_dbm, U32 num_packets, U16 payload_len, U32 interval_ms);

    //! Advance the running BER test: paces test-packet TX and, once every
    //! packet is sent plus a drain window (or, receive only, once every packet
    //! arrived or the packets stopped), finalizes the result; writes the Ber*
    //! telemetry every BER_TLM_PERIOD_MS. Called from run() each tick; no-op
    //! when no test is active.
    void berDrive();

    //! Write the Ber* telemetry from the running tallies; \return the packets
    //! the transmitter sent (as reported in BerTestDone)
    U32 berWriteTlm();

    //! Finalize the running BER test: emit BerTestDone + telemetry and restore
    //! both radios to their pre-test configuration (berRestore).
    void berFinish();

    //! Put the BER radio(s) back exactly as berStart() found them: TX/RX
    //! frequency overrides, then mode / freq / power (a radio that had no
    //! active mode is parked in standby).
    void berRestore();

    //! Transmit one BER test packet (the stored pattern) from slot \p r,
    //! dispatching to the FSK / FLRC raw TX. \return true on success
    bool berTxOne(RadioSlot& r);

    //! Called from the FSK / FLRC RX_DONE service: when a BER test is running
    //! and \p r is its RX radio, read the \p pkt_len received bytes, count bit
    //! errors against the pattern, re-arm RX, and return true (the caller then
    //! skips its normal RX forwarding). Returns false otherwise.
    bool berRxIntercept(RadioSlot& r, U16 pkt_len);

    //! Count the payload bit errors of one received BER packet (\p len bytes)
    //! against the stored pattern and accumulate into the running tallies.
    void berCompare(const U8* recv, U16 len);

    //! Fill \p buf with \p len bytes of the deterministic PRBS9 test pattern
    //! used by both the transmitter and the receiver's reference.
    static void berFillPattern(U8* buf, U16 len);

    // ----------------------------------------------------------------------
    // RF power detectors (implemented in LR2021Adc.cpp)
    // ----------------------------------------------------------------------

    //! Read the LT5538 detectors on the LR2021 antenna coupler: forward
    //! (RF2 tap) and reflected (RF21 tap) power, in dBm at the detector
    //! inputs. Only meaningful while the PA is transmitting.
    //! See LR2021Adc.cpp for the transfer function and calibration.
    //! \return true when both channels were read successfully
    bool readRfPower(F32& fwd_dbm, F32& refl_dbm);

    //! Sample the RF detectors during the TX that just started and write
    //! the RfFwdPower / RfReflPower telemetry. Waits a short settle time
    //! for the PA ramp, so call right after set_tx succeeds (blocks the
    //! component thread ~1 ms). Implemented in LR2021Adc.cpp.
    void rfPowerMeasureTx();

    // ----------------------------------------------------------------------
    // PolyDb (implemented in LR2021Manager.cpp)
    // ----------------------------------------------------------------------

    //! Read radio \p idx's junction temperature via lr20xx_system_get_temp.
    //! The Measure Unit ADC only converts in STDBY_XOSC (it reads 0 during
    //! TX/RX), so the radio must be in STDBY_XOSC when this is called.
    //! \return true on success
    bool readDieTemp(FwIndexType idx, I8& tempC);

    //! Read radio \p idx's die temperature and publish it to that module's
    //! PolyDb entry (NiceRF vs RY42F). Must be called while the radio is in
    //! STDBY_XOSC (e.g. the TX->RX turnaround in fskRx/flrcRx). No-op if
    //! setPoly is unconnected or the read fails.
    void publishTempPoly(FwIndexType idx);

    //! Publish an RSSI reading (dBm) to the given PolyDb entry, right after a
    //! packet RX. No-op if setPoly is unconnected.
    void sendRssiPoly(Svc::PolyDbCfg::PolyDbEntry entry, I16 rssiDbm);

    //! Emit a debug event
    void logDebug(const Fw::LogStringArg& msg);

    //! Emit a hex dump of a buffer as a Debug event (bring-up diagnostic)
    void logHex(const char* tag, const U8* data, U16 len);

    //! Delay helpers
    void delayMs(U32 ms) { Os::Task::delay(Fw::TimeInterval(ms / 1000, (ms % 1000) * 1000)); }
    void delayUs(U32 us) { Os::Task::delay(Fw::TimeInterval(us / 1000000, us % 1000000)); }

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for run
    //!
    //! Rate-group input for periodic servicing (e.g. IRQ / RX polling)
    void run_handler(FwIndexType portNum,  //!< The port number
                     U32 context           //!< The call order
                     ) override;

    //! Handler implementation for irqIn: IRQ line edge of radio \p portNum,
    //! service it now (TX_DONE / RX_DONE) instead of at the next run tick.
    void irqIn_handler(FwIndexType portNum,      //!< The port number (radio index)
                       Os::RawTime& cycleStart  //!< Edge timestamp (unused)
                       ) override;

    //! Handler implementation for pingIn: answer the health ping. Async, so a
    //! stalled component thread shows up as missed pings.
    void pingIn_handler(FwIndexType portNum,  //!< The port number
                        U32 key               //!< Value to return to pinger
                        ) override;

    //! Handler implementation for drvConnected (byte-stream driver ready).
    //! No-op: the initial comStatus credit is emitted by setMode(); crediting
    //! again here would let the framer send two frames before the first
    //! completes.
    void drvConnected_handler(FwIndexType portNum) override;

    //! Handler implementation for drvReceiveIn: forward uplink bytes from the
    //! byte-stream driver to dataOut (like a radio RX), feeding the deframe /
    //! APID-router stack. Frees the buffer on a receive error. Async: runs on
    //! this component's thread.
    void drvReceiveIn_handler(FwIndexType portNum,                     //!< The port number
                              Fw::Buffer& recvBuffer,                  //!< The received buffer
                              const Drv::ByteStreamStatus& recvStatus  //!< Receive status
                              ) override;

    //! Overflow hook for drvReceiveIn: the queue is full, drop the bytes and
    //! free the driver's buffer (runs on the driver's thread).
    void drvReceiveIn_overflowHook(FwIndexType portNum,
                                   Fw::Buffer& recvBuffer,
                                   const Drv::ByteStreamStatus& recvStatus) override;

    //! Handler implementation for sdrReturnIn: an sdrOut frame has been sent.
    //! A beacon frame frees the beacon slot; a framer frame goes back to the
    //! framer with a SUCCESS credit.
    void sdrReturnIn_handler(FwIndexType portNum, Fw::Buffer& fwBuffer) override;

    //! Handler implementation for hostReturnIn: a hostOut frame has been
    //! answered for by the host. Same handling as sdrReturnIn.
    void hostReturnIn_handler(FwIndexType portNum, Fw::Buffer& fwBuffer) override;

    //! An sdrOut / hostOut frame is back: free the beacon slot, or return a
    //! framer frame (with its context) and grant a SUCCESS credit.
    void extFrameReturn(Fw::Buffer& fwBuffer, const ComCfg::FrameContext& context);

    //! Handler implementation for beaconIn: copy the beacon packet, return
    //! the buffer, and send it as a TM frame when its route target is free.
    void beaconIn_handler(FwIndexType portNum, Fw::Buffer& fwBuffer) override;

    //! Handler implementation for relayIn: transmit a complete frame out the
    //! radio verbatim (fire-and-forget), then free the buffer. Async: runs on
    //! this component's thread, serialized with run().
    void relayIn_handler(FwIndexType portNum,
                         Fw::Buffer& data,
                         const ComCfg::FrameContext& context) override;

    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    //! Handler implementation for command RESET
    //!
    //! Reset one radio and re-initialise it, restoring its active mode
    void RadioReset_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                               U32 cmdSeq,           //!< The command sequence number
                               U8 radio              //!< Radio index
                              ) override;

    //! Handler implementation for command SET_MODE
    //!
    //! Switch the active modulation of one radio at runtime
    void RadioSetMode_cmdHandler(FwOpcodeType opCode,      //!< The opcode
                                 U32 cmdSeq,               //!< The command sequence number
                                 U8 radio,                 //!< Radio index
                                 LR2021Manager_Mode mode,  //!< Modulation to activate
                                 U32 tx_freq_hz,           //!< TX frequency in Hz
                                 U32 rx_freq_hz,           //!< RX (rest) frequency in Hz
                                 I8 power_dbm              //!< TX output power in dBm
                                ) override;

    //! Handler implementation for command RadioPower
    //!
    //! Turn a radio module's load switch on or off
    void RadioPower_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                          U32 cmdSeq,           //!< The command sequence number
                          U8 radio,             //!< Radio index
                          Fw::On power          //!< ON = power the module, OFF = cut power
                          ) override;

    //! Handler implementation for command RadioSetModulation
    //!
    //! Change only the modulation of a radio, keeping its last freq/power
    void RadioSetModulation_cmdHandler(FwOpcodeType opCode,      //!< The opcode
                                   U32 cmdSeq,               //!< The command sequence number
                                   U8 radio,                 //!< Radio index
                                   LR2021Manager_Mode mode   //!< Modulation to activate
                                   ) override;

    //! Handler implementation for command RadioSetFreq
    //!
    //! Change the TX or the RX frequency of a radio, keeping mode/power
    void RadioSetFreq_cmdHandler(FwOpcodeType opCode,           //!< The opcode
                                 U32 cmdSeq,                    //!< The command sequence number
                                 U8 radio,                      //!< Radio index
                                 LR2021Manager_FreqSelect select,  //!< Frequency to set
                                 U32 freq_hz                    //!< Frequency in Hz
                                ) override;

    //! Handler implementation for command RadioSetPower
    //!
    //! Change only the TX output power of a radio, keeping mode/frequency
    void RadioSetPower_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                              U32 cmdSeq,           //!< The command sequence number
                              U8 radio,             //!< Radio index
                              I8 power_dbm          //!< TX output power in dBm
                              ) override;

    //! Handler implementation for command RadioTxRoute
    //!
    //! Retarget a downlink source (events / telemetry / file) at runtime
    void RadioTxRoute_cmdHandler(FwOpcodeType opCode,             //!< The opcode
                                 U32 cmdSeq,                      //!< The command sequence number
                                 LR2021Manager_RouteQueue source,  //!< Downlink source to retarget
                                 LR2021Manager_RouteTarget target  //!< UHF, S_BAND, UART, SDR, HOST or DISABLED
                                 ) override;

    //! Handler implementation for command RadioTxTest
    //!
    //! Key a continuous PRBS9-modulated test carrier for a bounded duration
    void RadioTxTest_cmdHandler(FwOpcodeType opCode,      //!< The opcode
                                U32 cmdSeq,               //!< The command sequence number
                                U8 radio,                 //!< Radio index
                                LR2021Manager_Mode mode,  //!< FSK or FLRC
                                U32 freq_hz,              //!< RF centre frequency in Hz
                                I8 power_dbm,             //!< TX output power in dBm
                                U32 duration_s            //!< Test duration in seconds
                                ) override;

    //! Handler implementation for command RadioBerTest
    //!
    //! Measure the over-the-air bit error rate between two radio modules
    void RadioBerTest_cmdHandler(FwOpcodeType opCode,      //!< The opcode
                                 U32 cmdSeq,               //!< The command sequence number
                                 U8 tx_radio,              //!< Transmitting radio index
                                 U8 rx_radio,              //!< Receiving radio index
                                 LR2021Manager_Mode mode,  //!< FSK or FLRC
                                 U32 freq_hz,              //!< RF centre frequency in Hz
                                 I8 power_dbm,             //!< TX output power in dBm
                                 U32 num_packets,          //!< Number of test packets
                                 U16 payload_len,          //!< Test payload length, bytes
                                 U32 interval_ms           //!< Minimum spacing between packets
                                 ) override;

    //! Handler implementation for command RadioLbtConfig
    //!
    //! Set the listen-before-talk configuration of one radio
    void RadioLbtConfig_cmdHandler(FwOpcodeType opCode,    //!< The opcode
                                   U32 cmdSeq,             //!< The command sequence number
                                   U8 radio,               //!< Radio index
                                   Fw::Enabled cad,        //!< Hardware CAD-LBT energy gate
                                   I16 threshold_dbm,      //!< CAD busy threshold, dBm
                                   U32 listen_us,          //!< CAD listen window, us
                                   U16 backoff_min_ms,     //!< Backoff range lower bound, ms
                                   U16 backoff_max_ms,     //!< Backoff range upper bound, ms
                                   U8 max_attempts,        //!< Busy results before a forced send
                                   U16 turnaround_ms       //!< Listen-only gap after each own TX
                                   ) override;

    //! Handler implementation for command RadioLbtDefault
    //!
    //! Return one radio to the per-mode default LBT configuration
    void RadioLbtDefault_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                    U32 cmdSeq,           //!< The command sequence number
                                    U8 radio              //!< Radio index
                                    ) override;

    //! Handler implementation for command RadioSetBurst
    //!
    //! Turn the FLRC burst downlink of a radio on or off
    void RadioSetBurst_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                  U32 cmdSeq,           //!< The command sequence number
                                  U8 radio,             //!< Radio index
                                  Fw::Enabled burst     //!< ENABLED = burst downlink
                                  ) override;

    //! Handler implementation for command RadioTxEnable
    //!
    //! RF allowed: start (TRUE) or stop (FALSE) the TX cycle
    void RadioTxEnable_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                  U32 cmdSeq,           //!< The command sequence number
                                  bool enable           //!< TRUE: start the TX cycle; FALSE: stop it
                                  ) override;

  private:
    // ----------------------------------------------------------------------
    // Downlink routing / com status helpers
    // ----------------------------------------------------------------------

    //! Size of the TX route table, in ComQueue queue indices. Large enough
    //! for the com queues plus the buffer (file) queues of the deployment.
    static constexpr FwIndexType TX_ROUTE_TABLE_SIZE = 8;

    //! Route-table entry of the beacon frames (RouteQueue::BEACON).
    static constexpr FwIndexType BEACON_ROUTE = 3;

    //! Route-table entry of the relayed frames (RouteQueue::RELAY, relayIn).
    static constexpr FwIndexType RELAY_ROUTE = 4;

    //! Largest TM frame this component frames / stamps, in bytes.
    static constexpr U16 TM_FRAME_MAX_SIZE = 256;

    //! TM frame overhead around a beacon space packet: TM primary header (6),
    //! space packet header (6), minimum idle packet (7), FECF (2).
    static constexpr U16 TM_BEACON_OVERHEAD = 6 + 6 + 7 + 2;

    //! Distinct beacon APIDs with their own space packet sequence count.
    static constexpr FwIndexType BEACON_APID_SLOTS = 4;

    //! Select the TX radio for a downlink frame from its frame context
    //! (route table lookup on comQueueIndex; out-of-table indices -> radio 0).
    FwIndexType routeTx(const ComCfg::FrameContext& context) const;

    //! Finish the TX of slot \p r (sent, or aborted while in flight / held by
    //! LBT): return the working buffer with its context on dataReturnOut and
    //! emit \p status on comStatusOut; a relay frame is just freed. Clears the
    //! slot's LBT hold. FAILURE closes the com flow until the next successful
    //! setMode().
    void txComplete(RadioSlot& r, Fw::Success status);

    //! Abort any in-flight or LBT-held TX of slot \p r (the frame is dropped
    //! through txComplete() with FAILURE) and cancel a timed TX test.
    void txAbort(RadioSlot& r);

    //! Discard a framer frame: return its buffer and grant the next comStatus
    //! credit (SUCCESS), so the routes of the other targets keep flowing.
    void frameDiscard(Fw::Buffer& data, const ComCfg::FrameContext& context);

    //! RadioPower OFF: drop every frame slot \p r holds, cut its load switch
    //! and keep the com flow open. Until radioPowerOn() the chip is not accessed.
    void radioPowerOff(RadioSlot& r);

    //! RadioPower ON after radioPowerOff(): radioInit(), then restore the mode,
    //! frequency and power the radio had. \return true when the radio is back up
    bool radioPowerOn(RadioSlot& r);

    //! Forward a packet of \p len bytes received by radio \p idx to the
    //! configured RX sink (dataOut in flight, or the byte-stream/UART driver
    //! on a ground relay). On dataOut the frame context's comQueueIndex
    //! carries the receiving radio index (nothing on the uplink path reads
    //! that field; a multi-radio ground modem uses it to tell the bands
    //! apart). Allocates a buffer from the buffer manager and always returns
    //! it. Does nothing when \p data is nullptr or \p len is 0.
    void forwardRxPacket(FwIndexType idx, const U8* data, U16 len);

    //! Put the framer frame \p data on radio \p idx (slot must be free):
    //! stamp it, make it the slot's working frame and start txSend(). On a
    //! failure the frame is returned with a FAILURE comStatus.
    void startFramerTx(FwIndexType idx, Fw::Buffer& data, const ComCfg::FrameContext& context);

    //! Send the framer frame held back by a beacon on radio \p idx once the
    //! slot is free (no-op otherwise).
    void startPendingFramer(FwIndexType idx);

    //! FLRC burst: the framer frame just keyed on \p r leaves the slot: return
    //! its buffer and the next credit now, so the framer stack prepares the
    //! next frame during this one's airtime (no-op outside FLRC / burst off).
    void burstStart(RadioSlot& r);

    //! FLRC burst: write framer frame \p data (burst frame on the air) into
    //! the TX FIFO behind it and return its buffer, holding its credit until
    //! it is keyed. A frame that cannot be staged is held in pendingFramer.
    //! \return true if the frame was taken (staged or held)
    bool burstStage(RadioSlot& r, Fw::Buffer& data, const ComCfg::FrameContext& context);

    //! FLRC burst, on TX_DONE: key the frame staged in the TX FIFO at once (no
    //! FIFO write, RX re-arm or retune), then grant its held credit.
    //! \return true if a staged frame was keyed (the burst goes on)
    bool burstKeyStaged(RadioSlot& r);

    //! FLRC burst: grant the credit held for a staged frame, if any.
    void burstGrantCredit(RadioSlot& r);

    //! FLRC burst: drop the burst state of \p r (mode change, TX error): the
    //! staged frame is lost, its held credit is granted so the downlink flow
    //! stays open.
    void burstAbort(RadioSlot& r);

    //! Re-stamp the master / virtual channel frame counts of a TM frame and
    //! recompute its FECF, if it is a frame of the configured SCID/VCID and
    //! size (see setTmFraming). Call right before the frame is sent.
    void stampTmFrame(U8* frame, FwSizeType len);

    //! Build the TM frame of the pending beacon packet into m_beaconFrame:
    //! TM header (counts stamped later), space packet with the beacon's APID
    //! and its own sequence count, idle-packet fill.
    void buildBeaconFrame();

    //! Send the pending beacon on its route if the target can take it now
    //! (radio slot free and in a packet mode, no BER test on it), else keep
    //! it pending. Called from beaconIn and from run() every tick.
    void serviceBeacon();

    //! Count and report a beacon that was not sent.
    void beaconDropped(FwIndexType target);

    //! Relay: transmit the bytes in \p data verbatim on the RELAY route
    //! (radio 0 unless setTxRoute(RouteQueue::RELAY, ...) says otherwise; a radio,
    //! the UART or nothing). Takes ownership of \p data: the slot keeps it as its working frame while LBT
    //! may hold it, and frees it once the frame is sent or dropped (a frame
    //! arriving while the radio is busy is dropped).
    void relayUplink(Fw::Buffer& data);

    //! A relayIn frame is done: report it on relayStatusOut (if connected).
    void relayDone(bool sent);

    // ----------------------------------------------------------------------
    // BER test state (RadioBerTest command, driven by run())
    // ----------------------------------------------------------------------

    //! Phase of a running BER test.
    enum class BerPhase {
        SENDING,    //!< Still transmitting test packets
        DRAINING,   //!< All sent; waiting for the last packets to arrive
        RECEIVING   //!< Receive only (external transmitter): counting packets
    };

    //! Pre-test configuration of one radio, restored when the BER test ends.
    struct BerSavedRadio {
        RadioMode mode = RadioMode::NONE;
        U32 freqHz = 0;
        I8 powerDbm = 0;
        U32 txFreqHz = 0;  //!< TX frequency override (cleared during the test)
        U32 rxFreqHz = 0;  //!< RX frequency override (cleared during the test)
    };

    //! Non-blocking BER test. active gates run()'s send/tally loop and the
    //! RX-service interception; every field is set by berStart().
    struct BerTest {
        BerSavedRadio saved[2];  //!< [0] = TX radio, [1] = RX radio, before the test (unused if external)
        bool active = false;
        BerPhase phase = BerPhase::SENDING;
        FwIndexType txRadio = 0;
        FwIndexType rxRadio = 1;
        RadioMode mode = RadioMode::NONE;
        U32 freqHz = 0;
        I8 powerDbm = 0;
        U32 totalPackets = 0;   //!< Packets to transmit
        U16 payloadLen = 0;     //!< Bytes per packet
        U32 intervalMs = 0;     //!< Minimum spacing between packets
        U32 sentCount = 0;      //!< Packets transmitted so far
        U32 recvCount = 0;      //!< Packets received so far
        U32 bitErrors = 0;      //!< Payload bit errors counted so far
        U32 totalBits = 0;      //!< Payload bits compared so far
        Fw::Time nextTxTime;    //!< Earliest time to send the next packet
        Fw::Time drainEnd;      //!< Deadline that ends the drain phase
        Fw::Time lastRxTime;    //!< Last packet received (receive-only end)
        Fw::Time rxDeadline;    //!< Receive only: deadline for the first packet
        Fw::Time nextTlmTime;   //!< Next Ber* telemetry update while running
        U8 pattern[BER_MAX_PAYLOAD];  //!< Reference PRBS9 payload pattern
    };

    // ----------------------------------------------------------------------
    // State
    // ----------------------------------------------------------------------

    RadioSlot m_radio[NUM_RADIOS];  //!< Per-radio state (driver contexts)
    BerTest m_ber;                  //!< Running / last BER test state
    FwIndexType m_txRoute[TX_ROUTE_TABLE_SIZE] = {0};  //!< comQueueIndex -> radio

    // ----------------------------------------------------------------------
    // TX cycle (RadioTxEnable, LR2021TxCycle.cpp)
    // ----------------------------------------------------------------------

    //! Downlink queues the TX cycle routes: EVT, TLM, FILE (RouteQueue values)
    static constexpr FwIndexType TX_CYCLE_QUEUES = 3;

    //! A radio link: what a slot is set to
    struct TxLink {
        RadioMode mode;
        U32 txFreqHz;
        U32 rxFreqHz;
        I8 powerDbm;
    };

    LR2021Manager_TxCyclePhase m_txPhase = LR2021Manager_TxCyclePhase::OFF;  //!< Current phase
    Os::RawTime m_txPhaseStart;                     //!< When the phase was entered
    U32 m_txServiceTicks = 0;                       //!< run() ticks since the last check
    bool m_txBootChecked = false;                   //!< PRM_COM_TX_CYCLE read after the boot setup
    U32 m_txCycleTimeRx = 0;                        //!< PRM_MODE_LAST_TIME_RX_COM when the cycle started
    bool m_txCycleTimeRxValid = false;              //!< ... and whether it was stored then
    TxLink m_txFallback[NUM_RADIOS];                //!< Links when the cycle started (parameter not stored)
    FwIndexType m_txFallbackRoute[TX_CYCLE_QUEUES] = {0};  //!< Routes when the cycle started

    //! The parameter database is connected and this build knows the PRM_COM_* IDs
    bool txCycleAvailable();
    //! First run() after the boot setup: carry on a cycle that was running at the reset
    void txCycleBoot();
    //! Start the cycle from its first phase (the links and routes now are the fallbacks)
    void txCycleStart();
    //! End the cycle: default links and routes back, running flag cleared
    void txCycleStop();
    //! From run(): next phase when the time is over, stop at the first ground command
    void txCycleService();
    //! Set the radios and routes of a phase (OFF: the defaults)
    void txCycleEnter(LR2021Manager_TxCyclePhase phase);
    //! Default link of radio idx: PRM_COM_RADIOn_* where stored, else the fallback
    TxLink txCycleLink(FwIndexType idx);
    //! Put radio idx on a link (powered on first if off)
    bool txCycleApply(FwIndexType idx, const TxLink& link);
    //! Save the running flag
    void txCycleSaveRunning(bool running);
    //! Read a parameter; false when not stored
    template <typename T>
    bool txCyclePrm(FwPrmIdType id, T& value);
    RxSink m_rxSink = RxSink::DATA_OUT;                 //!< Destination for received packets
    bool m_comOpen = false;         //!< Initial comStatus READY emitted / flow open
    ComCfg::FrameContext m_sdrContext;  //!< Context of the framer frame out on sdrOut (one credit, one frame)
    ComCfg::FrameContext m_hostContext;  //!< Context of the framer frame out on hostOut (one credit, one frame)
    U32 m_txCount = 0;              //!< FLRC packets transmitted (all radios)
    U32 m_rxCount = 0;              //!< FLRC packets received (all radios)
    U32 m_fskTxCount = 0;           //!< FSK packets transmitted (all radios)
    U32 m_fskRxCount = 0;           //!< FSK packets received (all radios)
    bool m_adcReady = false;        //!< RF detector ADC channels configured
    U32 m_lbtBusyCount = 0;         //!< TX deferrals on a busy channel (all radios)
    U32 m_lbtForcedCount = 0;       //!< Frames sent after maxAttempts busy results
    U32 m_lbtRng = 0x9E3779B9u;     //!< Backoff PRNG state (xorshift32, never 0)

    // TM framing (setTmFraming): beacon frames + egress frame-count ownership
    bool m_tmFraming = false;       //!< setTmFraming() called
    U16 m_tmScid = 0;               //!< SCID of the F Prime TM frames
    U8 m_tmVcid = 0;                //!< VCID of the F Prime TM frames
    U16 m_tmFrameSize = 0;          //!< Fixed TM frame size
    U8 m_mcFrameCount = 0;          //!< Next master channel frame count (mod 256)
    U8 m_vcFrameCount = 0;          //!< Next virtual channel frame count (mod 256)
    U8 m_beaconPacket[TM_FRAME_MAX_SIZE];  //!< Pending beacon packet (descriptor + data)
    U16 m_beaconPacketLen = 0;      //!< Its length
    bool m_beaconPending = false;   //!< m_beaconPacket waits for its turn
    bool m_beaconInFlight = false;  //!< m_beaconFrame is in use by a radio slot, sdrOut or hostOut
    U8 m_beaconFrame[TM_FRAME_MAX_SIZE];   //!< Beacon TM frame being sent
    U16 m_beaconApid[BEACON_APID_SLOTS] = {0};  //!< APIDs seen on beaconIn
    U16 m_beaconSeq[BEACON_APID_SLOTS] = {0};   //!< Next sequence count per APID
    FwIndexType m_beaconApidCount = 0;          //!< Used entries of m_beaconApid
    U32 m_beaconTxCount = 0;        //!< Beacon frames sent
    U32 m_beaconDropCount = 0;      //!< Beacons not sent
};

}  // namespace LR2021

#endif
