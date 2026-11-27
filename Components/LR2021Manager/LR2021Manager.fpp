module LR2021 {

    @ RF power measured by the LT5538 detectors on the antenna coupler,
    @ fixed-point so the ground segment never has to decode floats.
    @ Divide each field by 10 to recover dBm.
    struct RfPower {
        FwdDbmX10: I16   @< Forward power [deci-dBm] at the detector input
        ReflDbmX10: I16  @< Reflected power [deci-dBm] at the detector input
    }

    @ F Prime manager for the Semtech LR2021 (LR20xx) transceivers.
    @ Manages both radio modules of the board on the shared SPI bus: each
    @ module has its own chip select and GPIO set. Both radios rest in
    @ continuous RX on their own frequency. The component implements the
    @ Svc.Com adapter interface directly (no ComStub): each downlink frame
    @ is routed to a radio by its frame context comQueueIndex through a
    @ route table configured from the topology (setTxRoute).
    active component LR2021Manager {

        # ----------------------------------------------------------------------
        # Types
        # ----------------------------------------------------------------------

        @ Radio modulation mode
        enum Mode {
            FLRC @< Fast Long Range Communication
            FSK @< GMSK Frequency Shift Keying
            CW @< Bench test: unmodulated carrier, no link (downlink frames dropped)
        }

        @ Downlink source queue routed by SET_TX_ROUTE. Values match the
        @ comQueueIndex the topology assigns each ComQueue queue (EVENTS=0,
        @ TELEMETRY=1, FILE=Svc.ComQueue.COM_PORT_COUNT+0=2): must be kept in
        @ sync with the ComCcsds subtopology's queue layout. BEACON (3) is not a
        @ ComQueue queue: it is the route-table entry of the beacon frames this
        @ component builds itself (beaconIn). RELAY (4) is not one either: it is
        @ the route-table entry of the complete frames relayed verbatim (relayIn).
        enum RouteQueue {
            EVT @< Event packets (ComQueue EVENTS queue)
            TLM @< Telemetry packets (ComQueue TELEMETRY queue)
            FILE @< File downlink buffers (ComQueue FILE buffer queue)
            BEACON @< Beacon frames framed by this component (beaconIn)
            RELAY @< Complete frames relayed verbatim (relayIn)
        }

        @ Downlink route target of RadioTxRoute. Values are the route-table
        @ targets: radio index 0 (UHF) / 1 (S_BAND), UART_RADIO (2), SDR_RADIO (3),
        @ HOST_RADIO (4) and DISABLED_RADIO (5).
        enum RouteTarget: U8 {
            UHF = 0 @< Radio 0 (UHF)
            S_BAND = 1 @< Radio 1 (S-band)
            UART = 2 @< Byte-stream (UART / USB CDC) driver via drvSendOut
            SDR = 3 @< The SDR via sdrOut
            HOST = 4 @< The host OBC via hostOut (it transmits them on its own radio)
            DISABLED = 5 @< Not sent: frames on this route are discarded
        }

        @ Which frequency of a radio RadioSetFreq sets
        enum FreqSelect {
            TX @< TX frequency
            RX @< RX (rest) frequency
        }

        @ Phase of the TX cycle (RadioTxEnable)
        enum TxCyclePhase: U8 {
            OFF = 0 @< Not running: the default links and routes
            NICERF = 1 @< Radio 0 on its link, every downlink to it, radio 1 off
            REYAX_UHF = 2 @< Radio 1 on the link of radio 0, every downlink to it, radio 0 off
            REYAX_SBAND = 3 @< Radio 1 on its own link, every downlink to it, radio 0 off
        }


        # ----------------------------------------------------------------------
        # Com adapter interface (Svc.Com), routed by frame context.
        # dataIn is async (the interface declares it sync) so the slow radio
        # TX path runs on this component's thread, serialized with run().
        # ----------------------------------------------------------------------

        @ Downlink frame to transmit; routed to a radio by context.comQueueIndex
        async input port dataIn: Svc.ComDataWithContext

        @ Returns ownership of dataIn frames after TX (or on drop)
        output port dataReturnOut: Svc.ComDataWithContext

        @ Com status to the framer: ready / TX success / failure
        output port comStatusOut: Fw.SuccessCondition

        @ Received (uplink) data, from any radio, to the frame accumulator
        output port dataOut: Svc.ComDataWithContext

        @ Receives back ownership of buffers sent on dataOut
        sync input port dataReturnIn: Svc.ComDataWithContext

        @Allocate new buffer
        output port allocate: Fw.BufferGet

        @return the allocated buffer
        output port deallocate: Fw.BufferSend

        # ----------------------------------------------------------------------
        # Byte-stream client (optional wired UART downlink target)
        # ----------------------------------------------------------------------
        # A third downlink target besides the two radios: frames routed to
        # UART_RADIO are sent straight to a Drv.ByteStreamDriver (comDriver over
        # USB CDC). Mirrors what ComStub does internally, so no ComStub instance
        # is needed. Uplink bytes from the driver are forwarded to dataOut like
        # a radio RX. The driver allocates/deallocates from the same buffer
        # manager as our allocate/deallocate ports, so returned RX buffers are
        # freed directly in dataReturnIn (no separate recv-return port needed).

        @ Send a downlink frame out the byte-stream driver (synchronous)
        output port drvSendOut: Drv.ByteStreamSend

        @ Ready signal from the byte-stream driver
        sync input port drvConnected: Drv.ByteStreamReady

        @ Uplink data received from the byte-stream driver, forwarded to dataOut
        @ (like a radio RX) for the deframe / APID-router stack. Async so it runs
        @ on this component's thread. Hook on overflow: when the queue is full
        @ (the thread stalled on a radio busy-wait) the bytes are dropped and
        @ the buffer freed instead of asserting.
        async input port drvReceiveIn: Drv.ByteStreamData hook

        # ----------------------------------------------------------------------
        # SDR downlink target
        # ----------------------------------------------------------------------
        # A fourth downlink target: frames routed to SDR_RADIO leave on sdrOut
        # (FunctionalDeployment: CSP over RS422 to the SDR, which transmits them) and come
        # back on sdrReturnIn once sent. A framer frame's comStatus credit is
        # granted on its return, always SUCCESS: the link below reports its
        # own failures, and a FAILURE would close the downlink of every route.

        @ Downlink frame for the SDR; ownership passes until sdrReturnIn
        output port sdrOut: Fw.BufferSend

        @ Returns each sdrOut frame once it has been sent
        async input port sdrReturnIn: Fw.BufferSend

        # ----------------------------------------------------------------------
        # Host OBC downlink target
        # ----------------------------------------------------------------------
        # A fifth downlink target, handled like SDR_RADIO: frames routed to
        # HOST_RADIO leave on hostOut (TlmBeaconDeployment: HostLink, CSP to the
        # host OBC, which transmits them) and come back on hostReturnIn once the
        # host has answered for them.

        @ Downlink frame for the host OBC; ownership passes until hostReturnIn
        output port hostOut: Fw.BufferSend

        @ Returns each hostOut frame once the host has answered for it
        async input port hostReturnIn: Fw.BufferSend

        # ----------------------------------------------------------------------
        # Relay TX (uplink routing target)
        # ----------------------------------------------------------------------

        @ Complete frame to relay out, verbatim (fire-and-forget), on the RELAY
        @ route (radio 0 unless set otherwise; frame counts not re-stamped).
        @ Wired from the APID router's radioOut (frames whose APID routes to a
        @ satellite) or from a host OBC link (frames the host sends for this
        @ board's radio). The buffer is freed once sent or dropped.
        @ Async so radio TX runs on this component's thread, serialized with run().
        async input port relayIn: Svc.ComDataWithContext

        @ Outcome of each relayIn frame, when connected: SUCCESS once sent,
        @ FAILURE when dropped (radio busy or off, route disabled, send error)
        output port relayStatusOut: Fw.SuccessCondition

        # ----------------------------------------------------------------------
        # Beacon TX
        # ----------------------------------------------------------------------

        @ Beacon packet to transmit: an F Prime packet [U16 descriptor = APID]
        @ [data]. Framed here (space packet + TM frame on the F Prime TM virtual
        @ channel, own APID sequence count, idle-packet fill) and sent between
        @ framer frames on the BEACON route, outside the comStatus credit flow,
        @ so beacons go out even if the framer stack is stalled. The packet is
        @ copied and the buffer returned at once on beaconReturnOut. Needs
        @ setTmFraming(); a newer beacon replaces one not yet sent.
        async input port beaconIn: Fw.BufferSend

        @ Returns the beaconIn buffer (right after it is copied)
        output port beaconReturnOut: Fw.BufferSend

        # ----------------------------------------------------------------------
        # PolyDb
        # ----------------------------------------------------------------------

        @ Publish LR2021 die temperature and last-packet RSSI to the PolyDb
        output port setPoly: Svc.Poly

        # ----------------------------------------------------------------------
        # Parameter database (TX cycle): PRM_COM_* links / routes / running
        # flag, PRM_MODE_LAST_TIME_RX_COM. Unconnected: no TX cycle
        # ----------------------------------------------------------------------

        @ Read a parameter of the TX cycle
        output port prmGetOut: Fw.PrmGet

        @ Write the TX cycle running flag (PRM_COM_TX_CYCLE)
        output port prmSetOut: Fw.PrmSet

        # ----------------------------------------------------------------------
        # Commands
        # ----------------------------------------------------------------------

        @ Reset one radio and re-initialise it, restoring its active mode
        async command RadioReset(
            radio: U8 @< Radio index (0 or 1)
        )

        @ Switch the active modulation of one radio at runtime
        @ (re-initialises the radio and enters continuous RX). The TX and RX
        @ frequencies must be in the same band (both below or both above
        @ 1 GHz: one RF path per mode). CW: the carrier is keyed on tx_freq_hz.
        async command RadioSetMode(
            radio: U8 @< Radio index (0 or 1)
            mode: Mode @< Modulation to activate
            tx_freq_hz: U32 @< TX frequency in Hz (e.g. 423000000)
            rx_freq_hz: U32 @< RX (rest) frequency in Hz (e.g. 420000000)
            power_dbm: I8 @< TX output power in dBm
        )

        @ Turn a radio module's load switch on or off. OFF cuts power to the
        @ chip (bench / fault-recovery use) and drops every frame routed to it
        @ until POWER ON, which re-runs radioInit and restores the mode, so the
        @ radio is back on the air without a further command. While off, the
        @ commands that configure the chip fail. BUSY during a BER test.
        async command RadioPower(
            radio: U8 @< Radio index (0 or 1)
            power: Fw.On @< ON = power the module, OFF = cut power
        )

        @ Change only the modulation of a radio, keeping its last
        @ frequency / power (from the last SET_MODE or SET_FREQ / SET_POWER).
        @ Requires the radio to already have an active mode; use SET_MODE
        @ for the first configuration after boot / RESET / POWER ON.
        async command RadioSetModulation(
            radio: U8 @< Radio index (0 or 1)
            mode: Mode @< Modulation to activate
        )

        @ Change the TX or the RX frequency of a radio (as the topology's
        @ setTxFreq / setRxFreq), keeping the other one, its active mode and TX
        @ power. The frequency must stay in the band of the active mode (below
        @ or above 1 GHz); use RadioSetMode to change band. Requires the radio
        @ to already have an active mode.
        async command RadioSetFreq(
            radio: U8 @< Radio index (0 or 1)
            select: FreqSelect @< Frequency to set: TX or RX
            freq_hz: U32 @< Frequency in Hz (e.g. 437000000)
        )

        @ Change only the TX output power of a radio, keeping its active mode
        @ and frequency. Requires the radio to already have an active mode.
        async command RadioSetPower(
            radio: U8 @< Radio index (0 or 1)
            power_dbm: I8 @< TX output power in dBm
        )

        @ Retarget a downlink source (events / telemetry / file) to a
        @ different radio, the UART, the SDR or the host OBC at runtime, without touching the
        @ other routes. Mirrors the topology's setTxRoute() call, callable from
        @ the ground. Takes effect on the next frame of that queue.
        async command RadioTxRoute(
            source: RouteQueue @< Downlink source to retarget (EVT / TLM / FILE / BEACON / RELAY)
            target: RouteTarget @< UHF, S_BAND, UART, SDR, HOST or DISABLED
        )

        @ Bench test: key a continuous PRBS9-modulated carrier (FSK or FLRC,
        @ whichever packet engine is requested) at freq_hz/power_dbm for
        @ duration_s seconds, then automatically restore normal continuous RX
        @ in that mode. mode must be FSK or FLRC (CW is rejected; use
        @ RadioSetMode for an unmodulated carrier instead). Non-blocking: the
        @ command returns as soon as the carrier is keyed (TxTestStarted);
        @ run() stops it and emits TxTestDone once the deadline passes. Only
        @ the tested radio is paused; the other keeps running. Bench /
        @ RF-characterisation only.
        async command RadioTxTest(
            radio: U8 @< Radio index (0 or 1)
            mode: Mode @< FSK or FLRC packet engine to key the test pattern on
            freq_hz: U32 @< Test carrier frequency in Hz
            power_dbm: I8 @< TX output power in dBm
            duration_s: U32 @< How long to key the test TX, in seconds
        )

        @ Bench BER test: measure the bit error rate between two radio modules
        @ over the air. One radio (tx_radio) transmits num_packets frames of a
        @ fixed PRBS9 pattern; the other (rx_radio) receives them and the
        @ software counts bit errors against the known pattern. The raw path
        @ bypasses all CCSDS coding (no RS / CLTU / randomization) so the result
        @ is the true channel BER. Both radios are (re)configured to the same
        @ mode / freq / power on their own dedicated BER syncword, so they must
        @ be on the same band and coupled (coax + attenuator on the bench).
        @ Per-radio TX/RX frequency overrides are suspended for the test so both
        @ sit exactly on freq_hz; each radio's previous mode / freq / power /
        @ overrides are restored when the test ends.
        @ mode must be FSK or FLRC (CW is rejected). Non-blocking: the command
        @ returns once the test is armed (BerTestStarted); run() paces the TX,
        @ tallies RX, and emits BerTestDone with the result when it finishes.
        @ Downlink frames routed to either radio are dropped while a test runs.
        @ Either end may be 255 = external (the ground SDR modem, which sends /
        @ counts the same packets): tx_radio 255 = receive only, the test ends
        @ when num_packets arrived, 2 s after the last packet, or after 30 s
        @ without any; rx_radio 255 = transmit only, received / lost / bit
        @ errors stay 0 (the ground counts them). The Ber* channels are
        @ updated every second while a test runs.
        async command RadioBerTest(
            tx_radio: U8 @< Transmitting radio index (0 or 1), 255 = external (receive only)
            rx_radio: U8 @< Receiving radio index (0 or 1), 255 = external (transmit only); must differ from tx_radio
            mode: Mode @< FSK or FLRC packet engine for the test
            freq_hz: U32 @< RF centre frequency in Hz (same for both radios)
            power_dbm: I8 @< TX output power in dBm
            num_packets: U32 @< Number of test packets to transmit (receive only: the external transmitter's count)
            payload_len: U16 @< Test payload length per packet, in bytes
            interval_ms: U32 @< Minimum spacing between packets, in ms (0 = as fast as possible)
        )

        @ Set the listen-before-talk (half-duplex channel access) configuration
        @ of one radio. Link-aware carrier sense (hold TX while a frame of our
        @ own link is arriving) is always on; this selects the hardware CAD-LBT
        @ energy gate (LR2021 RSSI CAD, TX only if the TX channel stayed below
        @ threshold_dbm for listen_us) and the retry policy: a busy channel
        @ defers the frame by a random backoff in [backoff_min_ms,
        @ backoff_max_ms]; after max_attempts busy results it is sent anyway.
        @ turnaround_ms is a listen-only gap after each own TX that gives the
        @ peer a chance to start its frame (size it above the peer's reaction
        @ time; 0 = back-to-back TX allowed).
        @ Persists across RadioSetMode until RadioLbtDefault. Calibrate the
        @ threshold against the FskNoiseFloor / FlrcNoiseFloor telemetry.
        async command RadioLbtConfig(
            radio: U8 @< Radio index (0 or 1)
            cad: Fw.Enabled @< Hardware CAD-LBT energy gate
            threshold_dbm: I16 @< CAD busy threshold in dBm (-255 .. 0)
            listen_us: U32 @< CAD listen window in us (1 .. 500000)
            backoff_min_ms: U16 @< Random backoff lower bound, ms
            backoff_max_ms: U16 @< Random backoff upper bound, ms (>= backoff_min_ms)
            max_attempts: U8 @< Busy results per frame before it is sent anyway (>= 1)
            turnaround_ms: U16 @< Listen-only gap after each own TX, ms (0 = none)
        )

        @ Return one radio to the per-mode default LBT configuration
        @ (LBT_FSK_* / LBT_FLRC_* in LR2021Cfg.hpp), reloaded on every mode change
        async command RadioLbtDefault(
            radio: U8 @< Radio index (0 or 1)
        )

        @ Turn the FLRC burst downlink of a radio on or off at runtime (builds
        @ with LR2021_FLRC_BURST 1, where it is on at boot). OFF: one frame per
        @ credit with an RX re-arm after each TX; a burst on the air ends with
        @ the frame being sent. Only the frame chaining is switched: the PA
        @ ramp, the FS fallback and DblRate stay those of the build. Not kept
        @ over a reset. ENABLED in a build without the burst: EXECUTION_ERROR.
        async command RadioSetBurst(
            radio: U8 @< Radio index (0 or 1)
            burst: Fw.Enabled @< ENABLED = burst downlink, DISABLED = one frame per credit
        )

        @ RF allowed (MissionController LEOP, TransmitCom). With the parameter
        @ database connected, TRUE starts the TX cycle: radio 0 on its link for
        @ LR2021_TX_CYCLE_NICERF_S, radio 1 on the link of radio 0 for
        @ LR2021_TX_CYCLE_REYAX_UHF_S, radio 1 on its own link for
        @ LR2021_TX_CYCLE_SBAND_S, again; every downlink to the radio of the
        @ phase, the other one off. It goes on after a reset, until the first
        @ ground command (PRM_MODE_LAST_TIME_RX_COM changes) or FALSE, which
        @ restore the default links and routes (PRM_COM_*). Without the
        @ parameter database: nothing to do, OK.
        async command RadioTxEnable(
            enable: bool @< TRUE: start the TX cycle; FALSE: stop it
        ) opcode 0x100

        # ----------------------------------------------------------------------
        # Events
        # ----------------------------------------------------------------------

        @ Debug log message
        event LR2021(msg: string size 128) severity diagnostic format "{}"

        @ HAL / SPI operation failed
        event HalError(radio: U8, status: I32) severity warning high \
            format "LR2021 radio {} HAL error: {}" throttle 5

        @ Radio mode changed
        event ModeSet(radio: U8, mode: Mode) severity activity high \
            format "Radio {} mode set to {}"

        @ Invalid radio index in a command
        event BadRadioIndex(radio: U8) severity warning low \
            format "Invalid radio index {}"

        @ Radio module load switch turned on/off
        event PowerSet(radio: U8, power: Fw.On) severity activity high \
            format "Radio {} power set to {}"

        @ SET_RADIO_MODE / SET_FREQ / SET_POWER issued before the radio had an
        @ active mode (no prior SET_MODE / RESET with a stored mode)
        event RadioNotConfigured(radio: U8) severity warning low \
            format "Radio {} has no active mode; use SET_MODE first"

        @ Downlink route target changed at runtime
        event RouteSet(source: RouteQueue, target: RouteTarget) severity activity high \
            format "Downlink route {} set to target {}"

        @ RadioTxRoute target not available (SDR / HOST with sdrOut / hostOut not connected)
        event BadRouteTarget(target: RouteTarget) severity warning low \
            format "Invalid route target {}"

        @ RadioTxTest started: keying the PRBS9 test carrier
        event TxTestStarted(radio: U8, mode: Mode, duration_s: U32) severity activity high \
            format "Radio {} TX test ({}) started for {} s"

        @ RadioTxTest finished: normal continuous RX restored
        event TxTestDone(radio: U8) severity activity high \
            format "Radio {} TX test done, RX restored"

        @ TX cycle entered a phase (OFF: ended, default links and routes restored)
        event TxCycleSet(cycle_phase: TxCyclePhase) severity activity high \
            format "TX cycle phase {}"

        @ TX cycle could not put a radio on a link
        event TxCycleRadioError(radio: U8, cycle_phase: TxCyclePhase) severity warning high \
            format "TX cycle: radio {} not set up for phase {}"

        @ RadioTxTest given a mode other than FSK/FLRC (e.g. CW), or the test
        @ carrier / RX restore failed to key
        event TxTestError(radio: U8) severity warning high \
            format "Radio {} TX test failed (invalid mode or radio error)"

        @ RadioBerTest armed: transmitting the PRBS9 test packets
        event BerTestStarted(tx_radio: U8, rx_radio: U8, mode: Mode, num_packets: U32) \
            severity activity high \
            format "BER test started: radio {} -> {} ({}), {} packets"

        @ RadioBerTest finished: reports the measured bit error rate
        event BerTestDone(tx_radio: U8, rx_radio: U8, freq_hz: U32, bitrate_bps: U32, \
                          sent: U32, received: U32, lost: U32, bit_errors: U32, \
                          total_bits: U32, ber_ppm: U32) \
            severity activity high \
            format "BER test done: radio {} -> {}, {} Hz, {} bps, sent {}, rx {}, lost {}, bit errors {}/{}, BER {} ppm"

        @ RadioBerTest given a bad mode / radio pair, or a radio operation
        @ failed while arming or running the test
        event BerTestError(tx_radio: U8, rx_radio: U8) severity warning high \
            format "BER test failed (radio {} -> {}): invalid args or radio error"

        @ A downlink frame could not be transmitted and was dropped
        event TxFrameDropped(radio: U8) severity warning high \
            format "TX frame dropped (radio {} not ready)" throttle 5

        @ A beacon was not sent: replaced by a newer one before its turn, not
        @ framed (too long, bad APID, setTmFraming() not called) or its TX failed
        event BeaconDropped(target: U8) severity warning low \
            format "Beacon dropped (route target {})" throttle 5

        @ LBT configuration of a radio changed
        event LbtConfigSet(radio: U8, cad: Fw.Enabled, threshold_dbm: I16, listen_us: U32, \
                           backoff_min_ms: U16, backoff_max_ms: U16, max_attempts: U8, \
                           turnaround_ms: U16) \
            severity activity high \
            format "Radio {} LBT: CAD {}, threshold {} dBm, listen {} us, backoff {}..{} ms, max attempts {}, turnaround {} ms"

        @ RadioLbtConfig arguments out of range
        event LbtConfigInvalid(radio: U8) severity warning low \
            format "Radio {} LBT config rejected: argument out of range"

        @ The channel stayed busy for max_attempts tries; the frame was sent
        @ anyway. Frequent occurrences mean the CAD threshold is below the
        @ local noise floor (or the peer never pauses).
        event LbtForced(radio: U8, attempts: U8, cause: string size 32) severity warning low \
            format "Radio {} channel busy after {} attempts ({}), TX forced" throttle 10

        @ FLRC packet transmission completed
        event FlrcTxDone(radio: U8) severity activity high \
            format "FLRC TX done (radio {})"

        @ FLRC packet received
        event FlrcRxPacket(radio: U8, length: U16, rssi: I16) severity activity high \
            format "FLRC RX packet (radio {}): {} bytes, RSSI {} dBm"

        @ FLRC radio error (timeout / CRC / length), raw IRQ mask
        event FlrcError(radio: U8, irq: U32) severity warning high \
            format "FLRC radio {} error, IRQ mask 0x{x}" throttle 5

        @ FSK packet transmission completed
        event FskTxDone(radio: U8) severity activity high \
            format "FSK TX done (radio {})"

        @ FSK packet received
        event FskRxPacket(radio: U8, length: U16, rssi: I16) severity activity high \
            format "FSK RX packet (radio {}): {} bytes, RSSI {} dBm"

        @ FSK radio error (timeout / CRC / length), raw IRQ mask
        event FskError(radio: U8, irq: U32) severity warning high \
            format "FSK radio {} error, IRQ mask 0x{x}" throttle 5

        # ----------------------------------------------------------------------
        # Telemetry
        # ----------------------------------------------------------------------

        @ Count of FLRC packets transmitted
        telemetry FlrcTxCount: U32 update on change

        @ Count of FLRC packets received
        telemetry FlrcRxCount: U32 update on change

        @ RSSI of the last received FLRC packet, in dBm
        telemetry FlrcRssi: I16 update on change

        @ Count of FSK packets transmitted
        telemetry FskTxCount: U32 update on change

        @ Count of FSK packets received
        telemetry FskRxCount: U32 update on change

        @ RSSI of the last received FSK packet, in dBm
        telemetry FskRssi: I16 update on change

        @ Forward / reflected RF power on the LR2021 antenna line, measured
        @ by the LT5538 detectors on the PCB directional coupler (rf21 =
        @ forward, rf2 = reflected). Sampled during each TX, right after the
        @ PA ramps up. High reflected vs forward power indicates a bad
        @ antenna match / disconnected antenna.
        telemetry RfPower: RfPower update on change

        @ Total bit errors counted in the last / running BER test
        telemetry BerBitErrors: U32 update on change

        @ Total payload bits compared in the last / running BER test
        telemetry BerBitsTotal: U32 update on change

        @ Bit error rate of the last / running BER test, in parts per million (errors/bits)
        telemetry BerRatePpm: U32 update on change

        @ Packets received during the last / running BER test
        telemetry BerPacketsRecv: U32 update on change

        @ Packets transmitted but not received during the last / running BER test
        @ (0 when transmitting only to an external receiver)
        telemetry BerPacketsLost: U32 update on change

        @ TX attempts deferred because the channel was busy (link-aware
        @ carrier sense or CAD-LBT), all radios
        telemetry LbtBusyCount: U32 update on change

        @ Beacon frames transmitted (radio TX done or UART send OK)
        telemetry BeaconTxCount: U32 update on change

        @ Beacons not transmitted (see BeaconDropped)
        telemetry BeaconDropCount: U32 update on change

        @ Frames sent after max_attempts busy results (LbtForced), all radios
        telemetry LbtForcedCount: U32 update on change

        @ Idle-channel RSSI of the FSK radio, in dBm: the lowest instantaneous
        @ RSSI sampled while idling in RX over the last report window. Use it
        @ to set the CAD-LBT threshold a few dB above the local noise floor.
        telemetry FskNoiseFloor: I16 update on change

        @ Idle-channel RSSI of the FLRC radio, in dBm (as FskNoiseFloor)
        telemetry FlrcNoiseFloor: I16 update on change

        @ Beacon field obcNicerfTemp: NiceRF module die temperature [whole deg C]
        telemetry BeaconNicerfTemp: I8
        @ Beacon field obcReyaxTemp: RY42F module die temperature [whole deg C]
        telemetry BeaconReyaxTemp: I8
        @ Beacon field obcFlrcRssi: last FLRC packet RSSI, dBm cast to I8
        telemetry BeaconFlrcRssi: I8
        @ Beacon field obcFskRssi: last FSK packet RSSI, dBm cast to I8
        telemetry BeaconFskRssi: I8

        # ----------------------------------------------------------------------
        # Radio interface ports
        # ----------------------------------------------------------------------

        @ Rate-group input for periodic servicing (IRQ / RX polling).
        @ Async so the SPI polling runs on this component's thread.
        @ Drop on queue overflow: ticks may pile up while a slow radio
        @ operation (busy-wait) blocks the thread; missing one is harmless.
        async input port run: Svc.Sched drop

        @ Use this port for Health
        async input port pingIn: Svc.Ping
        output port pingOut: Svc.Ping

        # Hardware port arrays: index = radio index (0 / 1), each element
        # wired to that module's SPI chip-select / GPIO driver.

        @ SPI bus ports (each a ZephyrSpiDriver with that radio's chip select)
        output port spiWriteRead: [2] Drv.SpiWriteRead

        @ Power (load-switch EN) GPIO control, active high
        output port powerGpioWrite: [2] Drv.GpioWrite

        @ Reset (NRESET) GPIO control, active low
        output port resetGpioWrite: [2] Drv.GpioWrite

        @ BUSY lines, read to know when the radio can take a command
        output port busyGpioRead: [2] Drv.GpioRead

        @ IRQ lines. Read from the run handler to skip the SPI IRQ-status
        @ poll when no IRQ is pending. Optional: when unconnected the
        @ component polls IRQ status over SPI every run tick.
        output port irqGpioRead: [2] Drv.GpioRead

        @ IRQ line rising edge (index = radio), from an interrupt GPIO driver:
        @ services that radio at once instead of at the next run tick, so a
        @ TX_DONE frees the downlink for the next frame without waiting up to
        @ one tick. Optional: run() keeps polling as a fallback. Drop on
        @ overflow: a lost edge is caught by the next run tick.
        async input port irqIn: [2] Svc.Cycle drop

        # ----------------------------------------------------------------------
        # Standard AC Ports: Required for Channels, Events, Commands, Parameters
        # ----------------------------------------------------------------------
        @ Port for requesting the current time
        time get port timeCaller

        @ Port for sending command registrations
        command reg port cmdRegOut

        @ Port for receiving commands
        command recv port cmdIn

        @ Port for sending command responses
        command resp port cmdResponseOut

        @ Port for sending textual representation of events
        text event port logTextOut

        @ Port for sending events to downlink
        event port logOut

        @ Port for sending telemetry channels to downlink
        telemetry port tlmOut

    }
}
