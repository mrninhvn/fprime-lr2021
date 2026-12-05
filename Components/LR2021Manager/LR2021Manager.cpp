// ======================================================================
// \title  LR2021Manager.cpp
// \author v.ninhdh4
// \brief  cpp file for LR2021Manager component implementation class
// ======================================================================

#include "Components/LR2021Manager/LR2021Manager.hpp"
#include "Components/LR2021Manager/LR2021Cfg.hpp"

#include <Fw/Types/Assert.hpp>
#include <cstdio>
#include <cstring>

extern "C" {
#include "lr20xx_radio_common.h"
#include "lr20xx_system.h"
}

namespace LR2021 {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

// The C HAL bridge (LR2021Hal.cpp) reaches the component through the
// driver's context pointer: every lr20xx_* call passes &m_radio[i], and the
// slot carries the back-pointer plus the radio index.
LR2021Manager ::LR2021Manager(const char* const compName) : LR2021ManagerComponentBase(compName) {
    for (FwIndexType i = 0; i < NUM_RADIOS; i++) {
        this->m_radio[i].mgr = this;
        this->m_radio[i].idx = i;
    }
}

LR2021Manager ::~LR2021Manager() {}

// ----------------------------------------------------------------------
// Helpers used by the HAL bridge. The hardware ports are arrays indexed by
// the radio index, so dispatch is a direct port-number selection.
// ----------------------------------------------------------------------

bool LR2021Manager ::spiTransfer(FwIndexType idx, const U8* tx, U8* rx, U16 len) {
    FW_ASSERT(tx != nullptr);
    FW_ASSERT(rx != nullptr);
    FW_ASSERT(len > 0, static_cast<FwAssertArgType>(len));
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));

    if (!this->isConnected_spiWriteRead_OutputPort(idx)) {
        return false;
    }

    Fw::Buffer writeBuffer(const_cast<U8*>(tx), len);
    Fw::Buffer readBuffer(rx, len);
    Drv::SpiStatus status = this->spiWriteRead_out(idx, writeBuffer, readBuffer);
    if (status != Drv::SpiStatus::SPI_OK) {
        Fw::LogStringArg msg;
        msg.format("SPI transfer failed (radio=%d, status=%d, len=%u)", static_cast<int>(idx),
                   static_cast<int>(status.e), len);
        this->log_DIAGNOSTIC_LR2021(msg);
        return false;
    }
    return true;
}

void LR2021Manager ::halReset(FwIndexType idx) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    if (!this->isConnected_resetGpioWrite_OutputPort(idx)) {
        return;
    }
    // NRESET is active low and the GPIO is declared GPIO_ACTIVE_LOW, so the
    // F Prime logic level is the *logical* reset state (the driver inverts it):
    //   Fw::Logic::HIGH -> reset asserted (line driven low)
    //   Fw::Logic::LOW  -> reset released (line driven high)
    this->resetGpioWrite_out(idx, Fw::Logic::HIGH);  // assert reset
    this->delayMs(5);
    this->resetGpioWrite_out(idx, Fw::Logic::LOW);   // release reset
    this->delayMs(10);
    // Wait until the radio finishes its start-up sequence.
    (void)this->waitOnBusy(idx);
}

bool LR2021Manager ::halWakeup(FwIndexType idx) {
    // A NSS falling edge wakes the radio; issue a short dummy transfer to
    // generate one, then wait for BUSY to fall.
    U8 dummy = 0;
    (void)this->spiTransfer(idx, &dummy, &dummy, 1);
    return this->waitOnBusy(idx);
}

bool LR2021Manager ::waitOnBusy(FwIndexType idx, U32 timeout_us) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    // Without a BUSY line connected we cannot poll; assume the radio is ready.
    if (!this->isConnected_busyGpioRead_OutputPort(idx)) {
        return true;
    }

    const U32 step_us = 100;
    U32 elapsed_us = 0;
    Fw::Logic state = Fw::Logic::HIGH;
    do {
        Drv::GpioStatus status = this->busyGpioRead_out(idx, state);
        if (status != Drv::GpioStatus::OP_OK) {
            return false;
        }
        if (state == Fw::Logic::LOW) {
            return true;
        }
        this->delayUs(step_us);
        elapsed_us += step_us;
    } while (elapsed_us < timeout_us);

    // Timed out: the radio never lowered BUSY. Usually means it is held in
    // reset, unpowered, or the BUSY line is miswired.
    Fw::LogStringArg msg;
    msg.format("radio %d BUSY stuck high; not ready (timeout %u us)", static_cast<int>(idx), timeout_us);
    this->log_DIAGNOSTIC_LR2021(msg);
    return false;
}

bool LR2021Manager ::irqPending(FwIndexType idx) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    // Without an IRQ line connected the caller must poll over SPI.
    if (!this->isConnected_irqGpioRead_OutputPort(idx)) {
        return true;
    }
    Fw::Logic state = Fw::Logic::LOW;
    if (this->irqGpioRead_out(idx, state) != Drv::GpioStatus::OP_OK) {
        return true;  // read failed: fall back to the SPI poll
    }
    return state == Fw::Logic::HIGH;
}

void LR2021Manager ::chipVersion(FwIndexType idx) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    lr20xx_system_version_t version = {0, 0};
    lr20xx_status_t status = lr20xx_system_get_version(&this->m_radio[idx], &version);
    if (status == LR20XX_STATUS_OK) {
        Fw::LogStringArg msg;
        msg.format("radio %d chip version %X.%X", static_cast<int>(idx), version.major, version.minor);
        this->log_DIAGNOSTIC_LR2021(msg);
    }
}

void LR2021Manager ::logDebug(const Fw::LogStringArg& msg) {
    this->log_DIAGNOSTIC_LR2021(msg);
}

void LR2021Manager ::logHex(const char* tag, const U8* data, U16 len) {
#if !DEBUG_CONSOLE
    // Per-packet hex dumps (FSK/FLRC RX, CLTU) are debug output: compiled in only with
    // DEBUG_CONSOLE (LR2021Manager.hpp), like the DEBUG() console lines.
    (void)tag;
    (void)data;
    (void)len;
#else
    char buf[128];
    int off = snprintf(buf, sizeof(buf), "%s:", tag);
    for (U16 i = 0; (i < len) && (off > 0) && (off < static_cast<int>(sizeof(buf) - 4)); i++) {
        off += snprintf(buf + off, static_cast<size_t>(sizeof(buf) - off), " %02X", data[i]);
    }
    Fw::LogStringArg msg(buf);
    this->log_DIAGNOSTIC_LR2021(msg);
#endif
}

// ----------------------------------------------------------------------
// Radio bring-up / selection
// ----------------------------------------------------------------------

void LR2021Manager ::setModuleType(FwIndexType idx, ModuleType type) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    this->m_radio[idx].moduleType = type;
}

void LR2021Manager ::setCcsdsRole(FwIndexType idx, CcsdsRole role) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    this->m_radio[idx].ccsdsRole = role;
}

void LR2021Manager ::setTxFreq(FwIndexType idx, U32 tx_freq_hz) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    this->m_radio[idx].txFreqHz = tx_freq_hz;
}

void LR2021Manager ::setRxFreq(FwIndexType idx, U32 rx_freq_hz) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    this->m_radio[idx].rxFreqHz = rx_freq_hz;
}

void LR2021Manager ::setTxRoute(FwIndexType comQueueIndex, FwIndexType radioIdx) {
    FW_ASSERT((comQueueIndex >= 0) && (comQueueIndex < TX_ROUTE_TABLE_SIZE),
              static_cast<FwAssertArgType>(comQueueIndex));
    // radioIdx in [0, NUM_RADIOS) selects a radio; UART_RADIO (== NUM_RADIOS)
    // selects the byte-stream (UART) target, SDR_RADIO the sdrOut target,
    // HOST_RADIO the hostOut target, DISABLED_RADIO discards the frames.
    FW_ASSERT((radioIdx >= 0) && (radioIdx <= DISABLED_RADIO), static_cast<FwAssertArgType>(radioIdx));
    this->m_txRoute[comQueueIndex] = radioIdx;
}

void LR2021Manager ::setTxAllowEntry(const Svc::PolyDbCfg::PolyDbEntry& entry) {
    this->m_txAllowEntry = entry;
    this->m_txGated = true;
    this->m_txAllowed = false;
}

void LR2021Manager ::setRxSink(RxSink sink) {
    this->m_rxSink = sink;
}

void LR2021Manager ::forwardRxPacket(FwIndexType idx, const U8* data, U16 len) {
    if ((data == nullptr) || (len == 0)) {
        return;
    }
    Fw::Buffer recv_buffer = this->allocate_out(0, len);
    if (recv_buffer.getData() == nullptr) {
        // Allocator gave back an empty buffer: return it and drop the packet.
        this->deallocate_out(0, recv_buffer);
        return;
    }
    std::memcpy(recv_buffer.getData(), data, len);
    recv_buffer.setSize(len);

    if (this->m_rxSink == RxSink::UART) {
        // Ground relay: push the raw packet bytes straight out the byte-stream
        // (UART) driver. The send copies synchronously, so we keep ownership of
        // the buffer the whole time and free it right after.
        if (this->isConnected_drvSendOut_OutputPort(0)) {
            Drv::ByteStreamStatus st = Drv::ByteStreamStatus::SEND_RETRY;
            for (FwIndexType i = 0; (st == Drv::ByteStreamStatus::SEND_RETRY) && (i < UART_RETRY_LIMIT); i++) {
                st = this->drvSendOut_out(0, recv_buffer);
            }
        }
        this->deallocate_out(0, recv_buffer);
    } else {
        // Flight: hand the packet to the Svc.Com dataOut port (frame
        // accumulator). Ownership passes downstream and comes back on
        // dataReturnIn. If unconnected, free it here so it is not leaked.
        if (this->isConnected_dataOut_OutputPort(0)) {
            ComCfg::FrameContext rxContext;
            rxContext.set_comQueueIndex(idx);  // receiving radio
            this->dataOut_out(0, recv_buffer, rxContext);
        } else {
            this->deallocate_out(0, recv_buffer);
        }
    }
}

FwIndexType LR2021Manager ::routeTx(const ComCfg::FrameContext& context) const {
    const FwIndexType queueIndex = context.get_comQueueIndex();
    if ((queueIndex >= 0) && (queueIndex < TX_ROUTE_TABLE_SIZE)) {
        return this->m_txRoute[queueIndex];
    }
    return 0;
}

void LR2021Manager ::txComplete(RadioSlot& r, Fw::Success status) {
    r.txHeld = false;
    r.txAttempts = 0;
    if (r.workingBuffer.isValid()) {
        Fw::Buffer buffer = r.workingBuffer;
        ComCfg::FrameContext context = r.workingContext;
        r.workingBuffer = Fw::Buffer();
        r.workingContext = ComCfg::FrameContext();
        if (r.beaconFrame) {
            // Beacon frames are outside the com flow and live in m_beaconFrame:
            // nothing to free, no credit.
            r.beaconFrame = false;
            this->m_beaconInFlight = false;
            if (status == Fw::Success::SUCCESS) {
                this->m_beaconTxCount++;
                this->tlmWrite_BeaconTxCount(this->m_beaconTxCount);
            } else {
                this->beaconDropped(r.idx);
            }
            return;
        }
        if (r.relayFrame) {
            // Relay frames are outside the com flow: just free the buffer.
            r.relayFrame = false;
            this->deallocate_out(0, buffer);
            this->relayDone(status == Fw::Success::SUCCESS);
            return;
        }
        if (this->isConnected_dataReturnOut_OutputPort(0)) {
            this->dataReturnOut_out(0, buffer, context);
        }
        if (this->isConnected_comStatusOut_OutputPort(0)) {
            this->comStatusOut_out(0, status);
        }
        // A failed frame closes the com flow: the framer stack stops after a
        // FAILURE status, so the next successful setMode() must re-open it.
        this->m_comOpen = (status == Fw::Success::SUCCESS);
    }
}

void LR2021Manager ::txAbort(RadioSlot& r) {
    if (r.workingBuffer.isValid()) {
        this->txComplete(r, Fw::Success::FAILURE);
    }
    this->burstAbort(r);
    r.txInFlight = false;
    r.txHeld = false;
    r.cadListening = false;
    r.peerBusyUntil = Fw::Time();
    r.txQuietUntil = Fw::Time();
    r.txTesting = false;
}

void LR2021Manager ::frameDiscard(Fw::Buffer& data, const ComCfg::FrameContext& context) {
    if (this->isConnected_dataReturnOut_OutputPort(0)) {
        this->dataReturnOut_out(0, data, context);
    }
    if (this->isConnected_comStatusOut_OutputPort(0)) {
        Fw::Success success = Fw::Success::SUCCESS;
        this->comStatusOut_out(0, success);
    }
}

void LR2021Manager ::radioPowerOff(RadioSlot& r) {
    // A timed TX test parks r.mode at NONE: take over the mode it would restore,
    // so power on brings that one back.
    if (r.txTesting) {
        r.mode = r.txTestMode;
        r.freqHz = r.txTestFreqHz;
        r.powerDbm = r.txTestPowerDbm;
    }
    r.poweredOff = true;

    this->txAbort(r);
    if (r.pendingFramer.isValid()) {
        Fw::Buffer frame = r.pendingFramer;
        const ComCfg::FrameContext frameContext = r.pendingFramerContext;
        r.pendingFramer = Fw::Buffer();
        r.pendingFramerContext = ComCfg::FrameContext();
        this->frameDiscard(frame, frameContext);
    }

    this->powerGpioWrite_out(r.idx, Fw::Logic::LOW);

    // txAbort() may have closed the com flow, and no setMode() will re-open it
    // now: re-open it here so the routes of the other targets keep flowing.
    if (!this->m_comOpen && this->isConnected_comStatusOut_OutputPort(0)) {
        Fw::Success success = Fw::Success::SUCCESS;
        this->comStatusOut_out(0, success);
        this->m_comOpen = true;
    }
}

bool LR2021Manager ::radioPowerOn(RadioSlot& r) {
    // radioInit() switches the load switch on and resets the chip. The slot
    // stays marked off until the radio is back up, so frames keep being dropped
    // on a failure and another POWER ON retries.
    if (!this->radioInit(r.idx)) {
        return false;
    }
    r.poweredOff = false;  // setMode() refuses a slot marked off
    const bool ok = (r.mode == RadioMode::NONE) || this->setMode(r.idx, r.mode, r.freqHz, r.powerDbm);
    r.poweredOff = !ok;
    return ok;
}

bool LR2021Manager ::setMode(FwIndexType idx, RadioMode mode, U32 freq_hz, I8 power_dbm) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    RadioSlot& r = this->m_radio[idx];

    if (r.poweredOff || ((mode == RadioMode::CW) && !this->txAllowed(r, freq_hz))) {
        return false;
    }

    // A mode switch aborts any in-flight or LBT-held TX: drop the frame,
    // returning its buffer to the framer (or freeing a relay frame). It also
    // cancels any pending timed TX test on this slot (setMode is how run()
    // restores RX after a test, and an explicit command should override a
    // running test too).
    this->txAbort(r);

    bool ok = false;
    switch (mode) {
        case RadioMode::FLRC:
            ok = this->flrcInit(r, freq_hz, power_dbm) && this->flrcRx(r, 0);
            break;
        case RadioMode::FSK:
            ok = this->fskInit(r, freq_hz, power_dbm) && this->fskRx(r, 0);
            break;
        case RadioMode::CW:
            // Reuse fskInit for band/PA-path selection, frequency and TX
            // power (pkt_type/modulation params are irrelevant to a raw
            // carrier), then key the carrier with set_tx_test_mode().
            // NOTE 1: set_tx_test_mode() itself starts transmitting (it is the
            //   whole of ral_lr20xx_set_tx_cw()); do NOT follow it with
            //   set_tx() -- a normal TX entry after it cancels the test
            //   carrier (verified on HW: adding set_tx() stopped CW).
            // NOTE 2: fskInit() leaves the chip in STANDBY_RC, which powers the
            //   (NiceRF) TCXO down; set_tx_test_mode() does not ramp it up on
            //   its own, so the carrier never radiates. Enter STANDBY_XOSC
            //   first so the HF clock is running (matches the proven sequence).
            ok = this->fskInit(r, freq_hz, power_dbm);
            if (ok) {
                const lr20xx_status_t st = lr20xx_system_set_standby_mode(&r, LR20XX_SYSTEM_STANDBY_MODE_XOSC);
                ok = (st == LR20XX_STATUS_OK);
            }
            if (ok) {
                const lr20xx_status_t st =
                    lr20xx_radio_common_set_tx_test_mode(&r, LR20XX_RADIO_COMMON_TX_TEST_MODE_CONTINUOUS_WAVE);
                ok = (st == LR20XX_STATUS_OK);
            }
            if (ok) {
                // fskInit() stamps r.mode = FSK; override so run()/dataIn's
                // per-mode switches fall through their default (no service,
                // no TX) while the carrier is up.
                r.mode = RadioMode::CW;
            }
            break;
        default:
            break;
    }
    if (ok) {
        r.freqHz = freq_hz;
        r.powerDbm = power_dbm;
        // Each mode has its own LBT defaults unless set by command/topology.
        if (!r.lbtCustom) {
            r.lbt = lbtDefaults(mode);
        }
        // Open (or re-open after a failure) the downlink flow. Emitted only
        // once: the framer stack must see a single initial comStatus, each
        // further one is granted per completed TX in txComplete().
        if (!this->m_comOpen && this->isConnected_comStatusOut_OutputPort(0)) {
            Fw::Success success = Fw::Success::SUCCESS;
            this->comStatusOut_out(0, success);
            this->m_comOpen = true;
        }
    }
    return ok;
}

bool LR2021Manager ::txAllowed(const RadioSlot& r, U32 freq_hz) const {
    if (freq_hz == 0U) {
        freq_hz = (r.txFreqHz != 0U) ? r.txFreqHz : r.freqHz;
    }
    return this->m_txAllowed && !((r.moduleType == ModuleType::NICERF) && isHfBand(freq_hz));
}

bool LR2021Manager ::txCw(FwIndexType idx, U32 freq_hz, I8 power_dbm) {
    // Thin wrapper: all the actual CW keying (band/PA setup via fskInit,
    // STANDBY_XOSC, then set_tx_test_mode) lives in setMode()'s RadioMode::CW
    // case, so there is exactly one path that can key a carrier and exactly
    // one that stamps r.mode = CW.
    return this->setMode(idx, RadioMode::CW, freq_hz, power_dbm);
}

bool LR2021Manager ::txTest(FwIndexType idx, RadioMode mode, U32 freq_hz, I8 power_dbm, U32 duration_s) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    if ((mode != RadioMode::FSK) && (mode != RadioMode::FLRC)) {
        return false;
    }
    RadioSlot& r = this->m_radio[idx];
    if (r.poweredOff || !this->txAllowed(r, freq_hz)) {
        return false;
    }

    // A test switch aborts any in-flight or held TX, same as setMode().
    if (r.workingBuffer.isValid()) {
        this->txComplete(r, Fw::Success::FAILURE);
    }
    this->burstAbort(r);
    r.txInFlight = false;
    r.txHeld = false;
    r.cadListening = false;

    // Band/PA-path, frequency and TX power via the requested packet engine's
    // own init (packet/modulation params are irrelevant to a raw PRBS9
    // pattern, but the init also selects the right RX/PA path for the band).
    bool ok = (mode == RadioMode::FLRC) ? this->flrcInit(r, freq_hz, power_dbm)
                                        : this->fskInit(r, freq_hz, power_dbm);
    if (ok) {
        // fskInit/flrcInit leave the chip in STANDBY_RC (TCXO off); enter
        // STANDBY_XOSC so the HF clock runs, or the test carrier never
        // radiates (same requirement as the CW case in setMode()).
        const lr20xx_status_t st = lr20xx_system_set_standby_mode(&r, LR20XX_SYSTEM_STANDBY_MODE_XOSC);
        ok = (st == LR20XX_STATUS_OK);
    }
    if (ok) {
        // set_tx_test_mode() itself keys the modulated carrier (same as
        // set_tx_cw for the CW mode); it must NOT be followed by set_tx(),
        // which would cancel the test pattern (verified on HW).
        const lr20xx_status_t st =
            lr20xx_radio_common_set_tx_test_mode(&r, LR20XX_RADIO_COMMON_TX_TEST_MODE_PRBS9);
        ok = (st == LR20XX_STATUS_OK);
    }
    if (!ok) {
        DEBUG("radio %d TX test failed to key", static_cast<int>(idx));
        // Best-effort: still try to bring the radio back to a known-good
        // (RX) state rather than leaving it in whatever partial state the
        // failed sequence left it in.
        (void)this->setMode(idx, mode, freq_hz, power_dbm);
        return false;
    }

    DEBUG("radio %d PRBS9 TX test: %u Hz, %d dBm, %u s", static_cast<int>(idx),
          static_cast<unsigned>(freq_hz), static_cast<int>(power_dbm), static_cast<unsigned>(duration_s));

    // Test mode has no hardware timeout, and we must NOT block the thread to
    // time it (that stalls the message queue -> async dataIn frames pile up
    // -> queue-full assert -> FATAL). Instead schedule a non-blocking stop:
    // record the deadline and the mode/freq/power to restore, and let run()
    // stop the carrier (via setMode) once the deadline passes. Park r.mode at
    // NONE meanwhile so run()'s service switch and dataIn's TX switch both
    // no-op/drop for this slot while the carrier is up (the other radio keeps
    // running normally).
    r.txTesting = true;
    r.txTestMode = mode;
    r.txTestFreqHz = freq_hz;
    r.txTestPowerDbm = power_dbm;
    Fw::Time end = this->getTime();
    end.add(duration_s, 0);
    r.txTestEnd = end;
    r.mode = RadioMode::NONE;
    return true;
}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------

void LR2021Manager ::run_handler(FwIndexType portNum, U32 context) {
    if (this->m_firstRun) {
        this->m_firstRun = false;
        // Beacon RSSI fields: 0 until the first packet is received
        this->sendRssiPoly(Svc::PolyDbCfg::PolyDbEntry::POLYDB_ENTRY_OBC_FLRC_RSSI, 0);
        this->sendRssiPoly(Svc::PolyDbCfg::PolyDbEntry::POLYDB_ENTRY_OBC_FSK_RSSI, 0);
    }
    this->txAllowService();

    // Poll radio IRQs (TX done / RX done / errors) on every radio.
    for (FwIndexType i = 0; i < NUM_RADIOS; i++) {
        RadioSlot& r = this->m_radio[i];

        // No chip to talk to until POWER ON.
        if (r.poweredOff) {
            continue;
        }

        // Non-blocking timed TX test: while a test carrier is up on this slot
        // (r.mode parked at NONE), stop servicing it and just watch the clock.
        // When the deadline passes, restore normal continuous RX (setMode also
        // clears r.txTesting), which stops the carrier.
        if (r.txTesting) {
            if (this->getTime() >= r.txTestEnd) {
                const bool ok = this->setMode(i, r.txTestMode, r.txTestFreqHz, r.txTestPowerDbm);
                if (ok) {
                    this->log_ACTIVITY_HI_TxTestDone(static_cast<U8>(i));
                } else {
                    this->log_WARNING_HI_TxTestError(static_cast<U8>(i));
                }
            }
            continue;
        }

        switch (r.mode) {
            case RadioMode::FLRC:
                this->flrcService(r);
                break;
            case RadioMode::FSK:
                this->fskService(r);
                break;
            default:
                break;
        }

        // After the service poll (so a just-received packet is read and the
        // peer-activity flags are current): retry LBT-held frames, sample
        // the idle-channel noise floor.
        this->lbtRun(r);

        // A framer frame held back by a beacon: send it once the slot is free.
        this->startPendingFramer(i);
    }

    // Pending beacon: on the air as soon as its route target is free.
    this->serviceBeacon();

    // Drive the non-blocking BER test (if one is running): the per-slot
    // service above already cleared txInFlight / tallied any RX_DONE this
    // tick, so berDrive() can send the next packet or finalize now.
    this->berDrive();
}

void LR2021Manager ::txAllowService() {
    if (!this->m_txGated || !this->isConnected_getPoly_OutputPort(0)) {
        return;
    }
    if (this->m_txAllowTicks > 0U) {
        this->m_txAllowTicks--;
        return;
    }
    this->m_txAllowTicks = LR2021_TX_ALLOW_TICKS - 1U;

    Svc::MeasurementStatus status = Svc::MeasurementStatus::FAILURE;
    Fw::Time stamp;
    Fw::PolyType value;
    this->getPoly_out(0, this->m_txAllowEntry, status, stamp, value);
    U8 allow = 0U;
    if ((status == Svc::MeasurementStatus::OK) && value.isU8()) {
        value.get(allow);
    }
    this->m_txAllowed = (allow != 0U);
}

void LR2021Manager ::startPendingFramer(FwIndexType idx) {
    RadioSlot& r = this->m_radio[idx];
    if (r.pendingFramer.isValid() && !r.workingBuffer.isValid() && !r.txInFlight) {
        Fw::Buffer frame = r.pendingFramer;
        const ComCfg::FrameContext frameContext = r.pendingFramerContext;
        r.pendingFramer = Fw::Buffer();
        r.pendingFramerContext = ComCfg::FrameContext();
        this->startFramerTx(idx, frame, frameContext);
    }
}

void LR2021Manager ::irqIn_handler(FwIndexType portNum, Os::RawTime& cycleStart) {
    FW_ASSERT((portNum >= 0) && (portNum < NUM_RADIOS), static_cast<FwAssertArgType>(portNum));
    RadioSlot& r = this->m_radio[portNum];
    // A timed TX test owns the slot until run() restores it; a slot powered off
    // has no chip to service.
    if (r.txTesting || r.poweredOff) {
        return;
    }
    // Same IRQ service as run(): a TX_DONE returns the frame and grants the
    // next comStatus credit right away, so the next frame (async dataIn)
    // goes on the air without waiting for the next tick. LBT timers, noise
    // sampling and the BER test stay on run().
    switch (r.mode) {
        case RadioMode::FLRC:
            this->flrcService(r);
            break;
        case RadioMode::FSK:
            this->fskService(r);
            break;
        default:
            break;
    }
    // The slot may have been freed by a beacon's TX_DONE.
    this->startPendingFramer(portNum);
    this->serviceBeacon();
}

void LR2021Manager ::pingIn_handler(FwIndexType portNum, U32 key) {
    this->pingOut_out(portNum, key);
}

// ----------------------------------------------------------------------
// PolyDb
// ----------------------------------------------------------------------

bool LR2021Manager ::readDieTemp(FwIndexType idx, I8& tempC) {
    RadioSlot& r = this->m_radio[idx];

    // The Measure Unit ADC only converts in STDBY_XOSC (it returns a stale 0
    // during TX/RX), and must have been calibrated at boot (radioInit calls
    // lr20xx_system_calibrate with LR20XX_SYSTEM_CALIB_MU_MASK). Callers read
    // this on the TX->RX turnaround, while the radio is briefly in STDBY_XOSC.
    uint16_t raw = 0;
    const lr20xx_status_t status = lr20xx_system_get_temp(
        &r, LR20XX_SYSTEM_VALUE_FORMAT_RAW, LR20XX_SYSTEM_MEAS_RES_12_BITS, LR20XX_SYSTEM_TEMP_SRC_VBE, &raw);
    if (status != LR20XX_STATUS_OK) {
        return false;
    }
    // DEBUG("readDieTemp raw=%u", raw);

    // A raw of 0 means no valid conversion happened (MU ADC not in STDBY_XOSC):
    // reject it so we never publish a bogus temperature into PolyDb.
    if (raw == 0) {
        return false;
    }

    // Vana (typ. 1.35 V), Vbe25 (typ. 0.7295 V), VbeSlope (typ. -1.7 mV/degC).
    // See lr20xx_system_get_temp()'s docstring for the derivation. NOTE: the
    // driver's get_temp right-shifts the 13-bit measurement by 3 (unlike
    // get_vbat, which does not), so the docstring's /8192 becomes /1024 here.
    // Verified against get_vbat: raw 542 -> ~34 C, sane for an operating die.
    constexpr F32 VANA_V = 1.35f;
    constexpr F32 VBE25_V = 0.7295f;
    constexpr F32 VBE_SLOPE_MV_PER_C = -1.7f;
    F32 tempF = (static_cast<F32>(raw) / 1024.0f * VANA_V - VBE25_V) * (1000.0f / VBE_SLOPE_MV_PER_C) + 25.0f;
    // Clamp to the I8 telemetry range so an out-of-range reading can't wrap.
    if (tempF > 127.0f) {
        tempF = 127.0f;
    } else if (tempF < -128.0f) {
        tempF = -128.0f;
    }
    tempC = static_cast<I8>(tempF + (tempF >= 0.0f ? 0.5f : -0.5f));
    return true;
}

void LR2021Manager ::publishTempPoly(FwIndexType idx) {
    FW_ASSERT((idx >= 0) && (idx < NUM_RADIOS), static_cast<FwAssertArgType>(idx));
    if (!this->isConnected_setPoly_OutputPort(0)) {
        return;
    }

    // At most one read per TEMP_PUBLISH_PERIOD_US: called on every TX->RX
    // turnaround, where a per-frame conversion costs S-band throughput.
    RadioSlot& r = this->m_radio[idx];
    Os::RawTime now;
    (void)now.now();
    U32 sinceUs = 0;
    if (r.tempReadDone && (now.getDiffUsec(r.tempReadTime, sinceUs) == Os::RawTime::OP_OK) &&
        (sinceUs < TEMP_PUBLISH_PERIOD_US)) {
        return;
    }

    // Read the die temperature. The caller must invoke this only while the
    // radio is in STDBY_XOSC (the MU ADC does not convert during TX/RX): that
    // is the case on the TX->RX turnaround, inside fskRx()/flrcRx() after the
    // set_standby(XOSC) step and before set_rx.
    I8 tempC = 0;
    if (!this->readDieTemp(idx, tempC)) {
        return;  // no valid conversion: retry on the next turnaround
    }
    r.tempReadTime = now;
    r.tempReadDone = true;

    // Each module reports to its own beacon channel and PolyDb entry.
    const bool nicerf = (this->m_radio[idx].moduleType == ModuleType::NICERF);
    if (nicerf) {
        this->tlmWrite_BeaconNicerfTemp(tempC);
    } else {
        this->tlmWrite_BeaconReyaxTemp(tempC);
    }

    const Svc::PolyDbCfg::PolyDbEntry entry =
        nicerf ? Svc::PolyDbCfg::PolyDbEntry::POLYDB_ENTRY_OBC_NICERF_Temperature
               : Svc::PolyDbCfg::PolyDbEntry::POLYDB_ENTRY_OBC_REYAX_Temperature;

    Svc::MeasurementStatus polyStatus = Svc::MeasurementStatus::OK;
    Fw::Time polyTime = this->getTime();
    Fw::PolyType polyValue = tempC;
    this->setPoly_out(0, entry, polyStatus, polyTime, polyValue);
    DEBUG("radio %d die temp %d C", static_cast<int>(idx), static_cast<int>(tempC));
}

void LR2021Manager ::sendRssiPoly(Svc::PolyDbCfg::PolyDbEntry entry, I16 rssiDbm) {
    if (!this->isConnected_setPoly_OutputPort(0)) {
        return;
    }

    Svc::MeasurementStatus polyStatus = Svc::MeasurementStatus::OK;
    Fw::Time polyTime = this->getTime();
    Fw::PolyType polyValue = static_cast<int8_t>(rssiDbm);
    this->setPoly_out(0, entry, polyStatus, polyTime, polyValue);
}

void LR2021Manager ::dataIn_handler(FwIndexType portNum,
                                    Fw::Buffer& data,
                                    const ComCfg::FrameContext& context) {
    // Downlink routing: the frame context's comQueueIndex selects the target
    // through the route table (telemetry / events -> UHF, file -> S-band, or
    // the byte-stream UART target).
    const FwIndexType idx = this->routeTx(context);

    // Disabled route: discard the frame and grant the next credit so the other
    // routes keep flowing. Silent, as it happens for every frame on the route.
    if (idx == DISABLED_RADIO) {
        this->frameDiscard(data, context);
        return;
    }

    // A running BER test owns both of its radios: drop any downlink frame
    // routed to one of them so the raw test traffic is not corrupted.
    if (this->m_ber.active && ((idx == this->m_ber.txRadio) || (idx == this->m_ber.rxRadio))) {
        this->log_WARNING_HI_TxFrameDropped(static_cast<U8>(idx));
        if (this->isConnected_dataReturnOut_OutputPort(0)) {
            this->dataReturnOut_out(0, data, context);
        }
        if (this->isConnected_comStatusOut_OutputPort(0)) {
            Fw::Success failure = Fw::Success::FAILURE;
            this->comStatusOut_out(0, failure);
        }
        this->m_comOpen = false;
        return;
    }

    // UART target: synchronous send straight to the byte-stream driver, then
    // return the buffer and grant the next comStatus credit (like ComStub's
    // synchronous path). No radio slot / working buffer involved.
    if (idx == UART_RADIO) {
        Fw::Success comSuccess = Fw::Success::FAILURE;
        if (data.isValid() && this->isConnected_drvSendOut_OutputPort(0)) {
            this->stampTmFrame(data.getData(), data.getSize());
            Drv::ByteStreamStatus st = Drv::ByteStreamStatus::SEND_RETRY;
            for (FwIndexType i = 0; (st == Drv::ByteStreamStatus::SEND_RETRY) && (i < UART_RETRY_LIMIT); i++) {
                st = this->drvSendOut_out(0, data);
            }
            comSuccess = (st == Drv::ByteStreamStatus::OP_OK) ? Fw::Success::SUCCESS : Fw::Success::FAILURE;
        }
        if (this->isConnected_dataReturnOut_OutputPort(0)) {
            this->dataReturnOut_out(0, data, context);
        }
        if (this->isConnected_comStatusOut_OutputPort(0)) {
            this->comStatusOut_out(0, comSuccess);
        }
        this->m_comOpen = (comSuccess == Fw::Success::SUCCESS);
        return;
    }

    // SDR / host target: hand the frame to sdrOut / hostOut; it comes back on
    // sdrReturnIn / hostReturnIn, and only then is the next comStatus credit granted.
    if ((idx == SDR_RADIO) || (idx == HOST_RADIO)) {
        const bool host = (idx == HOST_RADIO);
        const bool connected = host ? this->isConnected_hostOut_OutputPort(0) : this->isConnected_sdrOut_OutputPort(0);
        if (data.isValid() && connected) {
            this->stampTmFrame(data.getData(), data.getSize());
            if (host) {
                this->m_hostContext = context;
                this->hostOut_out(0, data);
            } else {
                this->m_sdrContext = context;
                this->sdrOut_out(0, data);
            }
            return;
        }
        this->log_WARNING_HI_TxFrameDropped(static_cast<U8>(idx));
        if (this->isConnected_dataReturnOut_OutputPort(0)) {
            this->dataReturnOut_out(0, data, context);
        }
        if (this->isConnected_comStatusOut_OutputPort(0)) {
            Fw::Success success = Fw::Success::SUCCESS;
            this->comStatusOut_out(0, success);
        }
        return;
    }

    RadioSlot& r = this->m_radio[idx];

    // Radio powered off, or RF not allowed: discard like a disabled route, until
    // POWER ON / the flag is set.
    if (r.poweredOff || !this->txAllowed(r)) {
        this->frameDiscard(data, context);
        return;
    }

    // The radio is sending a beacon (outside the credit flow): hold the frame
    // and send it from run() once the beacon is done. The single comStatus
    // credit means at most one framer frame can be waiting here.
    if (r.beaconFrame && r.workingBuffer.isValid() && !r.pendingFramer.isValid() && data.isValid()) {
        r.pendingFramer = data;
        r.pendingFramerContext = context;
        return;
    }

    this->startFramerTx(idx, data, context);
}

void LR2021Manager ::startFramerTx(FwIndexType idx, Fw::Buffer& data, const ComCfg::FrameContext& context) {
    RadioSlot& r = this->m_radio[idx];

    // FLRC burst: a burst frame is on the air (its credit already returned),
    // so this one waits in RAM and is keyed on that frame's TX_DONE.
    if (this->burstStage(r, data, context)) {
        return;
    }

    // The framer stack sends one frame per comStatus credit, so the routed
    // radio is normally idle here; any local failure drops the frame. A busy
    // channel is not a failure: txSend() holds the frame for a backoff and
    // the next credit is granted only once it is on the air.
    // A frame held back by a beacon may come up after a BER test took this radio: drop it as dataIn would.
    const bool berOwned = this->m_ber.active && ((idx == this->m_ber.txRadio) || (idx == this->m_ber.rxRadio));
    bool ok = false;
    if (!berOwned && data.isValid() && (data.getSize() > 0) && !r.workingBuffer.isValid() && !r.txInFlight) {
        this->stampTmFrame(data.getData(), data.getSize());
        r.workingBuffer = data;
        r.workingContext = context;
        r.relayFrame = false;
        r.beaconFrame = false;
        r.txAttempts = 0;
        ok = this->txSend(r);
        if (!ok) {
            r.workingBuffer = Fw::Buffer();
            r.workingContext = ComCfg::FrameContext();
            r.txHeld = false;
        } else if (r.txInFlight && !r.cadListening) {
            this->burstStart(r);
        }
    }
    if (!ok) {
        DEBUG("radio %d TX frame dropped", static_cast<int>(idx));
        this->log_WARNING_HI_TxFrameDropped(static_cast<U8>(idx));
        if (this->isConnected_dataReturnOut_OutputPort(0)) {
            this->dataReturnOut_out(0, data, context);
        }
        if (this->isConnected_comStatusOut_OutputPort(0)) {
            Fw::Success failure = Fw::Success::FAILURE;
            this->comStatusOut_out(0, failure);
        }
        // Closed until a successful setMode() re-opens the flow.
        this->m_comOpen = false;
    }
}

void LR2021Manager ::dataReturnIn_handler(FwIndexType portNum,
                                          Fw::Buffer& data,
                                          const ComCfg::FrameContext& context) {
    // Frees both radio-RX buffers and UART-RX buffers: all come from the same
    // buffer manager (our allocate port and the byte-stream driver's allocate
    // port point at it), so a plain deallocate returns them correctly.
    this->deallocate_out(0, data);
}

void LR2021Manager ::sdrReturnIn_handler(FwIndexType portNum, Fw::Buffer& fwBuffer) {
    this->extFrameReturn(fwBuffer, this->m_sdrContext);
}

void LR2021Manager ::hostReturnIn_handler(FwIndexType portNum, Fw::Buffer& fwBuffer) {
    this->extFrameReturn(fwBuffer, this->m_hostContext);
}

void LR2021Manager ::extFrameReturn(Fw::Buffer& fwBuffer, const ComCfg::FrameContext& context) {
    if (fwBuffer.getData() == this->m_beaconFrame) {
        // Beacon frames live in m_beaconFrame: nothing to free, no credit.
        this->m_beaconInFlight = false;
        this->m_beaconTxCount++;
        this->tlmWrite_BeaconTxCount(this->m_beaconTxCount);
        this->serviceBeacon();
        return;
    }
    if (this->isConnected_dataReturnOut_OutputPort(0)) {
        this->dataReturnOut_out(0, fwBuffer, context);
    }
    if (this->isConnected_comStatusOut_OutputPort(0)) {
        Fw::Success success = Fw::Success::SUCCESS;
        this->comStatusOut_out(0, success);
    }
}

void LR2021Manager ::drvConnected_handler(FwIndexType portNum) {
    // Intentionally empty: the single initial comStatus credit is emitted by
    // setMode(). See the declaration comment.
}

void LR2021Manager ::drvReceiveIn_handler(FwIndexType portNum,
                                          Fw::Buffer& recvBuffer,
                                          const Drv::ByteStreamStatus& recvStatus) {
    if (recvStatus != Drv::ByteStreamStatus::OP_OK) {
        // Receive failed: free the driver's buffer, nothing to forward.
        this->deallocate_out(0, recvBuffer);
        return;
    }
    // Forward uplink bytes to the frame accumulator with an empty context (the
    // byte-stream carries raw framed bytes, like a radio RX). The accumulator
    // and APID router downstream decide local-vs-radio routing.
    ComCfg::FrameContext emptyContext;
    this->dataOut_out(0, recvBuffer, emptyContext);
}

void LR2021Manager ::drvReceiveIn_overflowHook(FwIndexType portNum,
                                               Fw::Buffer& recvBuffer,
                                               const Drv::ByteStreamStatus& recvStatus) {
    // Queue full (thread stalled on a radio busy-wait): drop these UART bytes
    // rather than assert; the deframer resyncs on the next frame.
    this->deallocate_out(0, recvBuffer);
}

void LR2021Manager ::relayIn_handler(FwIndexType portNum, Fw::Buffer& data, const ComCfg::FrameContext& context) {
    // A complete frame routed to the radio by the APID router: transmit it
    // verbatim (fire-and-forget). relayUplink owns the buffer from here: LBT
    // may hold the frame, so it is freed only once sent or dropped.
    this->relayUplink(data);
}

void LR2021Manager ::relayUplink(Fw::Buffer& data) {
    // The RELAY route (unset: radio 0, the ground uplink relay's target)
    const FwIndexType idx = this->m_txRoute[RELAY_ROUTE];

    // UART target: synchronous send of the verbatim frame (no frame-count re-stamp)
    if (idx == UART_RADIO) {
        Drv::ByteStreamStatus st = Drv::ByteStreamStatus::OTHER_ERROR;
        if (data.isValid() && (data.getSize() > 0) && this->isConnected_drvSendOut_OutputPort(0)) {
            st = Drv::ByteStreamStatus::SEND_RETRY;
            for (FwIndexType i = 0; (st == Drv::ByteStreamStatus::SEND_RETRY) && (i < UART_RETRY_LIMIT); i++) {
                st = this->drvSendOut_out(0, data);
            }
        }
        if (st != Drv::ByteStreamStatus::OP_OK) {
            this->log_WARNING_HI_TxFrameDropped(static_cast<U8>(idx));
        }
        this->deallocate_out(0, data);
        this->relayDone(st == Drv::ByteStreamStatus::OP_OK);
        return;
    }

    // No radio behind the route (SDR / host / disabled): not sent
    if (idx >= NUM_RADIOS) {
        if (idx != DISABLED_RADIO) {
            this->log_WARNING_HI_TxFrameDropped(static_cast<U8>(idx));
        }
        this->deallocate_out(0, data);
        this->relayDone(false);
        return;
    }
    RadioSlot& r = this->m_radio[idx];

    // Drop the relay while a BER test owns this radio (it is mid raw test TX/RX).
    if (this->m_ber.active && ((idx == this->m_ber.txRadio) || (idx == this->m_ber.rxRadio))) {
        DEBUG("radio %d uplink relay dropped (BER test active)", static_cast<int>(idx));
        this->deallocate_out(0, data);
        this->relayDone(false);
        return;
    }

    if (r.poweredOff || !this->txAllowed(r)) {
        DEBUG("radio %d uplink relay dropped (powered off or RF not allowed)", static_cast<int>(idx));
        this->deallocate_out(0, data);
        this->relayDone(false);
        return;
    }

    // The relay frame becomes the slot's working frame (flagged relayFrame:
    // no dataReturnOut / comStatus credit) so LBT can hold it; txComplete()
    // frees it once it is sent or dropped.
    const U16 len = data.isValid() ? static_cast<U16>(data.getSize()) : 0;
    bool ok = false;
    if ((len > 0) && !r.workingBuffer.isValid() && !r.txInFlight) {
        r.workingBuffer = data;
        r.workingContext = ComCfg::FrameContext();
        r.relayFrame = true;
        r.txAttempts = 0;
        ok = this->txSend(r);
        if (!ok) {
            r.workingBuffer = Fw::Buffer();
            r.relayFrame = false;
            r.txHeld = false;
        }
    }
    if (ok) {
        DEBUG("radio %d relay TX %u bytes%s", static_cast<int>(idx), static_cast<unsigned>(len),
              r.txHeld ? " (held: channel busy)" : "");
    } else {
        DEBUG("radio %d uplink relay dropped (%u bytes, slot busy=%d)", static_cast<int>(idx),
              static_cast<unsigned>(len), static_cast<int>(r.workingBuffer.isValid() || r.txInFlight));
        this->log_WARNING_HI_TxFrameDropped(static_cast<U8>(idx));
        this->deallocate_out(0, data);
        this->relayDone(false);
    }
}

void LR2021Manager ::relayDone(bool sent) {
    if (this->isConnected_relayStatusOut_OutputPort(0)) {
        Fw::Success status = sent ? Fw::Success::SUCCESS : Fw::Success::FAILURE;
        this->relayStatusOut_out(0, status);
    }
}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

void LR2021Manager ::RadioReset_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 radio) {
    if (radio >= NUM_RADIOS) {
        this->log_WARNING_LO_BadRadioIndex(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    // radioInit() resets the chip and re-applies the chip-level config
    // (regulator, clocks, DIO routing / RF switches).
    RadioSlot& r = this->m_radio[radio];
    // radioInit() would switch the load switch back on: that is POWER ON's job.
    if (r.poweredOff) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    bool ok = this->radioInit(radio);
    if (ok && (r.mode != RadioMode::NONE)) {
        // Restore the previously active mode so the link comes back up.
        ok = this->setMode(radio, r.mode, r.freqHz, r.powerDbm);
    }
    this->cmdResponse_out(opCode, cmdSeq, ok ? Fw::CmdResponse::OK : Fw::CmdResponse::EXECUTION_ERROR);
}

void LR2021Manager ::RadioSetMode_cmdHandler(FwOpcodeType opCode,
                                             U32 cmdSeq,
                                             U8 radio,
                                             LR2021Manager_Mode mode,
                                             U32 tx_freq_hz,
                                             U32 rx_freq_hz,
                                             I8 power_dbm) {
    if (radio >= NUM_RADIOS) {
        this->log_WARNING_LO_BadRadioIndex(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    // One RF path per mode: both frequencies given, in the same band
    if ((tx_freq_hz == 0U) || (rx_freq_hz == 0U) || (isHfBand(tx_freq_hz) != isHfBand(rx_freq_hz))) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    RadioSlot& r = this->m_radio[radio];
    if (r.poweredOff) {
        // Nothing stored for a radio that cannot be set: POWER ON restores what it had
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    RadioMode target = RadioMode::NONE;
    switch (mode.e) {
        case LR2021Manager_Mode::FLRC:
            target = RadioMode::FLRC;
            break;
        case LR2021Manager_Mode::FSK:
            target = RadioMode::FSK;
            break;
        case LR2021Manager_Mode::CW:
            target = RadioMode::CW;
            break;
        default:
            break;
    }

    // The mode takes the TX frequency as its base one (band, PA / RX path) and
    // tunes to the two given. CW keys its carrier on the frequency the mode
    // init programs, the RX (rest) one: it is the TX frequency meanwhile.
    r.txFreqHz = tx_freq_hz;
    r.rxFreqHz = (target == RadioMode::CW) ? tx_freq_hz : rx_freq_hz;
    const bool ok = this->setMode(radio, target, tx_freq_hz, power_dbm);
    r.rxFreqHz = rx_freq_hz;
    if (ok) {
        this->log_ACTIVITY_HI_ModeSet(radio, mode);
    }
    this->cmdResponse_out(opCode, cmdSeq, ok ? Fw::CmdResponse::OK : Fw::CmdResponse::EXECUTION_ERROR);
}

void LR2021Manager ::RadioPower_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 radio, Fw::On power) {
    if (radio >= NUM_RADIOS) {
        this->log_WARNING_LO_BadRadioIndex(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    if (!this->isConnected_powerGpioWrite_OutputPort(radio)) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    RadioSlot& r = this->m_radio[radio];
    if (power == Fw::On::OFF) {
        // A running BER test keeps driving its radios until it finishes.
        if (this->m_ber.active && ((radio == this->m_ber.txRadio) || (radio == this->m_ber.rxRadio))) {
            this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::BUSY);
            return;
        }
        this->radioPowerOff(r);
    } else if (r.poweredOff) {
        if (!this->radioPowerOn(r)) {
            this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
            return;
        }
    } else {
        // Not switched off by this command: never touch a running radio.
        this->powerGpioWrite_out(radio, Fw::Logic::HIGH);
    }
    this->log_ACTIVITY_HI_PowerSet(radio, power);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void LR2021Manager ::RadioSetModulation_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 radio, LR2021Manager_Mode mode) {
    if (radio >= NUM_RADIOS) {
        this->log_WARNING_LO_BadRadioIndex(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    RadioSlot& r = this->m_radio[radio];
    if (r.mode == RadioMode::NONE) {
        this->log_WARNING_LO_RadioNotConfigured(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    RadioMode target = RadioMode::NONE;
    switch (mode.e) {
        case LR2021Manager_Mode::FLRC:
            target = RadioMode::FLRC;
            break;
        case LR2021Manager_Mode::FSK:
            target = RadioMode::FSK;
            break;
        case LR2021Manager_Mode::CW:
            target = RadioMode::CW;
            break;
        default:
            break;
    }
    const bool ok = this->setMode(radio, target, r.freqHz, r.powerDbm);
    if (ok) {
        this->log_ACTIVITY_HI_ModeSet(radio, mode);
    }
    this->cmdResponse_out(opCode, cmdSeq, ok ? Fw::CmdResponse::OK : Fw::CmdResponse::EXECUTION_ERROR);
}

void LR2021Manager ::RadioSetFreq_cmdHandler(FwOpcodeType opCode,
                                             U32 cmdSeq,
                                             U8 radio,
                                             LR2021Manager_FreqSelect select,
                                             U32 freq_hz) {
    if (radio >= NUM_RADIOS) {
        this->log_WARNING_LO_BadRadioIndex(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    RadioSlot& r = this->m_radio[radio];
    if (r.mode == RadioMode::NONE) {
        this->log_WARNING_LO_RadioNotConfigured(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    // The band (PA / RX path) is that of the active mode: RadioSetMode changes it
    if ((freq_hz == 0U) || (isHfBand(freq_hz) != isHfBand(r.freqHz))) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    // The mode is set again in both cases: it re-enters RX on the new RX
    // frequency and the next TX tunes to the new TX one
    switch (select.e) {
        case LR2021Manager_FreqSelect::TX:
            r.txFreqHz = freq_hz;
            break;
        case LR2021Manager_FreqSelect::RX:
            r.rxFreqHz = freq_hz;
            break;
        default:
            this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
            return;
    }
    const bool ok = this->setMode(radio, r.mode, r.freqHz, r.powerDbm);
    this->cmdResponse_out(opCode, cmdSeq, ok ? Fw::CmdResponse::OK : Fw::CmdResponse::EXECUTION_ERROR);
}

void LR2021Manager ::RadioSetPower_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 radio, I8 power_dbm) {
    if (radio >= NUM_RADIOS) {
        this->log_WARNING_LO_BadRadioIndex(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    RadioSlot& r = this->m_radio[radio];
    if (r.mode == RadioMode::NONE) {
        this->log_WARNING_LO_RadioNotConfigured(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    const bool ok = this->setMode(radio, r.mode, r.freqHz, power_dbm);
    this->cmdResponse_out(opCode, cmdSeq, ok ? Fw::CmdResponse::OK : Fw::CmdResponse::EXECUTION_ERROR);
}

void LR2021Manager ::RadioTxRoute_cmdHandler(FwOpcodeType opCode,
                                             U32 cmdSeq,
                                             LR2021Manager_RouteQueue source,
                                             LR2021Manager_RouteTarget target) {
    static_assert((LR2021Manager_RouteTarget::UHF == 0) && (LR2021Manager_RouteTarget::S_BAND == 1) &&
                      (LR2021Manager_RouteTarget::UART == UART_RADIO) && (LR2021Manager_RouteTarget::SDR == SDR_RADIO) &&
                      (LR2021Manager_RouteTarget::HOST == HOST_RADIO) &&
                      (LR2021Manager_RouteTarget::DISABLED == DISABLED_RADIO),
                  "RouteTarget values must be the route-table targets");
    static_assert((LR2021Manager_RouteQueue::BEACON == BEACON_ROUTE) && (LR2021Manager_RouteQueue::RELAY == RELAY_ROUTE) &&
                      (RELAY_ROUTE < TX_ROUTE_TABLE_SIZE),
                  "RouteQueue BEACON / RELAY values must be their route-table entries");
    if (((target == LR2021Manager_RouteTarget::SDR) && !this->isConnected_sdrOut_OutputPort(0)) ||
        ((target == LR2021Manager_RouteTarget::HOST) && !this->isConnected_hostOut_OutputPort(0))) {
        this->log_WARNING_LO_BadRouteTarget(target);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    // RouteQueue values are defined to match the comQueueIndex the topology
    // assigns each ComQueue queue (EVT=0, TLM=1, FILE=2); see the .fpp comment.
    const FwIndexType queueIndex = static_cast<FwIndexType>(source.e);
    this->setTxRoute(queueIndex, static_cast<FwIndexType>(target.e));
    this->log_ACTIVITY_HI_RouteSet(source, target);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void LR2021Manager ::RadioTxTest_cmdHandler(FwOpcodeType opCode,
                                            U32 cmdSeq,
                                            U8 radio,
                                            LR2021Manager_Mode mode,
                                            U32 freq_hz,
                                            I8 power_dbm,
                                            U32 duration_s) {
    if (radio >= NUM_RADIOS) {
        this->log_WARNING_LO_BadRadioIndex(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    RadioMode target = RadioMode::NONE;
    switch (mode.e) {
        case LR2021Manager_Mode::FLRC:
            target = RadioMode::FLRC;
            break;
        case LR2021Manager_Mode::FSK:
            target = RadioMode::FSK;
            break;
        default:
            break;
    }
    if (target == RadioMode::NONE) {
        // CW (unmodulated) is not a valid packet engine for a PRBS9 test.
        this->log_WARNING_HI_TxTestError(radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    // Non-blocking: txTest() keys the test carrier and schedules its own stop
    // in run() at the deadline (blocking here would overflow the async message
    // queue -> queue-full FATAL). The command returns as soon as the carrier
    // is keyed; TxTestDone is emitted later by run() when RX is restored.
    this->log_ACTIVITY_HI_TxTestStarted(radio, mode, duration_s);
    const bool ok = this->txTest(radio, target, freq_hz, power_dbm, duration_s);
    if (!ok) {
        this->log_WARNING_HI_TxTestError(radio);
    }
    this->cmdResponse_out(opCode, cmdSeq, ok ? Fw::CmdResponse::OK : Fw::CmdResponse::EXECUTION_ERROR);
}

void LR2021Manager ::RadioBerTest_cmdHandler(FwOpcodeType opCode,
                                             U32 cmdSeq,
                                             U8 tx_radio,
                                             U8 rx_radio,
                                             LR2021Manager_Mode mode,
                                             U32 freq_hz,
                                             I8 power_dbm,
                                             U32 num_packets,
                                             U16 payload_len,
                                             U32 interval_ms) {
    // 255 (BER_EXTERNAL) = the far end is the ground SDR: transmit only /
    // receive only.
    const bool txExt = (tx_radio == BER_EXTERNAL);
    const bool rxExt = (rx_radio == BER_EXTERNAL);
    if ((!txExt && (tx_radio >= NUM_RADIOS)) || (!rxExt && (rx_radio >= NUM_RADIOS))) {
        this->log_WARNING_LO_BadRadioIndex((!txExt && (tx_radio >= NUM_RADIOS)) ? tx_radio : rx_radio);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }

    // Only the packet engines can carry a raw pattern; CW is unmodulated.
    RadioMode target = RadioMode::NONE;
    switch (mode.e) {
        case LR2021Manager_Mode::FLRC:
            target = RadioMode::FLRC;
            break;
        case LR2021Manager_Mode::FSK:
            target = RadioMode::FSK;
            break;
        default:
            break;
    }

    // The minimum FLRC payload the radio accepts is FLRC_MIN_PAYLOAD; FSK
    // accepts any non-zero length.
    const U16 min_len = (target == RadioMode::FLRC) ? FLRC_MIN_PAYLOAD : 1;
    const bool valid = (target != RadioMode::NONE) && (tx_radio != rx_radio) &&
                       (txExt || (this->txAllowed(this->m_radio[tx_radio], freq_hz) && !this->m_radio[tx_radio].poweredOff)) &&
                       (rxExt || !this->m_radio[rx_radio].poweredOff) &&
                       (num_packets >= 1) && (num_packets <= BER_MAX_PACKETS) &&
                       (payload_len >= min_len) && (payload_len <= BER_MAX_PAYLOAD);
    if (!valid || this->m_ber.active) {
        // Invalid args, or a test is already running (reject rather than
        // clobber the one in progress).
        this->log_WARNING_HI_BerTestError(tx_radio, rx_radio);
        this->cmdResponse_out(opCode, cmdSeq,
                              this->m_ber.active ? Fw::CmdResponse::BUSY : Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }

    // Non-blocking: berStart arms both radios and the run() state machine
    // paces the TX / tallies the RX; BerTestDone is emitted by berFinish().
    this->log_ACTIVITY_HI_BerTestStarted(tx_radio, rx_radio, mode, num_packets);
    const bool ok = this->berStart(tx_radio, rx_radio, target, freq_hz, power_dbm, num_packets,
                                   payload_len, interval_ms);
    if (!ok) {
        this->m_ber.active = false;
        this->log_WARNING_HI_BerTestError(tx_radio, rx_radio);
    }
    this->cmdResponse_out(opCode, cmdSeq, ok ? Fw::CmdResponse::OK : Fw::CmdResponse::EXECUTION_ERROR);
}

}  // namespace LR2021
