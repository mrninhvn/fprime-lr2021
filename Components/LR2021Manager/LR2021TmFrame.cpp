// ======================================================================
// \title  LR2021TmFrame.cpp
// \author ninhdh4
// \brief  TM frame-count ownership for the LR2021Manager component.
//
// The ground (YAMCS) treats a gap in the VC frame count as frame loss, and
// CCSDS 132.0-B wants one master channel count for every virtual channel of
// a spacecraft on a physical channel. So this component owns the counts at
// egress: stampTmFrame() re-stamps the master / virtual channel frame counts
// of every TM frame of the configured SCID/VCID in send order (any radio,
// UART, SDR or host) and recomputes its FECF. The master channel count is
// kept per output (each is its own physical channel), the virtual channel
// count is one for all outputs. With setRelayMcStamp(), relay frames
// (relayIn) of that SCID on another virtual channel get the master channel
// count of their output; their virtual channel count is the sender's.
// ======================================================================

#include "Components/LR2021Manager/LR2021Manager.hpp"

#include <Svc/Ccsds/Utils/CRC16.hpp>

namespace LR2021 {

namespace {

// TM primary header (CCSDS 132.0-B): GVCID (2), MC count, VC count, data field status (2)
constexpr FwSizeType TM_MC_COUNT_OFFSET = 2;
constexpr FwSizeType TM_VC_COUNT_OFFSET = 3;
constexpr FwSizeType TM_FECF_SIZE = 2;
constexpr U16 TM_SCID_OFFSET = 4;
constexpr U16 TM_VCID_OFFSET = 1;

void putU16(U8* at, U16 value) {
    at[0] = static_cast<U8>(value >> 8);
    at[1] = static_cast<U8>(value);
}

}  // namespace

void LR2021Manager ::setTmFraming(U16 scid, U8 vcid, U16 frameSize) {
    FW_ASSERT(frameSize <= TM_FRAME_MAX_SIZE, static_cast<FwAssertArgType>(frameSize));
    FW_ASSERT(frameSize >= TM_FRAME_MIN_SIZE, static_cast<FwAssertArgType>(frameSize));
    this->m_tmScid = scid;
    this->m_tmVcid = vcid;
    this->m_tmFrameSize = frameSize;
    this->m_tmFraming = true;
}

void LR2021Manager ::setRelayMcStamp(bool enable) {
    this->m_relayMcStamp = enable;
}

void LR2021Manager ::stampTmFrame(U8* frame, FwSizeType len, FwIndexType target, bool relay) {
    if (!this->m_tmFraming || (frame == nullptr) || (len != this->m_tmFrameSize) ||
        (relay && !this->m_relayMcStamp) || (target < 0) || (target >= DISABLED_RADIO)) {
        return;
    }
    U8& mcCount = this->m_mcFrameCount[target];
    const U16 frameId = static_cast<U16>((frame[0] << 8) | frame[1]);
    if (((frameId >> 14) != 0) || (((frameId >> TM_SCID_OFFSET) & 0x3FF) != this->m_tmScid)) {
        return;  // not a TM frame of our spacecraft
    }
    if (relay) {
        // Another sender's virtual channel: its VC count stays, the MC count is ours
        frame[TM_MC_COUNT_OFFSET] = mcCount++;  // U8, wraps modulo 256
    } else if (((frameId >> TM_VCID_OFFSET) & 0x7) == this->m_tmVcid) {
        frame[TM_MC_COUNT_OFFSET] = mcCount++;
        frame[TM_VC_COUNT_OFFSET] = this->m_vcFrameCount++;
    } else {
        return;  // not a frame of our TM virtual channel
    }
    const U16 crc = Svc::Ccsds::Utils::CRC16::compute(frame, static_cast<U32>(len - TM_FECF_SIZE));
    putU16(&frame[len - TM_FECF_SIZE], crc);
}

}  // namespace LR2021
