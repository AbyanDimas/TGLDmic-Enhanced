// Phase 3: replay the Linux SOF IPC3 sequence for PCM 6 "DMIC" (pipeline 10) and capture 1 s
// of 4-channel 48 kHz S32_LE audio from the internal mic array into an OSData snapshot.
// Host side mirrors Linux hda_dsp_stream_hw_params() + hda_dsp_pcm_trigger(); all polled.
#include "TGLDmic.hpp"
#include "TGLDmicShared.h"
#include "Regs.hpp"
#include "IpcReplay.hpp"
#include "AcerDmicProfile.hpp"
#include "EnhancedChecks.hpp"
#include <IOKit/IOLib.h>
#include <kern/clock.h>

#define LOG(fmt, ...) logLine(fmt, ##__VA_ARGS__)
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

namespace {
constexpr uint32_t SD_CTL_INT_MASK = 0x1C, SD_TAG_MASK = 0xFu << 20;
constexpr uint32_t VS_DPIB_BASE = 0x1084, VS_DPIB_STRIDE = 0x20;
constexpr uint32_t SPB_SPBFCCTL = 0x04;
constexpr uint32_t RING_BYTES = 0x10000, PERIOD_BYTES = 0x4000, PAGES = RING_BYTES / 4096;
constexpr uint16_t FMT_48K_32BIT_4CH = 0x0043;       // BASE 48k, BITS=100 (32), CHAN=3
constexpr uint32_t FRAME_BYTES = 16;                  // 4 ch x 4 bytes
constexpr uint32_t SNAPSHOT_BYTES = 48000 * FRAME_BYTES; // 1 s
constexpr uint32_t CAPTURE_SECONDS = 8, ENV_STEP_BYTES = 4800 * FRAME_BYTES; // envelope: 100 ms steps
}

void TGLDmic::capFail(const char *what, uint32_t value) {
    snprintf(captureResult, sizeof(captureResult), "FAIL %s (0x%08x)", what, value);
    LOG("cap: %s", captureResult);
    captureState = 2;
}

void TGLDmic::ackDspNotification() {
    uint32_t tdr = d32(DSP::HIPCTDR);
    if (tdr == 0xFFFFFFFF || !(tdr & DSP::IPC_BUSY)) return;
    LOG("cap: DSP notification 0x%08x (mbox hdr size %u cmd 0x%08x)", tdr & 0x7FFFFFFF,
        d32(DSP::MBOX_UP), d32(DSP::MBOX_UP + 4));
    dw32(DSP::HIPCTDR, tdr | DSP::IPC_BUSY);                  // W1C
    dw32(DSP::HIPCTDA, d32(DSP::HIPCTDA) | DSP::IPC_DONE);
}

// IPC3 on cAVS 2.5: message in host_box (0xA0000), HIPCIDR = BUSY; DSP sets HIPCIDA.DONE and
// writes the reply {size, cmd, error, ...} back into host_box.
bool TGLDmic::ipcSend(const uint32_t *msg, uint32_t words, uint32_t *reply, uint32_t replyWords) {
    if (!msg || words < 2 || !Enhanced::ipcRequest(words, msg[0]) ||
        replyWords > 64 || (replyWords && !reply) || !dsp || !bar4 ||
        bar4->getLength() < DSP::MBOX_DOWN + 256u) {
        LOG("cap: invalid IPC request or mailbox"); return false;
    }
    if (d32(DSP::HIPCIDR) & DSP::IPC_BUSY) { LOG("cap: IPC channel busy before send"); return false; }
    for (uint32_t i = 0; i < words; i++) dw32(DSP::MBOX_DOWN + 4 * i, msg[i]);
    dw32(DSP::HIPCIDR, DSP::IPC_BUSY);
    uint32_t a = 0;
    for (uint32_t t = 0; t < 500000; t += 10) {
        a = d32(DSP::HIPCIDA);
        if (a == 0xFFFFFFFF) return false;
        if (a & DSP::IPC_DONE) break;
        ackDspNotification();
        IODelay(10);
    }
    if (!(a & DSP::IPC_DONE)) { LOG("cap: IPC 0x%08x timeout, HIPCIDR 0x%08x", msg[1], d32(DSP::HIPCIDR)); return false; }
    uint32_t rsize = d32(DSP::MBOX_DOWN), rcmd = d32(DSP::MBOX_DOWN + 4);
    int32_t err = (int32_t)d32(DSP::MBOX_DOWN + 8);
    const bool valid = Enhanced::ipcReply(rsize, bar4->getLength() - DSP::MBOX_DOWN) &&
                       rsize <= 256;
    for (uint32_t i = 0; reply && i < replyWords; i++)
        reply[i] = valid && i < rsize / 4 ? d32(DSP::MBOX_DOWN + 4 * i) : 0;
    dw32(DSP::HIPCIDA, a | DSP::IPC_DONE);                    // W1C
    if (!valid) { LOG("cap: malformed IPC reply size %u", rsize); return false; }
    if (err < 0) { LOG("cap: IPC 0x%08x -> error %d (reply size %u cmd 0x%08x)", msg[1], err, rsize, rcmd); return false; }
    return true;
}

bool TGLDmic::replay(const IpcMsg *list, uint32_t count, const char *phase) {
    for (uint32_t i = 0; i < count; i++) {
        const IpcMsg &m = list[i];
        uint32_t buf[64];
        if (!m.data || m.words < 2 || m.words > COUNT(buf) || !Enhanced::ipcRequest(m.words, m.data[0]) || m.data[1] != m.cmd || (m.patch == kPatchPcmParams && m.words <= kPcmParamPeriod)) { capFail("IPC message too large", m.words); return false; }
        memcpy(buf, m.data, m.words * 4);
        uint32_t reply[5] {};
        if (m.patch == kPatchPcmParams) {
            buf[kPcmParamPhy] = (uint32_t)ptBuf.iova;
            buf[kPcmParamPages] = PAGES;
            buf[kPcmParamSize] = RING_BYTES;
            buf[kPcmParamTagCh] = ((adlCapture ? AcerDmic::channels : 4u) << 16) | capStreamTag;
            buf[kPcmParamPeriod] = PERIOD_BYTES;
        }
        if (!ipcSend(buf, m.words, reply, 5)) {
            char what[48]; snprintf(what, sizeof(what), "%s[%u] %s", phase, i, m.name);
            capFail(what, m.cmd); return false;
        }
        if (m.patch == kPatchPcmParams) LOG("cap: PCM_PARAMS ok, comp %u posn_offset 0x%x", reply[3], reply[4]);
    }
    LOG("cap: %s: %u IPC messages ok", phase, count);
    return true;
}

bool TGLDmic::prepareCaptureStream(uint32_t idx, uint32_t tag) {
    if (!Enhanced::validStream(idx, numIn, tag) ||
        !ringBuf.virt || !ptBuf.virt || !capBdl.virt ||
        !Enhanced::validPageRange(ringBuf.iova, RING_BYTES) ||
        !Enhanced::validPageRange(ptBuf.iova, 4096) ||
        !Enhanced::validPageRange(capBdl.iova, 4096) ||
        ringBuf.size < RING_BYTES || ptBuf.size < 4096 || capBdl.size < 4096) {
        capFail("invalid DMA range or stream", idx); return false;
    }
    uint32_t sd = sdOffset(idx);
    // page table for the DSP host component: 20-bit PFNs packed 2.5 bytes each (snd_sof_create_page_table)
    uint8_t *pt = ptBuf.virt;
    for (uint32_t i = 0; i < PAGES; i++) {
        uint32_t pfn = (uint32_t)((ringBuf.iova + i * 4096ULL) >> 12);
        uint8_t *p = pt + ((5 * i) >> 1);
        uint32_t v = (i & 1) ? ((p[0] & 0xF) | (pfn << 4)) : pfn;
        p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
    }
    struct Bdle { uint32_t lo, hi, len, ioc; };
    auto bdl = reinterpret_cast<Bdle *>(capBdl.virt);
    for (uint32_t i = 0; i < RING_BYTES / PERIOD_BYTES; i++) {
        uint64_t a = ringBuf.iova + i * PERIOD_BYTES;
        bdl[i] = { (uint32_t)a, (uint32_t)(a >> 32), PERIOD_BYTES, 0 };
    }
    ptBuf.sync(); capBdl.sync();

    w32(ppOffset + HDA::PP_PPCTL, r32(ppOffset + HDA::PP_PPCTL) | (1u << idx));   // decouple -> DSP
    if (spbOffset) w32(spbOffset + SPB_SPBFCCTL, r32(spbOffset + SPB_SPBFCCTL) & ~(1u << idx));  // no SPIB for capture
    if (!streamStopReset(sd)) { capFail("capture stream reset", r32(sd)); return false; }
    w32(sd + HDA::SD_BDPL, 0); w32(sd + HDA::SD_BDPU, 0);
    w32(sd, (r32(sd) & ~SD_TAG_MASK) | (tag << HDA::SD_CTL_TAG_SHIFT));
    w32(sd + HDA::SD_CBL, RING_BYTES);
    w16(sd + HDA::SD_FMT, adlCapture ? AcerDmic::hdaFormat : FMT_48K_32BIT_4CH);
    w16(sd + HDA::SD_LVI, RING_BYTES / PERIOD_BYTES - 1);
    w32(sd + HDA::SD_BDPL, (uint32_t)capBdl.iova);
    w32(sd + HDA::SD_BDPU, (uint32_t)(capBdl.iova >> 32));
    LOG("cap: stream %u (sd 0x%x) tag %u ring %u B @iova 0x%llx, page table @0x%llx, bdl @0x%llx", idx, sd, tag,
        RING_BYTES, (unsigned long long)ringBuf.iova, (unsigned long long)ptBuf.iova, (unsigned long long)capBdl.iova);
    return true;
}

bool TGLDmic::ensureCaptureBuffers() {
    if (ringBuf.mem && ptBuf.mem && capBdl.mem) return true;
    releaseCaptureBuffers();
    if (ringBuf.alloc(pci, RING_BYTES) && ptBuf.alloc(pci, 4096) && capBdl.alloc(pci, 4096)) return true;
    releaseCaptureBuffers();
    return false;
}

void TGLDmic::releaseCaptureBuffers() {
    ringBuf.release(); ptBuf.release(); capBdl.release();
}

// DSP still running SOF? (an HDA driver reset or D3 would have powered the core off). Logs the reason.
bool TGLDmic::dspAlive(bool logReason) {
    const char *why = nullptr;
    uint32_t cs = 0;
    if (!dsp) why = "BAR4 not mapped";
    else if (bootState != 1) why = "never booted";
    else if (!memoryDecoded()) why = "PCI memory decoding off";
    else if (!inD0()) why = "controller not in D0";
    else {
        cs = d32(DSP::ADSPCS);
        if (cs == 0xFFFFFFFF) why = "ADSPCS reads all-ones";
        else if (!(cs & (1u << 24))) why = "core0 not powered (CPA=0)";
        else if (cs & (1u << 8)) why = "core0 stalled";
        else if (cs & 1u) why = "core0 in reset";
    }
    if (why && logReason) LOG("svc: DSP not alive: %s (ADSPCS 0x%08x, GCTL 0x%08x)", why, cs, hda ? r32(HDA::GCTL) : 0);
    return !why;
}

// Host stream prepare + IPC setup + host DMA run + IPC trigger start (hda_dsp_pcm_hw_params/trigger order)
bool TGLDmic::pipelineStart() {
    if (platformFamily == kPlatformAlderLake) return adlService && startAcerService();
    if (streaming) return true;
    const uint32_t idx = capInIndex, sd = sdOffset(idx);
    // Refuse only if the HDA driver itself is running this descriptor right now (RUN set while it is
    // still coupled to the link). A past observation is not enough: it may have been our own stream.
    if ((r32(sd) & HDA::SD_CTL_RUN) && !(r32(ppOffset + HDA::PP_PPCTL) & (1u << idx))) {
        char failMsg[64];
        snprintf(failMsg, sizeof(failMsg), "input stream %u in use by HDA driver", idx);
        capFail(failMsg, idx); return false;
    }
    everRunning &= ~(1u << idx);
    if (!ensureCaptureBuffers()) { capFail("DMA alloc", 0); return false; }
    bzero(ringBuf.virt, ringBuf.size);
    if (!prepareCaptureStream(idx, capStreamTag)) return false;
    if (!replay(kIpc_setup, COUNT(kIpc_setup), "setup")) { pipelineStop(); return false; }
    setupDone = true;
    w32(sd, r32(sd) | HDA::SD_CTL_RUN | SD_CTL_INT_MASK);
    uint32_t v;
    bool fifoReady = pollHda(sd, 0x20000000, 0x20000000, 5000, &v);
    LOG("cap: host DMA running, CTL 0x%08x (FIFORDY %s)", v, fifoReady ? "yes" : "no");
    if (!replay(kIpc_start, COUNT(kIpc_start), "start")) { pipelineStop(); return false; }
    triggered = true;
    streaming = true;
    generation++;
    return true;
}

// IPC trigger stop, host DMA stop, PCM free, free widgets, release the descriptor (hda_dsp_pcm_trigger/hw_free)
void TGLDmic::pipelineStop() {
    if (adlService) { stopAcerService(); return; }
    const uint32_t idx = capInIndex, sd = sdOffset(idx);
    if (triggered && dsp) replay(kIpc_stop, 1, "stop");
    w32(sd, r32(sd) & ~(HDA::SD_CTL_RUN | SD_CTL_INT_MASK));
    pollHda(sd, HDA::SD_CTL_RUN, 0, 5000);
    if (setupDone && dsp) {
        if (triggered) replay(kIpc_stop + 1, COUNT(kIpc_stop) - 1, "pcm-free");
        replay(kIpc_teardown, COUNT(kIpc_teardown), "teardown");
    }
    streamStopReset(sd);
    w32(sd + HDA::SD_BDPL, 0); w32(sd + HDA::SD_BDPU, 0);
    w32(sd, r32(sd) & ~SD_TAG_MASK);
    w32(ppOffset + HDA::PP_PPCTL, r32(ppOffset + HDA::PP_PPCTL) & ~(1u << idx));
    triggered = setupDone = streaming = false;
}

// ---------------- Phase 4 service API ----------------
IOReturn TGLDmic::gatedStart(OSObject *o, void *, void *, void *, void *) {
    auto self = OSDynamicCast(TGLDmic, o);
    if (!self) return kIOReturnBadArgument;
    if (!self->serviceMode || (self->platformFamily == kPlatformAlderLake && !self->adlService)) return kIOReturnUnsupported;
    if (self->adlService && (self->captureQuarantined || self->loaderQuarantined || !self->ready || self->samples < 15)) return kIOReturnNotReady;
    if (self->adlService && self->startCount) return kIOReturnExclusiveAccess;
    const uint64_t tNow = self->nowMs();
    if (!self->dspAlive(false) && Enhanced::shouldBackoffCsme(tNow, self->csmeRetryAfterMs)) {
        if (tNow >= self->lastBackoffLogMs + 10000ULL) {
            self->lastBackoffLogMs = tNow;
            self->LOG("svc: start deferred - CSME backoff active (%s, %llu ms left)",
                      self->csmeState, (unsigned long long)(self->csmeRetryAfterMs - tNow));
        }
        self->publish();
        return kIOReturnNoDevice;
    }
    if (self->startCount++ > 0 && self->streaming) return kIOReturnSuccess;
    // Hold power first: this wakes the HDA driver, which takes the controller out of reset.
    bool powered = self->holdPower();
    if (!powered || !self->tryInit()) {
        self->startCount--;
        if (self->startCount == 0) self->releasePower();
        self->LOG("svc: start refused (%s)", powered ? "controller registers not readable" : "controller did not come out of reset/D3");
        return kIOReturnNotReady;
    }
    if (!self->dspAlive(true)) {
        self->LOG("svc: DSP not running - booting");
        self->keepRunning = true;
        if (!self->bootDsp()) {
            self->startCount--;
            if (self->startCount == 0) { self->keepRunning = false; if (!self->loaderQuarantined) self->releasePower(); }
            self->publish();
            return kIOReturnNoDevice;
        }
    }
    if (self->adlService) self->adlDspOwned = true;
    bool ok = self->pipelineStart();
    if (!ok && --self->startCount == 0) {
        if (self->adlService) self->finishAcerService();
        else { self->corePowerDown(); self->gating(true); self->keepRunning = false; self->releasePower(); }
    }
    self->LOG("svc: start (clients %u) -> %s", self->startCount, ok ? "streaming" : self->captureResult);
    self->publish();
    return ok ? kIOReturnSuccess : kIOReturnIOError;
}

IOReturn TGLDmic::gatedStop(OSObject *o, void *, void *, void *, void *) {
    auto self = OSDynamicCast(TGLDmic, o);
    if (!self) return kIOReturnBadArgument;
    if (self->startCount == 0) return kIOReturnSuccess;
    if (--self->startCount == 0) {
        // Last client: stop the pipeline, power the DSP down cleanly, let the controller idle again.
        if (self->adlService) {
            self->finishAcerService();
            self->publish();
            return self->captureQuarantined ? kIOReturnIOError : kIOReturnSuccess;
        }
        if (self->streaming || self->setupDone) self->pipelineStop();
        self->corePowerDown();
        self->gating(true);
        self->keepRunning = false;
        self->releasePower();
        self->LOG("svc: stopped (no clients), DSP powered down, power released");
        self->publish();
    }
    return kIOReturnSuccess;
}

// System sleep / parent power-down while streaming: the DSP will lose state, so stop cleanly.
IOReturn TGLDmic::gatedPowerLost(OSObject *o, void *, void *, void *, void *) {
    auto self = OSDynamicCast(TGLDmic, o);
    if (!self) return kIOReturnBadArgument;
    if (self->adlService) {
        self->finishAcerService();
        self->publish();
        return kIOReturnSuccess;
    }
    if (self->streaming || self->setupDone) {
        self->LOG("svc: power going down while streaming - stopping pipeline");
        self->pipelineStop();
        self->corePowerDown();
        self->gating(true);
    }
    return kIOReturnSuccess;
}

bool TGLDmic::holdPower() {
    if (pmJoined && pmState != 1) changePowerStateTo(1);
    for (uint32_t t = 0; t < 3000; t += 10) {
        if (memoryDecoded() && inD0() && r32(HDA::GCTL) != 0xFFFFFFFF && (r32(HDA::GCTL) & 1)) {
            if (t) LOG("svc: controller usable after %u ms (HDA driver power state %u)", t, pmParent ? (unsigned)pmParent->getPowerState() : 0u);
            return true;
        }
        IOSleep(10);
    }
    LOG("svc: controller still not usable after 3 s (CMD 0x%04x D0 %d GCTL 0x%08x, HDA driver power state %u, ours %lu)",
        pci->configRead16(kIOPCIConfigCommand), inD0(), memoryDecoded() ? r32(HDA::GCTL) : 0,
        pmParent ? (unsigned)pmParent->getPowerState() : 0u, pmState);
    return false;
}

void TGLDmic::releasePower() {
    if (pmJoined) changePowerStateTo(0);
}

IOReturn TGLDmic::gatedEnsureBuffers(OSObject *o, void *, void *, void *, void *) {
    auto self = OSDynamicCast(TGLDmic, o);
    return (self && self->ensureCaptureBuffers()) ? kIOReturnSuccess : kIOReturnNoMemory;
}

IOReturn TGLDmic::clientStart() { return gate ? gate->runAction(gatedStart) : kIOReturnNotReady; }
IOReturn TGLDmic::clientStop()  { return gate ? gate->runAction(gatedStop) : kIOReturnNotReady; }

IOReturn TGLDmic::readPosition(uint64_t *dpibBytes, uint64_t *hostTime, uint64_t *gen) {
    if (adlService) return gate ? gate->runAction(gatedPosition, dpibBytes, hostTime, gen) : kIOReturnNotReady;
    if (!streaming || !hda || !memoryDecoded() || !inD0()) return kIOReturnNotReady;
    uint32_t d = r32(VS_DPIB_BASE + VS_DPIB_STRIDE * capInIndex);
    *hostTime = mach_absolute_time();
    if (d == 0xFFFFFFFF) return kIOReturnNoDevice;
    *dpibBytes = d % RING_BYTES;
    *gen = generation;
    return kIOReturnSuccess;
}

IOMemoryDescriptor *TGLDmic::ringMemory() {
    if (!serviceMode || (platformFamily == kPlatformAlderLake && !adlService)) return nullptr;
    if (!gate || gate->runAction(gatedEnsureBuffers) != kIOReturnSuccess) return nullptr;
    if (!ringBuf.mem) return nullptr;
    ringBuf.mem->retain();
    return ringBuf.mem;
}

uint32_t TGLDmic::stateBits() {
    return (dspAlive() ? kTGLDmicStateDspUp : 0u) |
           (streaming ? kTGLDmicStateStreaming : 0u) |
           (serviceMode ? kTGLDmicStateService : 0u) |
           (csmeMissing ? kTGLDmicStateCsmeMissing : 0u) |
           ((captureQuarantined || loaderQuarantined) ? kTGLDmicStateQuarantined : 0u) |
           (Enhanced::shouldBackoffCsme(nowMs(), csmeRetryAfterMs) ? kTGLDmicStateCsmeBackoff : 0u);
}

bool TGLDmic::captureTest() {
    captureState = 0;
    LOG("cap: === phase 3 DMIC capture test ===");
    const uint32_t idx = capInIndex, dpib = VS_DPIB_BASE + VS_DPIB_STRIDE * idx;
    OSSafeReleaseNULL(capSnap);
    capSnap = OSData::withCapacity(SNAPSHOT_BYTES);
    bool ok = false;
    do {
        if (!capSnap) { capFail("snapshot alloc", 0); break; }
        if (!pipelineStart()) break;

        // Stream CAPTURE_SECONDS s (after 0.25 s warm-up). Keep the loudest 1-s block as the snapshot
        // and a per-100 ms mean |x| envelope (ch0) for the whole run.
        uint8_t *block = static_cast<uint8_t *>(IOMalloc(SNAPSHOT_BYTES));
        if (!block) { capFail("block alloc", 0); break; }
        capSnap->appendByte(0, SNAPSHOT_BYTES);                 // fixed-size, overwritten with the loudest block
        uint8_t *snapBytes = static_cast<uint8_t *>(const_cast<void *>(capSnap->getBytesNoCopy()));
        uint32_t blockLen = 0;
        uint64_t bestEnergy = 0, blockEnergy = 0, envAcc = 0, total = 0;
        uint32_t envFrames = 0, envCount = 0, blocks = 0, bestBlock = 0;
        uint32_t readPos = r32(dpib) % RING_BYTES, skip = 12000 * FRAME_BYTES, waited = 0;
        const uint32_t limitMs = CAPTURE_SECONDS * 1000 + 2000;
        while (blocks < CAPTURE_SECONDS && waited < limitMs) {
            IOSleep(10); waited += 10;
            uint32_t pos = r32(dpib) % RING_BYTES;
            ringBuf.invalidate();
            uint32_t avail = (pos + RING_BYTES - readPos) % RING_BYTES;
            avail -= avail % FRAME_BYTES;
            total += avail;
            while (avail && blocks < CAPTURE_SECONDS) {
                uint32_t chunk = min(avail, RING_BYTES - readPos);
                if (skip) { uint32_t s = min(chunk, skip); skip -= s; readPos = (readPos + s) % RING_BYTES; avail -= s; continue; }
                uint32_t take = min(chunk, SNAPSHOT_BYTES - blockLen);
                const int32_t *smp = reinterpret_cast<const int32_t *>(ringBuf.virt + readPos);
                for (uint32_t f = 0; f < take / FRAME_BYTES; f++) {
                    int64_t x = smp[f * 4]; uint64_t a = (uint64_t)(x < 0 ? -x : x);
                    blockEnergy += a >> 8; envAcc += a;
                    if (++envFrames == ENV_STEP_BYTES / FRAME_BYTES) {
                        if (envCount < kEnvMax) env[envCount++] = (uint32_t)(envAcc / envFrames);
                        envAcc = 0; envFrames = 0;
                    }
                }
                memcpy(block + blockLen, ringBuf.virt + readPos, take);
                blockLen += take;
                readPos = (readPos + take) % RING_BYTES; avail -= take;
                if (blockLen == SNAPSHOT_BYTES) {
                    if (blockEnergy > bestEnergy || blocks == 0) {
                        bestEnergy = blockEnergy; bestBlock = blocks;
                        memcpy(snapBytes, block, SNAPSHOT_BYTES);
                    }
                    blocks++; blockEnergy = 0; blockLen = 0;
                }
            }
        }
        IOFree(block, SNAPSHOT_BYTES);
        envLen = envCount;
        capBytes = total;
        LOG("cap: streamed %llu bytes in %u ms (expect ~768 B/ms), %u x 1 s blocks, loudest = block %u",
            (unsigned long long)total, waited, blocks, bestBlock);
        for (uint32_t i = 0; i + 10 <= envCount; i += 10)
            LOG("cap: env %us: %u %u %u %u %u %u %u %u %u %u", i / 10, env[i], env[i+1], env[i+2], env[i+3], env[i+4],
                env[i+5], env[i+6], env[i+7], env[i+8], env[i+9]);
        if (blocks < 1) { capFail("DMA position did not advance", r32(dpib)); break; }

        // per-channel peak and mean |x| over the snapshot (S32_LE, 4 ch interleaved)
        auto s = static_cast<const int32_t *>(capSnap->getBytesNoCopy());
        uint32_t frames = capSnap->getLength() / FRAME_BYTES;
        uint64_t sum[4] {};
        for (uint32_t f = 0; f < frames; f++)
            for (uint32_t c = 0; c < 4; c++) {
                int64_t x = s[f * 4 + c]; uint32_t a = (uint32_t)(x < 0 ? -x : x);
                if (a > chPeak[c]) chPeak[c] = a;
                sum[c] += a;
            }
        for (uint32_t c = 0; c < 4; c++) chMeanAbs[c] = frames ? (uint32_t)(sum[c] / frames) : 0;
        LOG("cap: peak |x| ch0 %u ch1 %u ch2 %u ch3 %u (full scale 2147483647)", chPeak[0], chPeak[1], chPeak[2], chPeak[3]);
        LOG("cap: mean |x| ch0 %u ch1 %u ch2 %u ch3 %u", chMeanAbs[0], chMeanAbs[1], chMeanAbs[2], chMeanAbs[3]);
        bool signal = chMeanAbs[0] || chMeanAbs[1] || chMeanAbs[2] || chMeanAbs[3];
        snprintf(captureResult, sizeof(captureResult), signal ? "OK %u frames, signal present" : "DMA OK but all-zero samples",
                 frames);
        captureState = signal ? 1 : 2;
        ok = signal;
    } while (false);

    pipelineStop();
    if (!serviceMode) releaseCaptureBuffers();
    LOG("cap: done: %s", captureResult);
    return ok;
}

// Native Acer validation path. No HAL service or raw audio in IORegistry on this RC.
bool TGLDmic::captureAcer() {
    if (!adlCapture || !dspAlive() || !hda || !bar0 || !ppOffset) return false;
    captureState = 0; capBytes = 0;
    bzero(chPeak, sizeof(chPeak)); bzero(chMeanAbs, sizeof(chMeanAbs));
    uint32_t idx = UINT32_MAX;
    for (uint32_t n = numIn; n > 0; --n) {
        uint32_t candidate = n - 1;
        if (VS_DPIB_BASE + VS_DPIB_STRIDE * candidate + 4 > bar0->getLength()) continue;
        if (Enhanced::idleStream(r32(sdOffset(candidate)), r32(ppOffset + HDA::PP_PPCTL), everRunning, candidate)) {
            bool tagUsed = false;
            for (uint32_t j=0; j<numIn; ++j)
                if (j != candidate && ((r32(sdOffset(j)) >> HDA::SD_CTL_TAG_SHIFT) & 15u) == n) tagUsed = true;
            if (!tagUsed) { idx = candidate; capStreamTag = n; break; }
        }
    }
    if (idx == UINT32_MAX) { capFail("no idle capture descriptor", 0); return false; }
    capInIndex = idx;
    const uint32_t sd = sdOffset(idx), dpib = VS_DPIB_BASE + VS_DPIB_STRIDE * idx;
    if (!ensureCaptureBuffers()) { capFail("capture DMA alloc", 0); return false; }
    if (!memoryDecoded() || !inD0() ||
        !Enhanced::idleStream(r32(sd), r32(ppOffset + HDA::PP_PPCTL), everRunning, idx)) {
        releaseCaptureBuffers(); capFail("capture descriptor changed", idx); return false;
    }
    const uint32_t savedSpb = spbOffset ? r32(spbOffset + SPB_SPBFCCTL) : 0;
    captureOwned = true;
    bool complete = false, started = false, ok = false;
    uint64_t sums[2] {}, frames = 0;
    do {
        bzero(ringBuf.virt, ringBuf.size); ringBuf.sync();
        bzero(ptBuf.virt, ptBuf.size);
        if (!prepareCaptureStream(idx, capStreamTag)) break;
        if (!replay(AcerDmic::setup, COUNT(AcerDmic::setup), "acer-setup")) break;
        complete = true;
        w32(sd, r32(sd) | HDA::SD_CTL_RUN);
        if (!pollHda(sd, HDA::SD_CTL_RUN, HDA::SD_CTL_RUN, 5000)) { capFail("capture RUN", idx); break; }
        if (!replay(AcerDmic::start, COUNT(AcerDmic::start), "acer-start")) break;
        started = true;
        LOG("acer: capturing 8 seconds, speak near microphone; metrics only");
        uint32_t raw = r32(dpib);
        if (raw == UINT32_MAX) { capFail("DPIB unavailable", raw); break; }
        uint32_t prev = (raw % RING_BYTES) & ~7u;
        uint32_t idle=0;
        for (uint32_t i=0; i<800; ++i) {
            IOSleep(10);
            if (!memoryDecoded() || !inD0()) { capFail("power lost", idx); break; }
            raw=r32(dpib);
            if (raw == UINT32_MAX) { capFail("DPIB unavailable", raw); break; }
            uint32_t pos=(raw % RING_BYTES) & ~7u;
            uint32_t available=(pos+RING_BYTES-prev)%RING_BYTES;
            if (!available) { if (++idle>=100) { capFail("DMA stalled", pos); break; } continue; }
            idle=0;
            ringBuf.invalidate();
            for (uint32_t off=0; off<available; off+=8) {
                const int32_t *v=reinterpret_cast<const int32_t *>(ringBuf.virt+(prev+off)%RING_BYTES);
                for(uint32_t c=0;c<2;++c) {
                    int64_t x=v[c]; uint32_t a=(uint32_t)(x<0?-x:x);
                    if(a>chPeak[c]) chPeak[c]=a;
                    sums[c]+=a;
                }
                ++frames;
            }
            prev=pos; capBytes+=available;
        }
        if (captureState==2) break;
        if (frames < 48000 || (!sums[0] && !sums[1])) { capFail("insufficient PCM signal", (uint32_t)frames); break; }
        for(uint32_t c=0;c<2;++c) chMeanAbs[c]=(uint32_t)(sums[c]/frames);
        ok=true;
    } while(false);
    if (!memoryDecoded() || !inD0()) {
        captureQuarantined=true; capFail("power lost; DMA retained", idx); return false;
    }
    if (started) replay(AcerDmic::stop, 1, "acer-stop");
    if (!streamStopReset(sd)) {
        captureQuarantined=true; capFail("DMA stop/reset failed; buffers retained", idx); return false;
    }
    if (complete) {
        replay(AcerDmic::stop+1, 1, "acer-free");
        replay(AcerDmic::teardown, COUNT(AcerDmic::teardown), "acer-teardown");
    }
    w32(sd+HDA::SD_BDPL,0); w32(sd+HDA::SD_BDPU,0);
    w32(sd,r32(sd)&~SD_TAG_MASK);
    w32(ppOffset+HDA::PP_PPCTL,r32(ppOffset+HDA::PP_PPCTL)&~(1u<<idx));
    if (spbOffset) {
        uint32_t v=r32(spbOffset+SPB_SPBFCCTL);
        w32(spbOffset+SPB_SPBFCCTL,(v&~(1u<<idx))|(savedSpb&(1u<<idx)));
    }
    captureOwned=false;
    releaseCaptureBuffers();
    if (ok && captureState!=2) {
        captureState=1;
        snprintf(captureResult,sizeof(captureResult),"OK %llu stereo frames",(unsigned long long)frames);
        LOG("acer: %s, peak %u/%u, mean abs %u/%u",captureResult,chPeak[0],chPeak[1],chMeanAbs[0],chMeanAbs[1]);
        return true;
    }
    return false;
}

 
// RC2: reuse the hardware-proven RC1 IPC sequence, retain the mapped ring across sessions.
bool TGLDmic::startAcerService() {
    if (streaming) return true;
    if (!adlService || !adlDspOwned || !dspAlive() || !memoryDecoded() || !inD0() ||
        !hda || !bar0 || !ppOffset || captureQuarantined || loaderQuarantined) return false;
    uint32_t idx = UINT32_MAX;
    for (uint32_t n=numIn; n>0; --n) {
        uint32_t candidate=n-1;
        if (VS_DPIB_BASE+VS_DPIB_STRIDE*candidate+4>bar0->getLength()) continue;
        if (!Enhanced::idleStream(r32(sdOffset(candidate)),r32(ppOffset+HDA::PP_PPCTL),everRunning,candidate)) continue;
        bool tagUsed=false;
        for (uint32_t j=0;j<numIn;++j)
            if (j!=candidate && ((r32(sdOffset(j))>>HDA::SD_CTL_TAG_SHIFT)&15u)==n) tagUsed=true;
        if (!tagUsed) { idx=candidate; capStreamTag=n; break; }
    }
    if (idx==UINT32_MAX) { capFail("no idle capture descriptor",0); return false; }
    if (!ensureCaptureBuffers()) { capFail("capture DMA alloc",0); return false; }
    const uint32_t sd=sdOffset(idx);
    if (!memoryDecoded() || !inD0() || !Enhanced::idleStream(r32(sd),r32(ppOffset+HDA::PP_PPCTL),everRunning,idx)) {
        capFail("capture descriptor changed",idx); return false;
    }
    capInIndex=idx; captureState=0;
    adlSavedSpb=spbOffset?r32(spbOffset+SPB_SPBFCCTL):0;
    bzero(ringBuf.virt,ringBuf.size); ringBuf.sync(); bzero(ptBuf.virt,ptBuf.size);
    captureOwned=true;
    if (!prepareCaptureStream(idx,capStreamTag)) return false;
    if (!replay(AcerDmic::setup,COUNT(AcerDmic::setup),"acer-service-setup")) return false;
    setupDone=true;
    w32(sd,r32(sd)|HDA::SD_CTL_RUN);
    if (!pollHda(sd,HDA::SD_CTL_RUN,HDA::SD_CTL_RUN,5000)) { capFail("capture RUN",idx); return false; }
    if (!replay(AcerDmic::start,COUNT(AcerDmic::start),"acer-service-start")) return false;
    triggered=true;
    // Require actual DMA progress before publishing streaming.
    uint32_t dpib=VS_DPIB_BASE+VS_DPIB_STRIDE*idx, initial=r32(dpib);
    bool moved=false;
    for (uint32_t i=0;i<100 && initial!=UINT32_MAX;++i) {
        IOSleep(2);
        if (!memoryDecoded() || !inD0()) break;
        uint32_t now=r32(dpib);
        if (now==UINT32_MAX) break;
        if (now!=initial) { moved=true; break; }
    }
    if (!moved) { capFail("DMA did not start",idx); return false; }
    generation++; streaming=true; captureState=1;
    snprintf(captureResult,sizeof(captureResult),"OK continuous stereo DMA");
    LOG("acer: continuous capture started, stream %u tag %u",idx,capStreamTag);
    return true;
}

bool TGLDmic::stopAcerService() {
    streaming=false;
    if (!captureOwned) return !captureQuarantined;
    const uint32_t idx=capInIndex, sd=sdOffset(idx);
    // If HDA controller already powered down / entered CRST=0 (e.g. S0ix/sleep), hardware reset
    // halted DMA. Retain buffers in RAM and reset state cleanly so wake recovers without reboot.
    if (!memoryDecoded() || !inD0() || !(r32(HDA::GCTL)&1) || r32(sd)==UINT32_MAX) {
        LOG("acer: HDA already down during stop (D0=%d mem=%d); retaining buffers for wake recovery",
            inD0(), memoryDecoded());
        captureOwned=setupDone=triggered=false;
        return true;
    }
    if (triggered && dspAlive()) replay(AcerDmic::stop,1,"acer-service-stop");
    if (!streamStopReset(sd)) {
        captureQuarantined=true; capFail("DMA stop failed; reboot required",idx); return false;
    }
    if (setupDone && dspAlive()) {
        replay(AcerDmic::stop+1,1,"acer-service-free");
        replay(AcerDmic::teardown,COUNT(AcerDmic::teardown),"acer-service-teardown");
    }
    w32(sd+HDA::SD_BDPL,0); w32(sd+HDA::SD_BDPU,0);
    w32(sd,r32(sd)&~SD_TAG_MASK);
    w32(ppOffset+HDA::PP_PPCTL,r32(ppOffset+HDA::PP_PPCTL)&~(1u<<idx));
    if (spbOffset) {
        uint32_t v=r32(spbOffset+SPB_SPBFCCTL);
        w32(spbOffset+SPB_SPBFCCTL,(v&~(1u<<idx))|(adlSavedSpb&(1u<<idx)));
    }
    captureOwned=setupDone=triggered=false;
    return true;
}

void TGLDmic::finishAcerService() {
    if (captureQuarantined || loaderQuarantined) {
        releasePower();
        return;
    }
    if (!stopAcerService()) {
        if (captureQuarantined) releasePower();
        return;
    }
    if (adlDspOwned) {
        if (!memoryDecoded() || !inD0() || !(r32(HDA::GCTL)&1)) {
            LOG("acer: DSP already down on power loss; restoring PCI config for clean wake");
            restorePciAfterPowerOff();
            adlDspOwned=false; keepRunning=false; bootState=0; gatingOff=false; releasePower();
            return;
        }
        if (dspAlive()) {
            corePowerDown();
            if (!pollDsp(DSP::ADSPCS,1u<<24,0,50000)) {
                captureQuarantined=true; capFail("DSP power down failed",0); releasePower(); return;
            }
        }
        setNoSnoop(false);
        gating(true);
        adlDspOwned=false;
    } else {
        restorePciAfterPowerOff();
    }
    if (ringBuf.virt && memoryDecoded() && inD0()) { bzero(ringBuf.virt,ringBuf.size); ringBuf.sync(); }
    keepRunning=false; bootState=0; releasePower();
}

IOReturn TGLDmic::gatedPosition(OSObject *o, void *p, void *h, void *g, void *) {
    auto self=OSDynamicCast(TGLDmic,o);
    if (!self || !p || !h || !g || !self->streaming || !self->dspAlive() ||
        !self->captureOwned || self->captureQuarantined) return kIOReturnNotReady;
    uint32_t sd=self->sdOffset(self->capInIndex);
    uint32_t ctl=self->r32(sd);
    if (ctl==UINT32_MAX || !(ctl&HDA::SD_CTL_RUN) ||
        ((ctl>>HDA::SD_CTL_TAG_SHIFT)&15u)!=self->capStreamTag ||
        !(self->r32(self->ppOffset+HDA::PP_PPCTL)&(1u<<self->capInIndex))) return kIOReturnNotReady;
    uint32_t d=self->r32(VS_DPIB_BASE+VS_DPIB_STRIDE*self->capInIndex);
    if(d==UINT32_MAX) return kIOReturnNoDevice;
    self->ringBuf.invalidate();
    *static_cast<uint64_t*>(p)=(d%RING_BYTES)&~7u;
    *static_cast<uint64_t*>(h)=mach_absolute_time();
    *static_cast<uint64_t*>(g)=self->generation;
    return kIOReturnSuccess;
}
