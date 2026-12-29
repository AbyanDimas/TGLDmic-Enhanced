#pragma once
#include <stdint.h>

// Pure bounds checks, usable by the kext and host tests.
namespace Enhanced {
// OEM candidate, not a blanket allowlist for every Alder Lake notebook.
constexpr bool adlBootCandidate(uint32_t pci, uint32_t subsystem, uint32_t fwBytes, bool optedIn) {
    return optedIn && pci == 0x51c88086u && (subsystem == 0x16161025u || subsystem == 0x8a1f103cu) && fwBytes == 525056u;
}
constexpr bool idleStream(uint32_t ctl, uint32_t ppctl, uint32_t observed, uint32_t index) {
    return index < 30 && ctl != UINT32_MAX && ppctl != UINT32_MAX &&
           !(ctl & (0xFu << 20 | 3u)) && !(ppctl & (1u << index)) &&
           !(observed & (1u << index));
}
constexpr bool range32(uint64_t address, uint64_t bytes) {
    return address != 0 && address < 0x100000000ULL &&
           bytes != 0 && bytes <= 0x100000000ULL - address;
}
constexpr bool validPageRange(uint64_t address, uint64_t bytes) {
    return range32(address, bytes) && !(address & 4095u) && !(bytes & 4095u);
}
constexpr bool ipcRequest(uint32_t words, uint32_t declaredBytes) {
    return words >= 2 && words <= 64 && declaredBytes == words * 4;
}
constexpr bool ipcReply(uint32_t bytes, uint64_t capacity) {
    return bytes >= 12 && !(bytes & 3u) && bytes <= capacity;
}
constexpr bool validStream(uint32_t index, uint32_t count, uint32_t tag) {
    return index < count && index < 30 && tag >= 1 && tag <= 15;
}
constexpr uint32_t kCseIpcResetPhase1 = 0x06000021u;
constexpr uint32_t kHeciAdlPciId = 0x51e08086u;
constexpr bool isCsmeRomWait(uint32_t fsr) {
    return (((fsr >> 28) & 7u) == 0u) && ((fsr & 0x00FFFFFFu) == 0x21u);
}
constexpr const char *romStateName(uint32_t fsr) {
    if (((fsr >> 28) & 7u) != 0u) return "non-ROM";
    switch (fsr & 0x00FFFFFFu) {
        case 0x01u: return "INIT_DONE";
        case 0x05u: return "FW_ENTERED";
        case 0x21u: return "CSE_IPC_RESET_PHASE_1";
        default: return "unknown";
    }
}
constexpr const char *romWaitName(uint32_t fsr) {
    return (((fsr >> 24) & 0xFu) == 6u) ? "CSE_CSR" : "other";
}
constexpr uint32_t csmeBackoffMs(uint32_t failCount) {
    if (failCount <= 1u) return 10000u;
    if (failCount == 2u) return 30000u;
    return 60000u;
}
constexpr bool shouldBackoffCsme(uint64_t nowMs, uint64_t retryAfterMs) {
    return retryAfterMs != 0 && nowMs < retryAfterMs;
}
}
