#include "EnhancedChecks.hpp"
#include "IpcReplay.hpp"
#include "AcerDmicProfile.hpp"
#include <cassert>
using namespace Enhanced;
int main() {
    assert(adlBootCandidate(0x51c88086, 0x16161025, 525056, true));
    assert(!adlBootCandidate(0x51c88086, 0x16161025, 525056, false));
    assert(!adlBootCandidate(0x51c88086, 0x16271025, 525056, true));
    assert(!adlBootCandidate(0x51c88086, 0x16161025, 0, true));
    assert(!adlBootCandidate(0x43c88086, 0x16161025, 525056, true));
    assert(idleStream(0, 0, 0, 7));
    assert(!idleStream(2, 0, 0, 7));
    assert(!idleStream(1u << 20, 0, 0, 7));
    assert(!idleStream(0, 1u << 7, 0, 7));
    assert(!idleStream(0, 0, 1u << 7, 7));
    assert(!idleStream(UINT32_MAX, 0, 0, 7));
    assert(range32(0x1000, 4096));
    assert(!range32(0, 4096));
    assert(!range32(0xfffff000ULL, 8192));
    assert(!range32(0x1000, UINT64_MAX));
    assert(validPageRange(0xfffff000ULL, 4096));
    assert(!validPageRange(0x1001, 4096));
    assert(!validPageRange(0x1000, 1));
    assert(ipcRequest(2, 8));
    assert(ipcRequest(64, 256));
    assert(!ipcRequest(65, 260));
    assert(!ipcRequest(2, 12));
    assert(!ipcReply(8, 256));
    assert(!ipcReply(13, 256));
    assert(!ipcReply(260, 256));
    assert(ipcReply(12, 256));
    assert(validStream(8, 9, 9));
    assert(!validStream(9, 9, 10));
    assert(!validStream(0, 1, 0));
    assert(!validStream(30, 31, 1));
    const auto check = [](const IpcMsg &msg) {
        assert(ipcRequest(msg.words, msg.data[0]));
        assert(msg.cmd == msg.data[1]);
    };
    for (auto &m : AcerDmic::setup) check(m);
    for (auto &m : AcerDmic::start) check(m);
    for (auto &m : AcerDmic::stop) check(m);
    for (auto &m : AcerDmic::teardown) check(m);
    assert(AcerDmic::msg19[kPcmParamPhy] == 0);
    assert(AcerDmic::msg19[kPcmParamTagCh] == 0x00020001);
    assert(AcerDmic::msg19[kPcmParamPeriod] == 16384);
    assert(AcerDmic::msg19[17] == 48000);
    assert(AcerDmic::hdaFormat == 0x41);
    for (auto &m : kIpc_setup) check(m);
    for (auto &m : kIpc_start) check(m);
    for (auto &m : kIpc_stop) check(m);
    for (auto &m : kIpc_teardown) check(m);
    assert(adlBootCandidate(0x51c88086, 0x8a1f103c, 525056, true));
    assert(isCsmeRomWait(kCseIpcResetPhase1));
    assert(isCsmeRomWait(0x00000021u));
    assert(!isCsmeRomWait(0x05000001u));
    assert(!isCsmeRomWait(0x10000021u));
    assert(csmeBackoffMs(1) == 10000u);
    assert(csmeBackoffMs(2) == 30000u);
    assert(csmeBackoffMs(3) == 60000u);
    assert(csmeBackoffMs(9) == 60000u);
    assert(!shouldBackoffCsme(100, 0));
    assert(shouldBackoffCsme(100, 101));
    assert(!shouldBackoffCsme(101, 101));
}
