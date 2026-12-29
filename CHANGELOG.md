# Changelog

## v0.5.6-hp14s (2026-12-28, pushed 2026-12-29)

HP 14s-dq5xxx (103c:8a1f) release (kext 0.5.6, HAL 0.5.6):
- Check PCI 00:16.0 (HECI 8086:51e0) in tryInit() and before DSP power-up in bootDsp(); decode ROM_STATUS / ROM_ERROR (0x06000021 CSE_IPC_RESET_PHASE_1 / CSE_CSR).
- Export HECIPresent, HECIVendorDeviceId, CSMEState, LastRomStatus, LastRomError, CsmeFailCount, and CsmeBackoffActive in IORegistry.
- Add 10s -> 30s -> 60s CSME retry backoff in gatedStart() before holdPower().
- Override IOService::systemWillShutdown() for S5/restart DSP power-down and DEVC/PGCTL/CGCTL (+ EM2) restore; fix missing releasePower() on quarantine paths.
- Cross-check AcerDmicProfile.hpp against HP 14s Linux sof-ipc3-trace.txt (31/31 opcodes, ABI 3:22:1, bufsize 0x10000, period 0x4000, periods 4).
- HAL 0.5.6: reflect backend state in device name, rate-limit error logs to 15s, log %{public}s, and label 0xe00002c5 as exclusive access.
- tgldmic-probe: decode csme-missing, quarantined, and backoff state bits.
- Tested on internal EFI (disk0s1) across 3 start/stop cycles (15.30 ms, 14.18 ms, 11.24 ms) and USB sleep/wake (PC10=99%, 14.22 ms re-boot, drops=0).

## v0.5.5-hp14s (2026-12-24)

HP 14s-dq5xxx release (kext 0.5.5, HAL 0.5.5):
- S0ix / CRST=0 recovery without DMA quarantine and pre-allocated <4 GB DMA buffers.
- HAL VoiceProcessor DSP: Butterworth high-pass (85 Hz default / 110 Hz with NR), +1.8 dB @ 2.8 kHz presence shelf, soft-knee limiter (-0.35 dBFS ceiling), and opt-in 256-pt STFT FanNoiseSuppressor (NoiseReductionEnabled / nzca).
- Default gain set to +12 dB (range -12 to +18 dB).

## v1.0.0-hp14s (2026-12-14)

- Add HP 14s-dq5xxx subsystem ID 0x8a1f103cu (103c:8a1f) to Enhanced::adlBootCandidate().
- Raise HAL kSafetyOffset from 256 to 512 frames and set gain range to -12..+18 dB (default +10 dB).

## v1.0.0 - Acer Aspire 5 A515-57 upstream release (2026-11-29)

Final upstream distribution of hardware-validated RC2 kernel 0.5.2 + RC3 HAL 0.5.3. Exact Acer PCI/subsystem profile, pinned Intel SOF 2.2 firmware, stereo IPC3 DMA, on-demand DSP, CoreAudio input, gain/mute, native imic source, manual Siri and Dictation. Bilingual documentation, ZIP, checksums, installer and removal/rollback.

### RC3
Native input-source selector, model name, CoreAudio property inspection.

### RC2
Continuous on-demand stereo PCM capture and HAL integration.

### RC1
Physical PCI profile, pinned SOF 2.2, ABI gate, Linux-derived IPC3 setup, two-channel DMA.

Earlier history is retained in Git.
