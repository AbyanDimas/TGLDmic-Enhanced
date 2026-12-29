# HP 14s-dq5xxx Patch Notes (v0.5.6-hp14s)

Branch: main (fork of rodrigosalesf/TGLDmic-Enhanced).
Target: HP Laptop 14s-dq5xxx (Intel Alder Lake PCH-P 8086:51c8, subsys 103c:8a1f, 2ch NHLT DMIC), macOS Sonoma 14.8.9 (23J631).

## Changes over upstream v1.0.0

- Added HP subsystem ID 0x8a1f103cu in Enhanced::adlBootCandidate() and cross-checked AcerDmicProfile.hpp against HP 14s Linux SOF trace (31/31 PCM opcodes, ABI 3:22:1, bufsize 0x10000, period 0x4000, periods 4). Raw payload words are not printed by Linux dmesg, so Acer payloads are retained.
- Increased HAL kSafetyOffset 256 -> 512 frames and set gain range to -12..+18 dB (default +10 dB in v1.0.0-hp14s, raised to +12 dB in v0.5.5-hp14s).
- 0.5.5: clean S0ix / CRST=0 recovery without DMA quarantine, pre-allocated <4 GB DMA buffers, and HAL VoiceProcessor DSP (HPF 85/110 Hz, +1.8 dB @ 2.8 kHz shelf, soft-knee limiter ceiling -0.35 dBFS, opt-in 256-pt STFT noise reduction via nzca / NoiseReductionEnabled).
- 0.5.6 (on internal EFI disk0s1 and /Library/Audio/Plug-Ins/HAL/TGLDmic.driver since 2026-12-28):
  - Checks PCI 00:16.0 (HECI 8086:51e0) in tryInit() and before DSP power-up in bootDsp(). Logs and decodes ROM_STATUS / ROM_ERROR (including 0x06000021 CSE_IPC_RESET_PHASE_1 / CSE_CSR).
  - Exports HECIPresent, HECIVendorDeviceId, CSMEState, LastRomStatus, LastRomError, CsmeFailCount, and CsmeBackoffActive in IORegistry.
  - Adds 10s -> 30s -> 60s retry backoff in gatedStart() before holdPower() when CSME is absent or hung; resets on OK FW_READY.
  - Overrides IOService::systemWillShutdown() for S5 teardown (corePowerDown + restorePciAfterPowerOff for DEVC/PGCTL/CGCTL and EM2 when HDA is D0 and GCTL=1) and fixes missing releasePower() on quarantine paths.
  - HAL 0.5.6 reflects backend state in the device name (Unavailable - Shut Down, Reboot Required, Retrying), throttles error logs to 15s, logs %{public}s, and reports 0xe00002c5 as exclusive access.
- Required boot-arg: -tgldmicadlsvc.

## Test notes (2026-12-28, internal EFI disk0s1)

- Requires working AppleALC / AppleHDA power state (GCTL=0x00000101, CRST=1). When Lilu 1.7.2 overflowed its 4096 B trampoline and blocked AppleALC, HDEF stayed in reset (GCTL=0x00000000) and TGLDmic refused start. Fixed by Lilu 1.7.3 (16384 B) + UEFI -> Audio -> DisconnectHda = True.
- Internal EFI boot (15:51): com.labrouss.TGLDmic (0.5.6) loaded, HECI 00:16.0 present (PCI 8086:51e0), AppleIntelMEIDriver active, CSMEState="ok", CsmeFailCount=0, CsmeBackoffActive=No, CaptureQuarantined=No, BadReads=0.
- Three consecutive start/stop cycles reached OK FW_READY in 15.30 ms, 14.18 ms, and 11.24 ms; idle teardown returned ADSPCS 0x00000f0f and GCTL 0x00000101.
- Sleep/wake check on USB before copy to disk0s1: PC10=99%, GPU retained, HDA entered D3 cleanly (drops=0), SOF rebooted in 14.22 ms after wake with 20/20 setup IPC OK.
- coreaudiod RTAID input level settled at rms -31.5 dBFS / peak -4.0 dBFS and rms -31.0 dBFS / peak -0.35 dBFS. One initial sample right after opening the mic at 15:54:15 read rms -0.96 / peak -0.28 dBFS.
- Earlier failure where the mic stopped working after reboot coincided with both 00:16.0 and Intel PTT/TPM CRB missing from PCI/ACPI; a full S5 shutdown restored both, pointing to a hardware/BIOS CSME hang rather than TGLDmic or S0ixStandby.
- Sandbox denials from avconferenced on /Library/Audio/Plug-Ins/HAL/TGLDmic.driver are normal macOS HAL sandbox logs and do not break capture.

## SHA-256 (v0.5.6-hp14s)

- TGLDmic.kext binary: 51b630756080e01bac0764eeedd54235ff5ad832fc2504f5d97933bcac4294fb
- TGLDmic.kext Info.plist: ab6855afa1051c918d5cee6b2db7cd6dee8d0eaf850c931dfd64ad5a0231222a
- TGLDmic.driver binary: b294c6dcff931a82dbdf139519e4b190af721e2fdf0f1e2b0548facb93787025
