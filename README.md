# TGLDmic-Enhanced (HP 14s-dq5xxx & Acer Aspire 5 A515-57)

Kernel extension and CoreAudio HAL plug-in for Intel Smart Sound Technology (SST) internal digital microphones (DMIC) on Alder Lake Hackintosh laptops. This fork extends [rodrigosalesf/TGLDmic-Enhanced](https://github.com/rodrigosalesf/TGLDmic-Enhanced) (originally based on [labrouss/TGLDmic](https://github.com/labrouss/TGLDmic)) with HP 14s-dq5xxx support, S0ix recovery, HAL voice DSP, CSME/HECI checks, retry backoff, and clean S5 shutdown handling.

Latest fork release: [v0.5.6-hp14s](https://github.com/AbyanDimas/TGLDmic-Enhanced/releases/tag/v0.5.6-hp14s) (kext 0.5.6, HAL 0.5.6) | [HP 14s Notes](docs/HP14S_NOTES.md) | [Changelog](CHANGELOG.md) | [Architecture](docs/ARCHITECTURE.md) | [Upstream Acer Install Guide](docs/INSTALL-ACER.md) | [Português (Brasil)](README.pt-BR.md)

The DMIC array is wired to the Intel SST DSP rather than directly to the Realtek HDA codec, so AppleALC enables speakers and jack audio while the built-in mic stays missing. TGLDmic boots Intel-signed Sound Open Firmware (SOF 2.2), sets up an IPC3 capture ring over HDA DMA, and exposes it to CoreAudio as Internal Microphone (imic).

## Supported hardware

| Item | HP 14s-dq5xxx (this fork) | Acer Aspire 5 A515-57 (upstream v1.0.0) |
|---|---|---|
| CPU | Intel Core i3-1215U (Alder Lake-U) | Intel Core i5-12450H (Alder Lake-H) |
| Intel SST PCI | 8086:51C8 | 8086:51C8 |
| PCI subsystem | 103C:8A1F (HP) | 1025:1616 (Acer) |
| HDA codec | Realtek ALC236 (10EC:0236), AppleALC 1.9.9 layout-id 98 | Realtek ALC256 (10EC:0256), AppleALC 1.9.9 layout-id 56, SimpleHDA 1.0.2 |
| macOS tested | Sonoma 14.8.9 (23J631), x86_64 | Tahoe 26.7.3 (25G342), x86_64 |
| DSP / firmware | Intel cAVS 2.5, sof-adl.ri (525,056 bytes), IPC3 ABI 3.22.1 | Intel cAVS 2.5, sof-adl.ri (525,056 bytes), IPC3 ABI 3.22.1 |
| Capture format | 2ch, 48 kHz, S32_LE DMA (8 B/frame); Float32 stereo CoreAudio | 2ch, 48 kHz, S32_LE DMA (8 B/frame); Float32 stereo CoreAudio |
| Release | v0.5.6-hp14s (kext 0.5.6, HAL 0.5.6) | v1.0.0 (kext 0.5.2, HAL 0.5.3) |

Alder Lake attach is restricted by PCI ID (8086:51C8), subsystem ID (1025:1616 or 103C:8A1F), and exact sof-adl.ri size (525,056 bytes) in Enhanced::adlBootCandidate(). Other laptops, Raptor Lake, and Alder Lake-N are not covered by this match. Legacy Comet Lake and Tiger Lake code stays in tree.

## What changed in this fork

### v1.0.0-hp14s
- Added HP subsystem ID 0x8a1f103cu (103c:8a1f) in kext/TGLDmic/EnhancedChecks.hpp.
- Increased HAL kSafetyOffset from 256 to 512 frames and adjusted gain range from 0..36 dB to -12..+18 dB (default +10 dB in this tag).

### v0.5.5-hp14s
- Clean S0ix / CRST=0 recovery without DMA quarantine and pre-allocated <4 GB DMA buffers.
- Added user-space DSP in hal/EnhancedAudio.hpp (VoiceProcessor): 2nd-order Butterworth high-pass filter (85 Hz default, 110 Hz with noise reduction), +1.8 dB presence shelf at 2.8 kHz, C1 soft-knee limiter (linear below -2.5 dBFS, ceiling -0.35 dBFS), and opt-in 256-point STFT FanNoiseSuppressor (128-sample hop, off by default).
- Added CoreAudio NoiseReductionEnabled (nzca) property support alongside RawMode and ChannelMode prefs; bumped default gain to +12 dB.

### v0.5.6-hp14s
- Explicit PCI 00:16.0 (HECI 8086:51e0) check in tryInit() and before DSP power-up in bootDsp(). Aborts early if CSME is missing instead of powering core0 or spinning.
- Reads ROM_STATUS + 4 (ROM_ERROR) on timeout and decodes 0x06000021 (CSE_IPC_RESET_PHASE_1 / wait CSE_CSR).
- Retry backoff in gatedStart() before holdPower() (10 s -> 30 s -> 60 s) so coreaudiod does not repeatedly wake the DSP when CSME is unavailable. Clears automatically on OK FW_READY.
- Overrides IOService::systemWillShutdown() for S5/restart cleanup: stops capture, powers down core0, and restores DEVC, PGCTL, CGCTL (plus EM2 when HDA is in D0 and GCTL=1) via restorePciAfterPowerOff(). Fixes missing releasePower() on quarantine paths.
- Cross-checked AcerDmicProfile.hpp against HP 14s Linux sof-ipc3-trace.txt (31/31 PCM opcodes, widget IDs, routes, ABI 3:22:1, bufsize 0x10000, period 0x4000, periods 4). Linux dmesg does not print raw payload words, so Acer payloads are retained.
- HAL 0.5.6 updates the device name based on backend state (Unavailable - Shut Down, Reboot Required, Retrying), throttles error logs to 15 s, logs %{public}s, and reports 0xe00002c5 as exclusive access.
- tgldmic-probe decodes all state bits (dsp, stream, svc, csme-missing, quarantined, backoff).

## Install (HP 14s / v0.5.6-hp14s)

1. Download TGLDmic-Enhanced-v0.5.6-hp14s.zip and SHA256SUMS from [Releases](https://github.com/AbyanDimas/TGLDmic-Enhanced/releases/tag/v0.5.6-hp14s) and verify checksums.
2. Back up your working EFI and test on a USB EFI first.
3. Copy TGLDmic.kext to EFI/OC/Kexts/ and add it in Kernel -> Add after AppleALC.kext.
4. Add -tgldmicadlsvc to boot-args and remove older diagnostic flags (-tgldmicadlcap, -tgldmicadlboot, -tgldmicoff).
5. Install TGLDmic.driver to /Library/Audio/Plug-Ins/HAL/ (root:wheel, restart coreaudiod).
6. In System Settings -> Sound -> Input, select Internal Microphone.

To disable temporarily, boot with -tgldmicoff. Do not unload the kext live.

## Data path and UserClient interface

PDM mic array -> Intel SST DSP (SOF IPC3) -> HDA DMA ring (64 KB, S32_LE, 48 kHz, 2ch on Acer/HP or 4ch legacy) -> TGLDmic.kext -> read-only IOUserClient -> TGLDmic.driver -> CoreAudio apps.

Shared definitions live in kext/TGLDmic/TGLDmicShared.h (interface version 1):
- Methods: 0 GetInfo (version, state, rate, ch, ring bytes, frame bytes), 1 Start, 2 Stop, 3 GetPosition (write offset, mach_absolute_time, generation).
- State bits: bit 0 dsp up, bit 1 streaming, bit 2 service mode, bit 3 csme missing, bit 4 quarantined, bit 5 csme backoff.

## Boot-args

| Flag | Effect |
|---|---|
| -tgldmicadlsvc | Enable Alder Lake service mode (required for HAL capture on HP 14s / Acer A515-57) |
| -tgldmicadlcap | Alder Lake one-shot capture test (overrides -tgldmicadlsvc if both are set) |
| -tgldmicadlboot | Alder Lake DSP boot-only diagnostic |
| -tgldmicoff | Disable attach completely |
| -tgldmic | Legacy TGL/CML service mode |
| -tgldmicboot / -tgldmiccap / -tgldmicdsp / -tgldmickeep | Legacy TGL/CML boot/capture/DSP flags |
| -tgldmiccml / -tgldmictgl / -tgldmicforce | Force platform family or attach on unlisted PCI ID |
| tgldmicin=N | Select input stream index |
| tgldmicdelay=10..170 | Delay initial boot attempt (seconds) |
| tgldmicpm=N | Power-management arg |
| tgldmicdma=N | DMA allocation mode (DmaBuffer.hpp) |
| tgldmicsnoop=N | No-snoop mode override |
| tgldmiccoremask=N | DSP core mask override (>= 1) |
| tgldmicfw=cml\|cnl\|tgl | Firmware override for non-ADL platforms |

## HAL preferences (com.labrouss.TGLDmic)

Read when IO starts (or written by macOS for NoiseReductionEnabled):
- ChannelMode (int): 0 = ch0/1, 1 = ch2/3, 2 = 4ch blend
- RawMode (bool): true bypasses VoiceProcessor DSP (HPF, shelf, limiter)
- NoiseReductionEnabled (bool/int): false by default; enables 110 Hz HPF + 256-pt STFT FanNoiseSuppressor (also exposed via CoreAudio selector nzca)

## IORegistry keys (TGLDmic)

Key properties published under TGLDmic:
- Version/mode: TGLDmicVersion, TGLDmicInterface, TGLDmicPhase, PlatformFamily, PciVendorDeviceId, ADLProfile, ADLServiceAllowed, FirmwareCandidate, FirmwareCandidateBytes, FirmwareABI
- Boot/CSME: BootState, BootResult, HECIPresent, HECIVendorDeviceId, CSMEState, LastRomStatus, LastRomError, CsmeFailCount, CsmeBackoffActive
- Capture/runtime: Ready, Streaming, ServiceClients, StreamGeneration, PowerHold, CaptureQuarantined, CaptureResult, BadReads, Samples, PPCTL, ADSPCS, StreamsIn, StreamsOut, SpareInputStream, SpareOutputStream, Log

## Build and tests

On Intel macOS with Xcode CLI tools and MacKernelSDK:
```sh
python3 tools/verify-adl-firmware.py /tmp/sof-adl.ri --fetch
make -C kext SDK=/path/to/MacKernelSDK FW_ADL=/tmp/sof-adl.ri
make -C hal
```

Host unit tests:
```sh
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -Ikext/TGLDmic tests/host_checks.cpp -o /tmp/tgldmic_host_checks && /tmp/tgldmic_host_checks
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -Ihal tests/host_audio.cpp -o /tmp/tgldmic_host_audio && /tmp/tgldmic_host_audio
clang++ -std=c++17 -O2 -Wall -Wextra -Werror -Ikext/TGLDmic -Ihal -framework CoreFoundation -framework AudioToolbox -framework IOKit tests/hal_source_contract.cpp -o /tmp/tgldmic_hal_contract && /tmp/tgldmic_hal_contract
python3 -m unittest tests/test_acer_profile.py tests/test_observer_contract.py
```

Probe tool (seconds and optional wav output):
```sh
./hal/build/tgldmic-probe 3 /tmp/out.wav
```

## Troubleshooting

- Internal Microphone (Unavailable - Shut Down) or HECIPresent = No: PCI 00:16.0 (CSME/HECI 8086:51e0) is missing from the bus (on HP 14s, Intel PTT/TPM CRB also disappears at the same time). A reboot alone does not fix this; do a full S5 shutdown and power back on.
- GCTL = 0x00000000 / HDEF stuck in reset: make sure AppleALC and AppleHDA initialize properly. When Lilu 1.7.2 hit its 4096 B tempExecutableMemory limit with multiple Lilu plugins, AppleALC failed to attach and HDEF stayed in reset. Fixed by Lilu 1.7.3 (16384 B trampoline) and UEFI -> Audio -> DisconnectHda = True.
- kernel start failed 0xe00002c5 (exclusive access): another client already holds the Alder Lake service stream.
- avconferenced sandbox denials on /Library/Audio/Plug-Ins/HAL/TGLDmic.driver: normal macOS HAL sandbox log noise; does not stop capture.
- Silent recording from a CLI script run over SSH: macOS TCC blocks Microphone access for sshd-keygen-wrapper; test using System Settings -> Sound -> Input, Voice Memos, or QuickTime.
- Somber / overloaded call audio on HP 14s: AppleHDA virtual tap stream (IOAudioStreamTap = 1) offers 44.1 kHz before 48 kHz; the companion Lilu plugin HP14SAudioTapFix keeps it aligned to 48 kHz.

## Checksums (v0.5.6-hp14s)

- TGLDmic.kext binary: 51b630756080e01bac0764eeedd54235ff5ad832fc2504f5d97933bcac4294fb
- TGLDmic.kext Info.plist: ab6855afa1051c918d5cee6b2db7cd6dee8d0eaf850c931dfd64ad5a0231222a
- TGLDmic.driver binary: b294c6dcff931a82dbdf139519e4b190af721e2fdf0f1e2b0548facb93787025

## Limitations

- HAL plug-in is ad-hoc signed, not notarized.
- Hands-free "Hey Siri" setting is absent on Hackintosh; manual Siri and Dictation work.
- 3.5 mm headphone jack crackle reported on Acer RC2 was not investigated here (this driver only handles the DMIC).
- Physical CSME hang (00:16.0 missing) cannot be recovered in software; a full S5 shutdown is required.
- On HP 14s, one initial RTAID sample right after opening the mic read rms -0.96 / peak -0.28 dBFS before settling to -31.5 / -4.0 dBFS and -31.0 / -0.35 dBFS.
- Keep a backup bootable EFI; the kext shares the HDA controller with AppleHDA.

## Credits and licensing

Fork maintainer: [AbyanDimas](https://github.com/AbyanDimas). Upstream enhanced work: [rodrigosalesf](https://github.com/rodrigosalesf). Original [TGLDmic by labrouss](https://github.com/labrouss/TGLDmic) and contributors; [Sound Open Firmware](https://github.com/thesofproject), Intel, Linux SOF; [Acidanthera](https://github.com/acidanthera) (MacKernelSDK, OpenCore, AppleALC); [LatSOFAudio](https://github.com/shubhambanekar/LatSOFAudio) and acp6x-pdm-macos. BSD-3-Clause [LICENSE](LICENSE) retained. Intel SOF binaries remain under firmware/LICENCE.Intel. Unofficial project, not affiliated with Apple, Intel, HP, Acer, or Realtek.
