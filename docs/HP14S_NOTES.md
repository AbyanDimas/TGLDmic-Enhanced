# HP 14s-dq5xxx Patch Notes (v0.5.5-hp14s)

Branch: main (fork of rodrigosalesf/TGLDmic-Enhanced).
Target: HP Laptop 14s-dq5xxx (Intel Alder Lake PCH-P 8086:51c8, subsys 103c:8a1f, 2ch NHLT DMIC), macOS Sonoma 14.8.9 (23J631).

## Changes over upstream v1.0.0

- Added HP subsystem ID 0x8a1f103cu in Enhanced::adlBootCandidate().
- Increased HAL kSafetyOffset 256 -> 512 frames and tuned gain range (-12 to +18 dB, default +10 dB).
- 0.5.5: clean S0ix / CRST=0 recovery without DMA quarantine and pre-allocated <4GB DMA buffers.
- Live boot-arg required: -tgldmicadlsvc.

## Live verification notes

- Requires working AppleALC / AppleHDA power state (GCTL=0x00000101, CRST=1). On earlier boots when Lilu 1.7.2 overflowed its 4096 B trampoline and blocked AppleALC, HDEF stayed in reset (GCTL=0x00000000) and TGLDmic refused start. Fixed by Lilu 1.7.3 (16384 B) + UEFI.Audio.DisconnectHda = True.
- SOF 2.2 firmware (sof-adl.ri) reaches FW_READY in 13.7 ms, 20/20 IPC OK, clean capture and teardown both before and after S0ix sleep/wake.
- Sandbox denials from avconferenced on /Library/Audio/Plug-Ins/HAL/TGLDmic.driver are normal macOS HAL sandbox noise and do not break capture.

TGLDmic.kext binary SHA-256: ee6043c43ce4061df0c0ef9a819b0a27f13537a7ed99f45ba89ac1927e54d5d9
TGLDmic.kext Info.plist SHA-256: 126416c40ce955c5de99f9dae7267574ee58601d6528dbed19ce304a3365d8e2
