# TB710FU Clean-Room Status

> Authoritative compact status (hard limit: <= 80 lines; enforced by `.githooks/pre-commit`).
> `main` and `dev` are currently synced; active hardware bring-up targets `dev`.

## Hardware-Verified Subsystems (Updated 2026-12-22)

- **Adreno 750 NativeMetal & 60/120/144 Hz Display (`pl298`, PR #26 + #32 + `0044` lock-free)**:
  - Zero-copy 4-pipe DPU direct scanout (`VIG0..3`, `copy=0`) with flash-free 60/120/144 Hz HFP-DFPS, early pre-vblank fence recheck (`fwait`), and HS DCS switching.
  - NativeMetal V2 (`UniXNU/NativeMetal@24d1597`, patches `0001`–`0053`): A750 GMEM DS-clear fusion, flat TLS per-draw SDS dedup, incremental GMEM fusion budget, small-buffer view pool, IOSurface prefault, restored lock-free non-purgeable `contents`, `BlitCopyBuffer` byte-range hazard tracking, 32 B+ `CP_MEMCPY` coalescing, bounded FC LRU (`0049`), UBO specialization clone (`0050`), RO/host-mapped blits (`0051`–`0052`), and BC7 per-mip/slice copy bounds (`0053`, 7/7 hardware verified).
  - PlayCover MCPE 16-chunk (`3200×2000`): static **72 → 114.3 FPS**, active 15s movement **80.1 FPS**, 0 GPU faults; Java 26.4.1 (`3200×2000`) **56.9 FPS**.
- **Power Modes, Dynamic MPIDR CPUFreq & Boot Reliability (PR #20 + #22 + #24 + #30 + #34)**:
  - Dynamic `/cpus/*/reg` MPIDR-to-EPSS domain mapping (`dom=0,3,3,1,1,2` on 8 GB, `0,3,3,3,1,2` on 12 GB) + power-mode-aware CPU/GPU thermal envelopes (`Saver` 78/86°C, `Balanced` 84/91°C, `Performance` 85/92.5°C, invariant 93.5°C emergency floor) synced with `pmset powermode` (`tb710fu-power-mode`).
  - Independent USB input & signed battery net power reporting, optional `--ram-gib 12` UEFI profile (`check-board.py`), empty SCfg v2 ADT header, parked extra VM idle compressor (`vm.tb710fu_idle_compress=0`), and LUN4 `boot_b` `0x7F` boot-retry preservation.
- **Lenovo 3-Pin Pogo Keyboard & Touchpad (PR #12, `8e94964`)**: PM8550B `ldob1`/`ldob8` RPMh TCS 2 rails, QUP1_SE7 921600 8N1 half-duplex GENI UART, 3-state `owb_ppp` parser, `IOLock`-serialized HID keyboard (`0x11`/`0x12` Fn/media keys) and multi-finger touchpad (`0x13` tap/scroll/right-click).
- **USB 3.0 5 Gbps OTG Host (`Tb710fuOtg`)**: SM8650 QMP USB3 PHY + DWC3 + `AppleUSBXHCI` bridge (`kern.tb710fu_otg_usb3=8`, `tb710fu-otg-usb3=0` USB2 fallback); 5 Gbps in 254 ms, 89–90 MB/s auto-mount, clean return to `COM5` CDC.
- **Iris33 HW Video Decode/Encode (`Tb710fuIris`)**: SM8650 Iris33 (`vpu33_4v.mbn`) + native `AppleAVD` clear H.264/HEVC/HEIC decode & `VtParavirt` `VTDecompressionSession` / `VTCompressionSession` (`phase=2 stage=6 err=0 fault=0`).
- **Sensors, Auto-Brightness, Camera & Controls**: `Tb710fuSensors` (`tb710fu-als=1`, `sensors.pack` in boot addon) drives STK6B9X CoreBrightness auto-brightness + gravity/accel; `OPDTouchControl` owns menu bar, widgets & auto-rotate; `Tb710fuCamera` (GC13A2/OV13B10 + Virtual UVC 1.1) auto-enables at `+18s` after Iris33 (`tb710fu-cam=0` to disable).
- **Audio (`Tb710fuAudio`)**: Four AW88461 speakers (`0x34`–`0x37`) with reboot-persistent volume/mute + WCD9395 dual analog mics over ADSP AudioReach 48 kHz stereo DMA + CoreAudio HAL.
- **Wi-Fi 7 & Bluetooth (WCN7850, PR #14 + #16 + #38)**: `wifi=5` native `IO80211Controller` + paired `unixnu-wpa_supplicant` (CN 5 GHz band + ch157, SAE/OWE/802.11r, UTF-8/special passphrase bytes, 5 GHz TX menu-scan deferral, cold-boot `airportd` auto-join `sta=6 @ 5240 MHz`, 0% loss); `bt=4` 3 Mbaud UART + QCA IBS + VSC shim + native `bluetoothd`/`BlueTool`.
- **Platform Standby & Core Platform**: Internal UFS APFS root + persistent Data + `/` capacity forwarding (`0024`), NT36532 SPI touch, dual SY7758 backlight, ADSP GLINK battery/`AppleSMC`, `platform-sleep=1` single-press Power/Hall wake, Mac App Store/FairPlay (`acm_fastsim=1`, `vmm-hide`), and PlayCover (`no-lc=1`).

## Open Items

- **Kernel DPU UBWC 4.0 Direct Scanout**: `GopDisplay` currently scans out LINEAR `CAMetalDrawable` (`c0=f80/LINS`); adding SM8650 DPU UBWC4 scanout can save an additional `~0.53 ms` GPU per 3200×2000 frame.
- **Minor Polish**: cold-login dynamic wallpaper delay; BlueTool ~5 s vendor query on BT power toggle.

## Branch Baseline

- **`main` & `dev`**: Synced with all hardware-verified `pl298` changes (PRs #12, #14, #16, #18, #20, #22, #24, #26 + restored `0044`, #28, #30, #32, #34 dynamic MPIDR/mode thermals, #36, #38).
