# Adreno 750v2 Hardware & NativeMetal Reference (SM8650 / TB710FU)

Verified hardware parameters for the TB710FU Adreno 750v2 (`Gen7.9.1`, `chipid = 0x43051401`) GPU stack.

## Hardware MMIO & Firmware

| Block | Base / Size | Notes |
| --- | --- | --- |
| `kgsl-3d0` (GPU) | `0x03d00000 / 0x40000` | `qcom,adreno-gpu-gen7-9-1`, 3 MiB GMEM (`0x2AC000` usable after VPC attr + CCU carveouts) |
| `cx_dbgc` / `rscc` / `cx_misc` | `0x03d61000 / 0x3000`, `0x03d50000 / 0x10000`, `0x03d9e000 / 0x2000` | Clock/reset & CX debug |
| `GMU` / `gmu_pdc` / `gmu_ao` | `0x03d68000 / 0x37000`, `0x0b280000 / 0x10000`, `0x03d40000 / 0x10000` | `qcom,gen7-gmu`, HFI DCVS up to 903 MHz |
| `kgsl-smmu` / `tcu` | `0x03da0000 / 0x40000`, `0x03de6000 / 0x40` | GPU Stage-1 SMMU |
| Firmware (`gen70900`) | `gmu_gen70900.bin` (78,588 B), `gen70900_sqe.fw` (85,364 B), `gen70900_zap.mbn` (12,088 B) | Loaded by `package/Tb710fuA750/` |

## Driver Stack Architecture

- **Kernel (`package/Tb710fuA750/`)**: Direct-ring GMU/HFI/SMMU bring-up, single-ring fence/submission tunnel, coordinated thermal DCVS (`84–91°C` soft taper, 578 MHz floor), and `IOGLBundleName=AppleMetalOpenGLRenderer`.
- **Userland (`scripts/build-tb710fu-native-metal-v2.py`)**: Zero-Vulkan, zero-Turnip `UniXNU/NativeMetal` (`24d15979cf470f90b312c2c5db42f41a80638e0b`) + compiler-only Mesa NIR/IR3 (`85fda3b36405`) + TB710FU patches `patches/native-metal/0001..0053`, packaged as `NGPUADD2` (`NativeAdrenoMetal.bundle`) with matching TrustCache.
- **Key Guardrails**: Never copy SM8550 `ShengGmu` sequences or K80/iOS26 panel constants; keep userland Metal strictly free of Vulkan/Turnip/m2v runtime dependencies.
