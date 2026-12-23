# L3: External Submodules

Status: **ACTIVE** (`exp/pl001-native-metal-l2-l3`, unlocked after Gate 1 `dev-gate1-clean-boot`).

## Mounted Submodule

- **`external/NativeMetal`**: `https://github.com/UniXNU/NativeMetal.git` (branch `feat/a740-bringup`, pinned commit `7b8620cbd28a257d87d67d1ce3298dd4ad7f8911` — includes PR #95/#96; `0042` superseded upstream, `0029` and `0044` rebased cleanly).
  - Zero `metal2vulkan`, zero Vulkan/Turnip runtime, zero `libLLVM`.
  - Direct Apple AIR -> Mesa NIR -> Adreno 750 (`0x43051401`) IR3 compiler (`cpp/air-to-nir`), A740/A750 PM4 emitter (`cpp/pm4-a740`), checked C ABI bridge (`rust/native-metal-v2-ffi`, `rust/metal-plan`, `rust/backend-xnu-adreno`), and `arm64e` macOS 27.3 `IOGPUMetalDevice` plugin (`objc/NativeAdrenoMetalV2`).

Physical isolation rule: `external/NativeMetal` remains an independent upstream Git Submodule. Never copy legacy `metal2vulkan`, Turnip, or old `AdrenoMetal` files into this repository.
