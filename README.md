# Android Common Kernel 6.18-lts for Meizu 20 (M2381 / SM8550)

Self-built Android Common Kernel tracking upstream AOSP `android17-6.18-lts` for Meizu 20 (`M2381`, Qualcomm Snapdragon 8 Gen 2 / `kalama`).

## Branch Policy

- Default branch: `m2381/ack-6.18-lts`
- Upstream remote: `https://android.googlesource.com/kernel/common` (`android17-6.18-lts`)
- Keeping a dedicated kernel repository allows clean three-way merges with upstream LTS releases while maintaining custom compiler flags, defconfig fragments, and in-tree patches.

## Key Changes Over Upstream `android17-6.18-lts`

- **Built-in BakaSU**: ReSukiSU fork integrated in-tree (`CONFIG_KSU=y`, tracking BakaSU `main` at `44011d7b`).
- **Built-in SoC & Scheduler Hot-Path Drivers**: `sched-walt` (`CONFIG_SCHED_WALT=y`), `qcom-lpm`, `qcom-cpufreq-hw`, `msm_performance`, `qcom_llcc_pmu` / `qcom_pmu_lib`, `qti_thermal_limits_dcvs`, `qcom_rpmh`, `qcom_dcvs`, `qcom_memlat`, and `qcom_bwmon` built in-tree; `kernel/module/main.c` silently skips userspace loads for already built-in modules.
- **Built-in Zram & Compression Stack**:
  - `CONFIG_ZRAM=y` and `CONFIG_ZSMALLOC=y` built in-tree (default `lz4`, redirected to `lz4kd`).
  - Kernel `lib/lz4` updated to **1.11.1** (with `LZ4_WILDCOPY64` disabled for EROFS in-place decompression safety) and `lib/zstd` updated to **1.6.0**.
  - Added `lz4kd` (`CONFIG_ZRAM_BACKEND_LZ4KD=y`) and a dedicated 4 KiB-only `zstd4k` page engine (`CONFIG_ZRAM_BACKEND_ZSTD4K=y`), with `lz4` -> `lz4kd` and `zstd` -> `zstd4k` algorithm redirection (`lz4-force` / `zstd-force` escape hatches).
- **Compiler, AutoFDO & Performance Tuning (`arch/arm64/configs/m2381_lts.config`)**:
  - Clang ThinLTO (`CONFIG_LTO_CLANG_THIN=y`), Rust `ashmem` via linker-plugin ThinLTO (`CONFIG_RUST_LTO_CLANG_THIN=y`), full eBPF/BTF (`CONFIG_DEBUG_INFO_BTF=y`), MLGO (`arm64-mixed`), and AutoFDO (`CONFIG_AUTOFDO_CLANG=y`) using the device-recorded ETE profile `gki/aarch64/afdo/m2381-kernel.afdo`. (`CONFIG_GENDWARFKSYMS` is dropped as incompatible with LTO.)
  - Verified Tier-1 tuning defaults (`INIT_ON_ALLOC_DEFAULT_ON`, `SHUFFLE_PAGE_ALLOCATOR`, and `MITIGATE_SPECTRE_BRANCH_HISTORY` off; `HARDENED_USERCOPY_DEFAULT_ON`, `RANDOMIZE_KSTACK_OFFSET_DEFAULT`, and `KFENCE_SAMPLE_INTERVAL=0` disabled by default while preserving ABI).
- **Module Compatibility & Platform Fixes**:
  - Full symbol export (`CONFIG_TRIM_UNUSED_KSYMS=n`, `CONFIG_MODVERSIONS=n`), relaxed `same_magic()` in `kernel/module/internal.h` for cross-`6.18.*` module loading, and module signature enforcement disabled (`MODULE_SIG_ALL` / `MODULE_SIG_PROTECT` off).
  - `ASoC: soc-utils`: fix `dummy_dma_open()` component driver check for speaker playback.
  - `block`: order plug timestamp invalidation before detaching plug.

## Companion Repositories

- Out-of-tree driver modules: https://github.com/meizu20-m2381/android_kernel_meizu_m2381-modules
- Module build & runtime loader: https://github.com/meizu20-m2381/android_kernel_meizu_m2381-gki-build

## Building

Use Android Clang/LLD r639965 and Rust 1.100.0. The device build uses ThinLTO, the embedded
ARM64 MLGO model, and the bundled M2381 ETE AutoFDO profile (`gki/aarch64/afdo/m2381-kernel.afdo`).

```bash
export ARCH=arm64 LLVM=1 LLVM_IAS=1 CROSS_COMPILE=aarch64-linux-gnu-
export KCFLAGS=-mtune=cortex-a715 KRUSTFLAGS=-Ztune-cpu=cortex-a715
export THINLTO_IMPORT_LIMIT=20
make O=out gki_defconfig m2381_lts.config
scripts/config --file out/.config -m CFG80211 -d ANDROID_BINDER_IPC_RUST
make O=out olddefconfig
make O=out -j$(nproc) Image \
  CLANG_MLGO_INLINER_MODEL=arm64-mixed \
  'RUSTFLAGS_ashmem.o=-A unreachable_code'
```

Use the same build options when requesting module targets.

All vendor ramdisk and runtime `.ko` modules must be compiled against the generated `out/Module.symvers` from this kernel build.
