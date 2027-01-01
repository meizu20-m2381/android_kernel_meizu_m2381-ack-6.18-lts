# Android Common Kernel 6.18-lts for Meizu 20 (M2381 / SM8550)

Self-built Android Common Kernel tracking upstream AOSP `android17-6.18-lts` for Meizu 20 (`M2381`, Qualcomm Snapdragon 8 Gen 2 / `kalama`).

## Branch Policy

- Default branch: `m2381/ack-6.18-lts`
- Upstream remote: `https://android.googlesource.com/kernel/common` (`android17-6.18-lts`)
- Keeping a dedicated kernel repository allows clean three-way merges with upstream LTS releases while maintaining custom compiler flags, defconfig fragments, and in-tree patches.

## Key Changes Over Upstream `android17-6.18-lts`

- **Root (`BakaSU`)**: Built-in ReSukiSU fork (`v1.0.0`, UAPI 7) with lower package-scan overhead.
- **Scheduler, Power & Thermal (`WALT`, `cpufreq`, `cpuidle`, `thermal`)**: Built-in WALT and SoC power/frequency drivers with SM8550-AB energy-model calibration, coupled-rail awareness, and thermal burst capping for lower scheduling latency and better sustained efficiency.
- **Memory & Storage (`mm`, `zram`, `zsmalloc`, `f2fs`)**: Built-in zram/zsmalloc with `lz4kd` and 4 KiB `zstd4k` codecs, 64 KiB packed writeback with short-term read cache and F2FS file writeback, plus MGLRU/compaction improvements for lower swap I/O and allocation stalls.
- **Bus & Memory Scaling (`dcvs`, `bwmon`, `memlat`)**: Built-in bus DCVS/BWMON/Memlat stack with runtime-tunable frequency maps and optional adaptive DDR scaling.
- **Core SoC & Connectivity (`qcom_scm`, `arm_smmu`, `geni`, `pci`)**: Built-in core SoC drivers (`qcom_scm`, `arm_smmu`, `sync_fence`, `qcom_ice`, `tmecom`, GENI I2C/SPI) and WCN7850 PCIe ASPM L0s quirk for higher Wi-Fi 7 TX throughput while keeping L1 power savings.
- **Toolchain & Codegen (`Clang/Rust ThinLTO`, `AutoFDO`, `MLGO`)**: Built with Android Clang/LLD r639965, Rust 1.100.0, ARM64 MLGO, and a device-recorded multi-scenario ETE AutoFDO profile (`gki/aarch64/afdo/m2381-kernel.afdo`) for smaller `.text` and fewer instruction-cache misses.
- **Module Compatibility**: Full symbol export (`CONFIG_TRIM_UNUSED_KSYMS=n`, `CONFIG_MODVERSIONS=n`) and relaxed cross-`6.18.*` vermagic matching for out-of-tree vendor modules.

## Companion Repositories

- Out-of-tree driver modules: https://github.com/meizu20-m2381/android_kernel_meizu_m2381-modules
- Module build & runtime loader: https://github.com/meizu20-m2381/android_kernel_meizu_m2381-gki-build

## Building

Use Android Clang/LLD r639965 and Rust 1.100.0. The device build uses ThinLTO, the embedded ARM64 MLGO model, and the bundled M2381 ETE AutoFDO profile (`gki/aarch64/afdo/m2381-kernel.afdo`).

```bash
export ARCH=arm64 LLVM=1 LLVM_IAS=1 CROSS_COMPILE=aarch64-linux-gnu-
export KCFLAGS="-mtune=cortex-a715 -mllvm -ml-inliner-skip-policy=if-caller-not-cold"
export KRUSTFLAGS="-Ztune-cpu=cortex-a715 -Cdebuginfo=1"
export THINLTO_IMPORT_LIMIT=40
make O=out gki_defconfig m2381_lts.config
scripts/config --file out/.config -m CFG80211
make O=out olddefconfig
make O=out -j$(nproc) Image \
  CLANG_MLGO_INLINER_MODEL=arm64-mixed \
  'RUSTFLAGS_ashmem.o=-A unreachable_code'
```

Use the same build options when requesting module targets.

All vendor ramdisk and runtime `.ko` modules must be compiled against the generated `out/Module.symvers` from this kernel build.
