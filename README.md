# Android Common Kernel 6.18-lts for Meizu 20 (M2381 / SM8550)

Self-built Android Common Kernel tracking upstream AOSP `android17-6.18-lts` for Meizu 20 (`M2381`, Qualcomm Snapdragon 8 Gen 2 / `kalama`).

## Branch Policy

- Default branch: `m2381/ack-6.18-lts`
- Upstream remote: `https://android.googlesource.com/kernel/common` (`android17-6.18-lts`)
- Keeping a dedicated kernel repository allows clean three-way merges with upstream LTS releases while maintaining custom compiler flags, defconfig fragments, and in-tree patches.

## Key Changes Over Upstream `android17-6.18-lts`

- `ASoC: soc-utils`: fix `dummy_dma_open()` component driver check for speaker playback
- Built-in KernelSU (`drivers/kernelsu`, `CONFIG_KSU=y`)
- `arch/arm64/configs/m2381_lts.config`: GKI-aligned config fragment with `CONFIG_RUST=y`, `CONFIG_ASHMEM=y`, `CONFIG_GENDWARFKSYMS=y`, and `CONFIG_MODULE_SIG_PROTECT=n`

## Companion Repositories

- Out-of-tree driver modules: https://github.com/meizu20-m2381/android_kernel_meizu_m2381-modules
- Module build & runtime loader: https://github.com/meizu20-m2381/android_kernel_meizu_m2381-gki-build

## Building

```bash
export ARCH=arm64 LLVM=1 LLVM_IAS=1 CROSS_COMPILE=aarch64-linux-gnu-
make O=out gki_defconfig m2381_lts.config
make O=out KRUSTFLAGS="-A warnings" -j$(nproc) Image modules
```

All vendor ramdisk and runtime `.ko` modules must be compiled against the generated `out/Module.symvers` from this kernel build.
