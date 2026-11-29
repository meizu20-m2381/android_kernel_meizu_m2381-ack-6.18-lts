# Android Common Kernel 6.18-lts for Meizu 20 (M2381 / SM8550)

Self-built Android Common Kernel tracking upstream AOSP `android17-6.18-lts` for Meizu 20 (`M2381`, Qualcomm Snapdragon 8 Gen 2 / `kalama`).

## Branch Policy

- Default branch: `m2381/ack-6.18-lts`
- Upstream remote: `https://android.googlesource.com/kernel/common` (`android17-6.18-lts`)
- Keeping a dedicated kernel repository allows clean three-way merges with upstream LTS releases while maintaining custom compiler flags, defconfig fragments, and in-tree patches.

## Key Changes Over Upstream `android17-6.18-lts`

- `ASoC: soc-utils`: fix `dummy_dma_open()` component driver check for speaker playback
- Built-in BakaSU (ReSukiSU fork) (`drivers/kernelsu`, `CONFIG_KSU=y`)
- `arch/arm64/configs/m2381_lts.config`: Clang ThinLTO, Rust ashmem, BTF/eBPF and
  AutoFDO. `CONFIG_GENDWARFKSYMS` is intentionally dropped because it is incompatible
  with LTO. Full symbol export (`CONFIG_TRIM_UNUSED_KSYMS=n`) with
  `CONFIG_MODVERSIONS=n`; `kernel/module/internal.h` relaxes vermagic so any 6.18.x
  module with matching SMP/preempt/unload/arch flags can be tried. Module signatures
  are not enforced (`MODULE_SIG_FORCE` / `MODULE_SIG_ALL` / `MODULE_SIG_PROTECT` off).
- Additional zram compression backends (`CONFIG_ZRAM_BACKEND_LZ4KD=y`,
  `CONFIG_ZRAM_BACKEND_ZSTD4K=y`).

## Companion Repositories

- Out-of-tree driver modules: https://github.com/meizu20-m2381/android_kernel_meizu_m2381-modules
- Module build & runtime loader: https://github.com/meizu20-m2381/android_kernel_meizu_m2381-gki-build

## Building

Use Android Clang/LLD r614150. The device build uses ThinLTO, the embedded
ARM64 MLGO model, and the bundled Google AArch64 AutoFDO profile.

```bash
export ARCH=arm64 LLVM=1 LLVM_IAS=1 CROSS_COMPILE=aarch64-linux-gnu-
make O=out gki_defconfig m2381_lts.config
make O=out -j$(nproc) Image \
  CLANG_MLGO_INLINER_MODEL=arm64-mixed \
  CLANG_AUTOFDO_PROFILE="$PWD/gki/aarch64/afdo/kernel.afdo" \
  'RUSTFLAGS_ashmem.o=-A unreachable_code'
```

Use the same build options when requesting module targets.

All vendor ramdisk and runtime `.ko` modules must be compiled against the generated `out/Module.symvers` from this kernel build.
