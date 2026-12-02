# SPDX-License-Identifier: GPL-2.0-only

zram-y	:=	zcomp.o zram_drv.o

zram-$(CONFIG_ZRAM_BACKEND_LZO)		+= backend_lzorle.o backend_lzo.o
zram-$(CONFIG_ZRAM_BACKEND_LZ4)		+= backend_lz4.o
zram-$(CONFIG_ZRAM_BACKEND_LZ4HC)	+= backend_lz4hc.o
zram-$(CONFIG_ZRAM_BACKEND_ZSTD)	+= backend_zstd.o
zram-$(CONFIG_ZRAM_BACKEND_DEFLATE)	+= backend_deflate.o
zram-$(CONFIG_ZRAM_BACKEND_842)		+= backend_842.o
zram-$(CONFIG_ZRAM_ANDROID_IOCTL)	+= zram_ioctl.o

LZ4KD_CFLAGS := -I$(src)/lz4kd -Wno-missing-prototypes
zram-$(CONFIG_ZRAM_BACKEND_LZ4KD)	+= backend_lz4kd.o lz4kd/lz4kd_encode.o lz4kd/lz4kd_decode.o
CFLAGS_backend_lz4kd.o		+= $(LZ4KD_CFLAGS)
CFLAGS_lz4kd/lz4kd_encode.o	+= $(LZ4KD_CFLAGS)
CFLAGS_lz4kd/lz4kd_decode.o	+= $(LZ4KD_CFLAGS)

ZSTD4K_CFLAGS := -O3 -std=gnu11 -I$(src)/zstd4k -include $(src)/zstd4k/zstd4k_port.h -DZSTD_TRACE=0 -DZSTD_DECODER_INTERNAL_BUFFER=4096 \
	-DZSTD_EXCLUDE_GREEDY_BLOCK_COMPRESSOR -DZSTD_EXCLUDE_LAZY_BLOCK_COMPRESSOR \
	-DZSTD_EXCLUDE_LAZY2_BLOCK_COMPRESSOR -DZSTD_EXCLUDE_BTLAZY2_BLOCK_COMPRESSOR \
	-DZSTD_EXCLUDE_BTOPT_BLOCK_COMPRESSOR -DZSTD_EXCLUDE_BTULTRA_BLOCK_COMPRESSOR -Wno-macro-redefined -Wno-undef -Wno-missing-prototypes -Wno-unused-function -Wno-error=array-bounds -Wframe-larger-than=8192
zram-$(CONFIG_ZRAM_BACKEND_ZSTD4K)	+= backend_zstd4k.o \
	zstd4k/debug.o zstd4k/entropy_common.o zstd4k/error_private.o \
	zstd4k/xxhash.o zstd4k/zstd_common.o zstd4k/fse_compress.o \
	zstd4k/fse_decompress.o zstd4k/hist.o zstd4k/huf_compress.o \
	zstd4k/huf_decompress.o zstd4k/zstd_compress.o \
	zstd4k/zstd_compress_literals.o zstd4k/zstd_compress_sequences.o \
	zstd4k/zstd_compress_superblock.o zstd4k/zstd_double_fast.o \
	zstd4k/zstd_fast.o zstd4k/zstd_ldm.o zstd4k/zstd_preSplit.o \
	zstd4k/zstd_ddict.o zstd4k/zstd_decompress.o zstd4k/zstd_decompress_block.o
CFLAGS_backend_zstd4k.o				+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/debug.o				+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/entropy_common.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/error_private.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/xxhash.o				+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_common.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/fse_compress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/fse_decompress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/hist.o				+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/huf_compress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/huf_decompress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_compress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_compress_literals.o		+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_compress_sequences.o		+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_compress_superblock.o	+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_double_fast.o		+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_fast.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_ldm.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_preSplit.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_ddict.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_decompress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_decompress_block.o		+= $(ZSTD4K_CFLAGS)

obj-$(CONFIG_ZRAM)	+=	zram.o
