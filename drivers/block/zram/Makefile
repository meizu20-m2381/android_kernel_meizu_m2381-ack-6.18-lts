# SPDX-License-Identifier: GPL-2.0-only

zram-y	:=	zcomp.o zram_drv.o

zram-$(CONFIG_ZRAM_BACKEND_LZO)		+= backend_lzorle.o backend_lzo.o
zram-$(CONFIG_ZRAM_BACKEND_LZ4)		+= backend_lz4.o
zram-$(CONFIG_ZRAM_BACKEND_LZ4HC)	+= backend_lz4hc.o
zram-$(CONFIG_ZRAM_BACKEND_ZSTD)	+= backend_zstd.o
zram-$(CONFIG_ZRAM_BACKEND_DEFLATE)	+= backend_deflate.o
zram-$(CONFIG_ZRAM_BACKEND_842)		+= backend_842.o
zram-$(CONFIG_ZRAM_ANDROID_IOCTL)	+= zram_ioctl.o

LZ4KD_CFLAGS := -O3 -I$(src)/lz4kd -Wno-missing-prototypes
zram-$(CONFIG_ZRAM_BACKEND_LZ4KD)	+= backend_lz4kd.o lz4kd/lz4kd_encode.o lz4kd/lz4kd_decode.o
CFLAGS_backend_lz4kd.o		+= $(LZ4KD_CFLAGS)
CFLAGS_lz4kd/lz4kd_encode.o	+= $(LZ4KD_CFLAGS)
CFLAGS_lz4kd/lz4kd_decode.o	+= $(LZ4KD_CFLAGS)

zram-$(CONFIG_ZRAM_BACKEND_MIXKD)	+= backend_mixkd.o mixkd_encode.o mixkd_decode.o
CFLAGS_mixkd_encode.o		+= -I$(src)/lz4kd

ZSTD4K_CFLAGS := -O3 -std=gnu11 -I$(src)/zstd4k -include $(src)/zstd4k/zstd4k_port.h \
	-DZSTD_TRACE=0 -DHUF_FORCE_DECOMPRESS_X1 -DZSTD4K_HUF_MAX_LOG=10 -DZSTD4K_STATIC_FSE=1 \
	-Wno-macro-redefined -Wno-undef -Wno-missing-prototypes -Wno-unused-function \
	-DZSTD_NO_UNUSED_FUNCTIONS -Wno-error=array-bounds -Wframe-larger-than=2048
zram-$(CONFIG_ZRAM_BACKEND_ZSTD4K)	+= backend_zstd4k.o \
	zstd4k/zstd4k_4k.o zstd4k/entropy_common.o zstd4k/error_private.o \
	zstd4k/zstd_common.o zstd4k/fse_compress.o zstd4k/fse_decompress.o \
	zstd4k/hist.o zstd4k/huf_compress.o zstd4k/huf_decompress.o
CFLAGS_backend_zstd4k.o				+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd4k_4k.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/entropy_common.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/error_private.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/zstd_common.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/fse_compress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/fse_decompress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/hist.o				+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/huf_compress.o			+= $(ZSTD4K_CFLAGS)
CFLAGS_zstd4k/huf_decompress.o			+= $(ZSTD4K_CFLAGS)

obj-$(CONFIG_ZRAM)	+=	zram.o
