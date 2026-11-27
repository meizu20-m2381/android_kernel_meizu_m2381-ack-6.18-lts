// SPDX-License-Identifier: GPL-2.0-only
/*
 * zstd4k_stub —— 裁掉 zstd_opt.c 后的链接补丁
 *
 * zstd_compress.c:ZSTD_loadDictionaryContent() 在 bt 策略分支里会调 ZSTD_updateTree()。
 * 我们（a）不用 preset dictionary、每页独立压缩；（b）策略表里已把 bt* 全部指向 dfast。
 * 所以这个函数永远不会执行，只需要一个符号让链接通过。
 */
#include "zstd_compress_internal.h"

void ZSTD_updateTree(ZSTD_MatchState_t *ms, const BYTE *ip, const BYTE *iend)
{
	(void)ms;
	(void)ip;
	(void)iend;
}

/* 同理：字典加载路径才会调，我们没有字典 */
void ZSTD_row_update(ZSTD_MatchState_t *ms, const BYTE *ip)
{
	(void)ms;
	(void)ip;
}

/* 再一个字典路径函数（dedicated dict search），同样永不执行 */
void ZSTD_dedicatedDictSearch_lazy_loadDictionary(ZSTD_MatchState_t *ms,
						   const BYTE *const ip)
{
	(void)ms;
	(void)ip;
}

/* 字典加载路径同上（返回值永不使用） */
U32 ZSTD_insertAndFindFirstIndex(ZSTD_MatchState_t *ms, const BYTE *ip)
{
	(void)ms;
	(void)ip;
	return 0;
}
