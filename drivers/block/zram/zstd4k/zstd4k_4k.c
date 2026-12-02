/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * zstd4k_4k.c - Specialized 4 KiB-only page compressor/decompressor.
 *
 * Abandoning general-purpose Zstd framing, streaming, dictionaries, multi-block
 * state, and arbitrary window sizes. Only handles independent 4096-byte pages.
 */

#define ZSTD_STATIC_LINKING_ONLY
#include "zstd4k_page.h"
#include "zstd_internal.h"
#include "zstd_compress_internal.h"
#include "zstd_decompress_internal.h"
#include "bitstream.h"
#include "fse.h"
#include "huf.h"
#include "hist.h"

#ifndef ZSTD4K_HUF_MAX_LOG
#define ZSTD4K_HUF_MAX_LOG 10
#endif

#ifndef ZSTD4K_STATIC_FSE
#define ZSTD4K_STATIC_FSE 1
#endif

#define ZSTD4K_MAX_LL      31 /* ZSTD_LLcode(4096) == 31 */
#define ZSTD4K_MAX_OF      12 /* ZSTD_highbit32(4095 + 3) == 12 */
#define ZSTD4K_MAX_ML      47 /* ZSTD_MLcode(4096 - 3) == 47 */
#define ZSTD4K_DEF_LL_LOG  7
#define ZSTD4K_DEF_OF_LOG  6
#define ZSTD4K_DEF_ML_LOG  7

#ifndef ZSTD4K_LL_FSE_LOG
#define ZSTD4K_LL_FSE_LOG 8
#endif

#ifndef ZSTD4K_OF_FSE_LOG
#define ZSTD4K_OF_FSE_LOG 7
#endif

#ifndef ZSTD4K_ML_FSE_LOG
#define ZSTD4K_ML_FSE_LOG 8
#endif

/* 4 KiB-trained default FSE distributions (max freq <= tableSize/2 => nbBits >= 1 always!) */
static const S16 LL_defaultNorm4K[ZSTD4K_MAX_LL + 1] = {
    26, 27, 25, 9, 4, 5, 3, 2, 2, 2, 2, 1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1
};
static const S16 OF_defaultNorm4K[ZSTD4K_MAX_OF + 1] = {
    32, -1, 1, 2, 3, 3, 4, 4, 4, 4, 3, 2, -1
};
static const S16 ML_defaultNorm4K[ZSTD4K_MAX_ML + 1] = {
    -1, 5, 14, 18, 21, 13, 3, 3, 3, 3, 2, 3, 3, 2,
    -1, 1, 1, 1, -1, 1, 1, 1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1
};

#define ZSTD4K_MAX_NBSEQ   ((ZSTD4K_PAGE_SIZE / 3) + 2) /* 1367 */
#define ZSTD4K_MAX_OFF     12 /* highbit32(4095 + 3) == 12 */
#define ZSTD4K_HASH_MAXLOG 12
#define ZSTD4K_HASH_SIZE   (1U << ZSTD4K_HASH_MAXLOG)
#define ZSTD4K_GEN_STEP    0x1000U
#define ZSTD4K_GEN_MASK    0xF000U
#define ZSTD4K_POS_MASK    0x0FFFU

typedef struct {
    U16 offBase;
    U16 litLength;
    U16 mlBase;
} SeqDef4K;

struct ZSTD4K_CCtx_s {
    int strategy;
    unsigned hashLog;
    unsigned chainLog;
    U16 genTag;
    U16 hashLong[ZSTD4K_HASH_SIZE];
    U16 hashSmall[ZSTD4K_HASH_SIZE];
    SeqDef4K sequences[ZSTD4K_MAX_NBSEQ];
    BYTE litBuf[ZSTD4K_PAGE_SIZE + WILDCOPY_OVERLENGTH];
    BYTE llCode[ZSTD4K_MAX_NBSEQ];
    BYTE mlCode[ZSTD4K_MAX_NBSEQ];
    BYTE ofCode[ZSTD4K_MAX_NBSEQ];
    /* Prebuilt 4 KiB-trained default FSE CTables (built once at init) */
    FSE_CTable defLL[FSE_CTABLE_SIZE_U32(ZSTD4K_DEF_LL_LOG, ZSTD4K_MAX_LL)];
    FSE_CTable defOF[FSE_CTABLE_SIZE_U32(ZSTD4K_DEF_OF_LOG, ZSTD4K_MAX_OF)];
    FSE_CTable defML[FSE_CTABLE_SIZE_U32(ZSTD4K_DEF_ML_LOG, ZSTD4K_MAX_ML)];
    /* Scratch tables overlapped: literals first, then sequences */
    union {
        HUF_CElt hufCTable[HUF_CTABLE_SIZE_ST(HUF_SYMBOLVALUE_MAX)];
#if !ZSTD4K_STATIC_FSE
        struct {
            FSE_CTable fseLL[FSE_CTABLE_SIZE_U32(ZSTD4K_LL_FSE_LOG, ZSTD4K_MAX_LL)];
            FSE_CTable fseOF[FSE_CTABLE_SIZE_U32(ZSTD4K_OF_FSE_LOG, ZSTD4K_MAX_OF)];
            FSE_CTable fseML[FSE_CTABLE_SIZE_U32(ZSTD4K_ML_FSE_LOG, ZSTD4K_MAX_ML)];
        } fse;
#endif
    } scratch;
    U32 entropyWksp[HUF_WORKSPACE_SIZE / sizeof(U32)];
};

struct ZSTD4K_DCtx_s {
    BYTE litBuf[ZSTD4K_PAGE_SIZE + WILDCOPY_OVERLENGTH];
    HUF_DTable hufTable[HUF_DTABLE_SIZE(ZSTD4K_HUF_MAX_LOG)];
    ZSTD_seqSymbol defLLTable[1 + (1U << ZSTD4K_DEF_LL_LOG)];
    ZSTD_seqSymbol defOFTable[1 + (1U << ZSTD4K_DEF_OF_LOG)];
    ZSTD_seqSymbol defMLTable[1 + (1U << ZSTD4K_DEF_ML_LOG)];
#if !ZSTD4K_STATIC_FSE
    ZSTD_seqSymbol llTable[1 + (1U << ZSTD4K_LL_FSE_LOG)];
    ZSTD_seqSymbol ofTable[1 + (1U << ZSTD4K_OF_FSE_LOG)];
    ZSTD_seqSymbol mlTable[1 + (1U << ZSTD4K_ML_FSE_LOG)];
#endif
    U32 wksp[HUF_DECOMPRESS_WORKSPACE_SIZE_U32];
};

static void ZSTD4K_clearMatchTables(ZSTD4K_CCtx *cctx)
{
    ZSTD_memset(cctx->hashLong, 0, (1U << cctx->hashLog) * sizeof(U16));
    if (cctx->strategy == ZSTD_dfast)
        ZSTD_memset(cctx->hashSmall, 0, (1U << cctx->chainLog) * sizeof(U16));
}

size_t ZSTD4K_sizeof_CCtx(void) { return sizeof(ZSTD4K_CCtx); }
size_t ZSTD4K_sizeof_DCtx(void) { return sizeof(ZSTD4K_DCtx); }

ZSTD4K_CCtx *ZSTD4K_initStaticCCtx(void *workspace, size_t workspaceSize,
                                  int strategy, unsigned hashLog, unsigned chainLog)
{
    ZSTD4K_CCtx *cctx;
    if (!workspace || workspaceSize < sizeof(ZSTD4K_CCtx))
        return NULL;
    if (((size_t)workspace & 7) != 0)
        return NULL;
    cctx = (ZSTD4K_CCtx *)workspace;
    cctx->strategy = (strategy == ZSTD_fast) ? ZSTD_fast : ZSTD_dfast;
    if (hashLog < 6) hashLog = 6;
    if (hashLog > ZSTD4K_HASH_MAXLOG) hashLog = ZSTD4K_HASH_MAXLOG;
    if (chainLog < 6) chainLog = 6;
    if (chainLog > ZSTD4K_HASH_MAXLOG) chainLog = ZSTD4K_HASH_MAXLOG;
    cctx->hashLog = hashLog;
    cctx->chainLog = chainLog;
    /* Callers can supply an uninitialized workspace. */
    ZSTD4K_clearMatchTables(cctx);
    cctx->genTag = 0;

    /* Prebuild 4 KiB-trained default FSE CTables once */
    if (FSE_isError(FSE_buildCTable_wksp(cctx->defLL, LL_defaultNorm4K, ZSTD4K_MAX_LL,
                                         ZSTD4K_DEF_LL_LOG, cctx->entropyWksp,
                                         sizeof(cctx->entropyWksp))))
        return NULL;
    if (FSE_isError(FSE_buildCTable_wksp(cctx->defOF, OF_defaultNorm4K, ZSTD4K_MAX_OF,
                                         ZSTD4K_DEF_OF_LOG, cctx->entropyWksp,
                                         sizeof(cctx->entropyWksp))))
        return NULL;
    if (FSE_isError(FSE_buildCTable_wksp(cctx->defML, ML_defaultNorm4K, ZSTD4K_MAX_ML,
                                         ZSTD4K_DEF_ML_LOG, cctx->entropyWksp,
                                         sizeof(cctx->entropyWksp))))
        return NULL;
    return cctx;
}

static void buildSeqTable4K(ZSTD_seqSymbol *dt, const S16 *norm, unsigned maxSym,
                            const U32 *baseValue, const U8 *nbAddBits,
                            unsigned tableLog, void *wksp);

ZSTD4K_DCtx *ZSTD4K_initStaticDCtx(void *workspace, size_t workspaceSize)
{
    ZSTD4K_DCtx *dctx;
    if (!workspace || workspaceSize < sizeof(ZSTD4K_DCtx))
        return NULL;
    if (((size_t)workspace & 7) != 0)
        return NULL;
    dctx = (ZSTD4K_DCtx *)workspace;
    dctx->hufTable[0] = (HUF_DTable)((ZSTD4K_HUF_MAX_LOG) * 0x1000001U);
    buildSeqTable4K(dctx->defLLTable, LL_defaultNorm4K, ZSTD4K_MAX_LL,
                    LL_base, LL_bits, ZSTD4K_DEF_LL_LOG, dctx->wksp);
    buildSeqTable4K(dctx->defOFTable, OF_defaultNorm4K, ZSTD4K_MAX_OF,
                    OF_base, OF_bits, ZSTD4K_DEF_OF_LOG, dctx->wksp);
    buildSeqTable4K(dctx->defMLTable, ML_defaultNorm4K, ZSTD4K_MAX_ML,
                    ML_base, ML_bits, ZSTD4K_DEF_ML_LOG, dctx->wksp);
    return dctx;
}

/* ============================================================================
 * 4 KiB-only Matchfinders (doubleFast and fast)
 * ============================================================================ */

/* The XOR with the current tag leaves old entries >= PAGE_SIZE.
 * Since currPos is within the page, delta < currPos also excludes
 * same-position and forward matches. Select a readable backup otherwise.
 */
FORCE_INLINE_TEMPLATE const BYTE *
selectAddr4K(U32 delta, U32 currPos, const BYTE *candidate, const BYTE *backup)
{
#if defined(__GNUC__) && defined(__x86_64__)
    __asm__ (
        "cmp %2, %1\n"
        "cmovae %3, %0\n"
        : "+r"(candidate)
        : "r"(delta), "r"(currPos), "r"(backup)
        : "cc"
    );
    return candidate;
#elif defined(__GNUC__) && defined(__aarch64__)
    const BYTE *res;
    __asm__ (
        "cmp %w1, %w2\n"
        "csel %0, %3, %4, lo\n"
        : "=r"(res)
        : "r"(delta), "r"(currPos), "r"(candidate), "r"(backup)
        : "cc"
    );
    return res;
#else
    return delta < currPos ? candidate : backup;
#endif
}

FORCE_INLINE_TEMPLATE void
copy16_4k(BYTE *dst, const BYTE *src)
{
    ZSTD_memcpy(dst, src, 16);
}

FORCE_INLINE_TEMPLATE void
wildcopy16_4k(BYTE *dst, const BYTE *src, ptrdiff_t len)
{
    BYTE *const oend = dst + len;
    do {
        copy16_4k(dst, src);
        dst += 16;
        src += 16;
    } while (dst < oend);
}

FORCE_INLINE_TEMPLATE void
storeSeq4K_fast(ZSTD4K_CCtx *cctx, unsigned *nbSeqPtr, BYTE **litPtr,
                U32 litLength, const BYTE *literals, const BYTE *iend,
                U32 offBase, U32 matchLength)
{
    unsigned const idx = *nbSeqPtr;

    if (LIKELY(literals + 16 <= iend)) {
        copy16_4k(*litPtr, literals);
        if (UNLIKELY(litLength > 16)) {
            if (LIKELY(literals + litLength + 16 <= iend))
                wildcopy16_4k(*litPtr + 16, literals + 16, (ptrdiff_t)litLength - 16);
            else
                ZSTD_memcpy(*litPtr + 16, literals + 16, litLength - 16);
        }
    } else {
        ZSTD_memcpy(*litPtr, literals, litLength);
    }
    *litPtr += litLength;

    cctx->sequences[idx].offBase = (U16)offBase;
    cctx->sequences[idx].litLength = (U16)litLength;
    cctx->sequences[idx].mlBase = (U16)(matchLength - MINMATCH);
    *nbSeqPtr = idx + 1;
}

static void
seqToCodes4K(ZSTD4K_CCtx *cctx, unsigned nbSeq)
{
    const SeqDef4K *const seqs = cctx->sequences;
    BYTE *const ll = cctx->llCode;
    BYTE *const ml = cctx->mlCode;
    BYTE *const of = cctx->ofCode;
    unsigned i;
    for (i = 0; i < nbSeq; i++) {
        ll[i] = (BYTE)ZSTD_LLcode(seqs[i].litLength);
        ml[i] = (BYTE)ZSTD_MLcode(seqs[i].mlBase);
        of[i] = (BYTE)ZSTD_highbit32(seqs[i].offBase);
    }
}

FORCE_INLINE_TEMPLATE unsigned
compressBlock_doubleFast4K_generic(ZSTD4K_CCtx *cctx, const BYTE *const src,
                                   unsigned *litSizeOut, U32 const hBitsL, U32 const hBitsS)
{
    static const BYTE dummy[16] = {
        0x5a, 0xa5, 0x3c, 0xc3, 0x69, 0x96, 0x1e, 0xe1,
        0x2d, 0xd2, 0x4b, 0xb4, 0x78, 0x87, 0x0f, 0xf0
    };
    U16 *const hashLong = cctx->hashLong;
    U16 *const hashSmall = cctx->hashSmall;
    U32 const mls = 5;
    U16 const tag = cctx->genTag;

    const BYTE *const istart = src;
    const BYTE *const iend = istart + ZSTD4K_PAGE_SIZE;
    const BYTE *const ilimit = iend - HASH_READ_SIZE;
    const BYTE *ip = istart + 1;
    const BYTE *anchor = istart;
    BYTE *litP = cctx->litBuf;
    unsigned nbSeq = 0;

    U32 offset_1 = repStartValue[0]; /* 1 <= curr+1 always since ip starts at istart+1 */
    U32 offset_2 = 0;                /* 4 > initial maxRep=1, so 0 until first match */
    U32 const kStepIncr = 1U << 6; /* 64, matching Zstd doubleFast kSearchStrength=6 */

    while (1) {
        U32 step = 1;
        const BYTE *nextStep = ip + kStepIncr;
        const BYTE *ip1 = ip + 1;
        size_t hl0;
        U16 entryL0;
        size_t mLength;
        U32 offset;

        if (ip1 > ilimit)
            break;

        hl0 = ZSTD_hashPtr(ip, hBitsL, 8);
        entryL0 = hashLong[hl0];

        do {
            size_t const hs0 = ZSTD_hashPtr(ip, hBitsS, mls);
            U16 const entryS0 = hashSmall[hs0];
            U32 const curr = (U32)(ip - istart);
            U16 const taggedCurr = (U16)(tag | curr);
            size_t hl1;
            U16 entryL1;

            hashLong[hl0] = taggedCurr;
            hashSmall[hs0] = taggedCurr;

            if (offset_1 > 0 && offset_1 <= curr + 1 &&
                UNLIKELY(MEM_read32(ip + 1 - offset_1) == MEM_read32(ip + 1))) {
                mLength = ZSTD_count(ip + 5, ip + 1 - offset_1 + 4, iend) + 4;
                ip++;
                storeSeq4K_fast(cctx, &nbSeq, &litP, (U32)(ip - anchor), anchor, iend,
                                REPCODE1_TO_OFFBASE, (U32)mLength);
                goto _match_stored;
            }

            hl1 = ZSTD_hashPtr(ip1, hBitsL, 8);

            /* Branchless long match check: UNLIKELY forces MEM_read64 compare FIRST! */
            {
                U32 const deltaL = (U32)entryL0 ^ (U32)tag;
                const BYTE *const matchL = istart + (deltaL & (ZSTD4K_PAGE_SIZE - 1));
                const BYTE *const matchLSafe = selectAddr4K(deltaL, curr, matchL, dummy);
                if (UNLIKELY(MEM_read64(matchLSafe) == MEM_read64(ip)) && LIKELY(matchLSafe == matchL)) {
                    const BYTE *m = matchL;
                    mLength = ZSTD_count(ip + 8, m + 8, iend) + 8;
                    offset = (U32)(ip - m);
                    while ((ip > anchor) & (m > istart) && ip[-1] == m[-1]) {
                        ip--;
                        m--;
                        mLength++;
                    }
                    goto _match_found;
                }
            }

            entryL1 = hashLong[hl1];

            /* Branchless short match check: UNLIKELY forces MEM_read32 compare FIRST! */
            {
                U32 const deltaS = (U32)entryS0 ^ (U32)tag;
                const BYTE *const matchS = istart + (deltaS & (ZSTD4K_PAGE_SIZE - 1));
                const BYTE *const matchSSafe = selectAddr4K(deltaS, curr, matchS, dummy);
                if (UNLIKELY(MEM_read32(matchSSafe) == MEM_read32(ip)) && LIKELY(matchSSafe == matchS)) {
                    /* Look one byte ahead for a better long match */
                    U32 const deltaL3 = (U32)entryL1 ^ (U32)tag;
                    const BYTE *const matchL3 = istart + (deltaL3 & (ZSTD4K_PAGE_SIZE - 1));
                    const BYTE *const matchL3Safe = selectAddr4K(deltaL3, curr + 1, matchL3, dummy);
                    if (step == 1)
                        hashLong[hl1] = (U16)(tag | (curr + 1));
                    if (step == 1 && UNLIKELY(MEM_read64(matchL3Safe) == MEM_read64(ip + 1)) && LIKELY(matchL3Safe == matchL3)) {
                        const BYTE *m = matchL3;
                        mLength = ZSTD_count(ip + 9, m + 8, iend) + 8;
                        ip++;
                        offset = (U32)(ip - m);
                        while ((ip > anchor) & (m > istart) && ip[-1] == m[-1]) {
                            ip--;
                            m--;
                            mLength++;
                        }
                        goto _match_found;
                    }
                    {
                        const BYTE *m = matchS;
                        mLength = ZSTD_count(ip + 4, m + 4, iend) + 4;
                        offset = (U32)(ip - m);
                        while ((ip > anchor) & (m > istart) && ip[-1] == m[-1]) {
                            ip--;
                            m--;
                            mLength++;
                        }
                        goto _match_found;
                    }
                }
            }

            if (ip1 >= nextStep) {
                step++;
                nextStep += kStepIncr;
            }
            ip = ip1;
            ip1 += step;
            hl0 = hl1;
            entryL0 = entryL1;
        } while (ip1 <= ilimit);

        break;

_match_found:
        offset_2 = offset_1;
        offset_1 = offset;
        storeSeq4K_fast(cctx, &nbSeq, &litP, (U32)(ip - anchor), anchor, iend,
                        OFFSET_TO_OFFBASE(offset), (U32)mLength);

_match_stored:
        ip += mLength;
        anchor = ip;
        if (ip <= ilimit) {
            U32 const fillPos = (U32)(ip - 2 - istart);
            U16 const taggedFill = (U16)(tag | fillPos);
            hashLong[ZSTD_hashPtr(istart + fillPos, hBitsL, 8)] = taggedFill;
            hashSmall[ZSTD_hashPtr(istart + fillPos, hBitsS, mls)] = taggedFill;

            while (ip <= ilimit && offset_2 > 0 && (U32)(ip - istart) >= offset_2) {
                const BYTE *const repMatch2 = ip - offset_2;
                if (MEM_read32(repMatch2) == MEM_read32(ip)) {
                    size_t const rLength = ZSTD_count(ip + 4, repMatch2 + 4, iend) + 4;
                    U32 const tmpOff = offset_2;
                    offset_2 = offset_1;
                    offset_1 = tmpOff;
                    {
                        U16 const tCur = (U16)(tag | (U32)(ip - istart));
                        hashSmall[ZSTD_hashPtr(ip, hBitsS, mls)] = tCur;
                        hashLong[ZSTD_hashPtr(ip, hBitsL, 8)] = tCur;
                    }
                    storeSeq4K_fast(cctx, &nbSeq, &litP, 0, anchor, iend,
                                    REPCODE1_TO_OFFBASE, (U32)rLength);
                    ip += rLength;
                    anchor = ip;
                    continue;
                }
                break;
            }
        }
    }

    {
        U32 const lastLL = (U32)(iend - anchor);
        ZSTD_memcpy(litP, anchor, lastLL);
        litP += lastLL;
    }
    *litSizeOut = (unsigned)(litP - cctx->litBuf);
    return nbSeq;
}

static __attribute__((__noinline__)) unsigned
compressBlock_doubleFast4K_12_11(ZSTD4K_CCtx *cctx, const BYTE *const src,
                                 unsigned *litSizeOut)
{
    return compressBlock_doubleFast4K_generic(cctx, src, litSizeOut, 12, 11);
}

static unsigned
compressBlock_doubleFast4K(ZSTD4K_CCtx *cctx, const BYTE *const src,
                           unsigned *litSizeOut)
{
    if (LIKELY(cctx->hashLog == 12 && cctx->chainLog == 11))
        return compressBlock_doubleFast4K_12_11(cctx, src, litSizeOut);
    return compressBlock_doubleFast4K_generic(cctx, src, litSizeOut,
                                              cctx->hashLog, cctx->chainLog);
}

static __attribute__((__noinline__)) unsigned
compressBlock_fast4K(ZSTD4K_CCtx *cctx, const BYTE *const src,
                     unsigned *litSizeOut)
{
    static const BYTE dummy[16] = {
        0x5a, 0xa5, 0x3c, 0xc3, 0x69, 0x96, 0x1e, 0xe1,
        0x2d, 0xd2, 0x4b, 0xb4, 0x78, 0x87, 0x0f, 0xf0
    };
    U16 *const hashTable = cctx->hashLong;
    U32 const hlog = cctx->hashLog;
    U32 const mls = 5;
    U16 const tag = cctx->genTag;

    const BYTE *const istart = src;
    const BYTE *const iend = istart + ZSTD4K_PAGE_SIZE;
    const BYTE *const ilimit = iend - HASH_READ_SIZE;
    const BYTE *ip = istart + 1;
    const BYTE *anchor = istart;
    BYTE *litP = cctx->litBuf;
    unsigned nbSeq = 0;

    U32 offset_1 = repStartValue[0];
    U32 offset_2 = 0;

    while (ip < ilimit) {
        size_t mLength;
        U32 const curr = (U32)(ip - istart);
        size_t const h = ZSTD_hashPtr(ip, hlog, mls);
        U16 const entry = hashTable[h];
        hashTable[h] = (U16)(tag | curr);

        if (offset_1 > 0 && offset_1 <= curr + 1 &&
            UNLIKELY(MEM_read32(ip + 1 - offset_1) == MEM_read32(ip + 1))) {
            mLength = ZSTD_count(ip + 5, ip + 1 - offset_1 + 4, iend) + 4;
            ip++;
            storeSeq4K_fast(cctx, &nbSeq, &litP, (U32)(ip - anchor), anchor, iend,
                            REPCODE1_TO_OFFBASE, (U32)mLength);
            goto _fast_stored;
        }

        {
            U32 const delta = (U32)entry ^ (U32)tag;
            const BYTE *const match = istart + (delta & (ZSTD4K_PAGE_SIZE - 1));
            const BYTE *const matchSafe = selectAddr4K(delta, curr, match, dummy);
            if (UNLIKELY(MEM_read32(matchSafe) == MEM_read32(ip)) && LIKELY(matchSafe == match)) {
                const BYTE *m = match;
                U32 offset;
                mLength = ZSTD_count(ip + 4, m + 4, iend) + 4;
                offset = (U32)(ip - m);
                while ((ip > anchor) & (m > istart) && ip[-1] == m[-1]) {
                    ip--;
                    m--;
                    mLength++;
                }
                offset_2 = offset_1;
                offset_1 = offset;
                storeSeq4K_fast(cctx, &nbSeq, &litP, (U32)(ip - anchor), anchor, iend,
                                OFFSET_TO_OFFBASE(offset), (U32)mLength);
                goto _fast_stored;
            }
        }

        ip += ((ip - anchor) >> 6) + 1;
        continue;

_fast_stored:
        ip += mLength;
        anchor = ip;
        if (ip <= ilimit) {
            hashTable[ZSTD_hashPtr(ip - 2, hlog, mls)] = (U16)(tag | (U32)(ip - 2 - istart));
            while (ip <= ilimit && offset_2 > 0 && (U32)(ip - istart) >= offset_2) {
                const BYTE *const repMatch2 = ip - offset_2;
                if (MEM_read32(repMatch2) == MEM_read32(ip)) {
                    size_t const rLength = ZSTD_count(ip + 4, repMatch2 + 4, iend) + 4;
                    U32 const tmpOff = offset_2;
                    offset_2 = offset_1;
                    offset_1 = tmpOff;
                    hashTable[ZSTD_hashPtr(ip, hlog, mls)] = (U16)(tag | (U32)(ip - istart));
                    storeSeq4K_fast(cctx, &nbSeq, &litP, 0, anchor, iend,
                                    REPCODE1_TO_OFFBASE, (U32)rLength);
                    ip += rLength;
                    anchor = ip;
                    continue;
                }
                break;
            }
        }
    }

    {
        U32 const lastLL = (U32)(iend - anchor);
        ZSTD_memcpy(litP, anchor, lastLL);
        litP += lastLL;
    }
    *litSizeOut = (unsigned)(litP - cctx->litBuf);
    return nbSeq;
}

/* ============================================================================
 * 4 KiB-only Literal Compression (zero prevHuf memcpy, no repeatMode)
 * ============================================================================ */

static size_t
writeRawLiterals4K(BYTE *dst, size_t dstCapacity, const BYTE *src, size_t litSize)
{
    size_t const flSize = 1 + (litSize > 31) + (litSize > 4095);
    if (UNLIKELY(litSize + flSize > dstCapacity))
        return ERROR(dstSize_tooSmall);
    if (flSize == 1) {
        dst[0] = (BYTE)((U32)set_basic + (litSize << 3));
    } else if (flSize == 2) {
        MEM_writeLE16(dst, (U16)((U32)set_basic + (1U << 2) + (litSize << 4)));
    } else {
        MEM_writeLE24(dst, (U32)((U32)set_basic + (3U << 2) + (litSize << 4)));
    }
    ZSTD_memcpy(dst + flSize, src, litSize);
    return litSize + flSize;
}

static size_t
writeRleLiterals4K(BYTE *dst, size_t dstCapacity, BYTE val, size_t litSize)
{
    size_t const flSize = 1 + (litSize > 31) + (litSize > 4095);
    if (UNLIKELY(flSize + 1 > dstCapacity))
        return ERROR(dstSize_tooSmall);
    if (flSize == 1) {
        dst[0] = (BYTE)((U32)set_rle + (litSize << 3));
    } else if (flSize == 2) {
        MEM_writeLE16(dst, (U16)((U32)set_rle + (1U << 2) + (litSize << 4)));
    } else {
        MEM_writeLE24(dst, (U32)((U32)set_rle + (3U << 2) + (litSize << 4)));
    }
    dst[flSize] = val;
    return flSize + 1;
}

static size_t
compressLiterals4K(ZSTD4K_CCtx *cctx, BYTE *dst, size_t dstCapacity,
                   const BYTE *src, size_t litSize, unsigned nbSeq)
{
    if (UNLIKELY(nbSeq == 0 && litSize == ZSTD4K_PAGE_SIZE)) {
        BYTE const b = src[0];
        U64 const pat = (U64)b * 0x0101010101010101ULL;
        size_t i;
        int allSame = 1;
        for (i = 0; i < ZSTD4K_PAGE_SIZE; i += 8) {
            if (MEM_read64(src + i) != pat) { allSame = 0; break; }
        }
        if (allSame)
            return writeRleLiterals4K(dst, dstCapacity, b, litSize);
    }

    if (litSize < 64)
        return writeRawLiterals4K(dst, dstCapacity, src, litSize);

    {
        size_t const lhSize = 3 + (litSize >= 1024);
        U32 const singleStream = (litSize < 256);
        int const suspectUncompressible = (nbSeq == 0) || (litSize >= (size_t)nbSeq * 20);
        int const flags = suspectUncompressible ? HUF_flags_suspectUncompressible : 0;
        HUF_repeat repeat = HUF_repeat_none;
        size_t cLitSize;

        if (UNLIKELY(dstCapacity < lhSize + 1))
            return ERROR(dstSize_tooSmall);

        if (singleStream) {
            cLitSize = HUF_compress1X_repeat(
                dst + lhSize, dstCapacity - lhSize,
                src, litSize,
                HUF_SYMBOLVALUE_MAX, ZSTD4K_HUF_MAX_LOG,
                cctx->entropyWksp, sizeof(cctx->entropyWksp),
                cctx->scratch.hufCTable, &repeat, flags);
        } else {
            cLitSize = HUF_compress4X_repeat(
                dst + lhSize, dstCapacity - lhSize,
                src, litSize,
                HUF_SYMBOLVALUE_MAX, ZSTD4K_HUF_MAX_LOG,
                cctx->entropyWksp, sizeof(cctx->entropyWksp),
                cctx->scratch.hufCTable, &repeat, flags);
        }

        {
            size_t const minGain = (litSize >> 6) + 2;
            if (cLitSize == 0 || ERR_isError(cLitSize) || cLitSize >= litSize - minGain)
                return writeRawLiterals4K(dst, dstCapacity, src, litSize);
            if (cLitSize == 1)
                return writeRleLiterals4K(dst, dstCapacity, src[0], litSize);
        }

        if (lhSize == 3) {
            U32 const lhc = (U32)set_compressed + ((U32)(!singleStream) << 2)
                          + ((U32)litSize << 4) + ((U32)cLitSize << 14);
            MEM_writeLE24(dst, lhc);
        } else {
            U32 const lhc = (U32)set_compressed + (2U << 2)
                          + ((U32)litSize << 4) + ((U32)cLitSize << 18);
            MEM_writeLE32(dst, lhc);
        }
        return lhSize + cLitSize;
    }
}

/* ============================================================================
 * 4 KiB-only Sequence Statistics & Encoding (single-pass FSE, prebuilt defaults)
 * ============================================================================ */

static unsigned const kInvProbLog256[256] = {
    0,    2048, 1792, 1642, 1536, 1453, 1386, 1329, 1280, 1236, 1197, 1162,
    1130, 1100, 1073, 1047, 1024, 1001, 980,  960,  941,  923,  906,  889,
    874,  859,  844,  830,  817,  804,  791,  779,  768,  756,  745,  734,
    724,  714,  704,  694,  685,  676,  667,  658,  650,  642,  633,  626,
    618,  610,  603,  595,  588,  581,  574,  567,  561,  554,  548,  542,
    535,  529,  523,  517,  512,  506,  500,  495,  489,  484,  478,  473,
    468,  463,  458,  453,  448,  443,  438,  434,  429,  424,  420,  415,
    411,  407,  402,  398,  394,  390,  386,  382,  377,  373,  370,  366,
    362,  358,  354,  350,  347,  343,  339,  336,  332,  329,  325,  322,
    318,  315,  311,  308,  305,  302,  298,  295,  292,  289,  286,  282,
    279,  276,  273,  270,  267,  264,  261,  258,  256,  253,  250,  247,
    244,  241,  239,  236,  233,  230,  228,  225,  222,  220,  217,  215,
    212,  209,  207,  204,  202,  199,  197,  194,  192,  190,  187,  185,
    182,  180,  178,  175,  173,  171,  168,  166,  164,  162,  159,  157,
    155,  153,  151,  149,  146,  144,  142,  140,  138,  136,  134,  132,
    130,  128,  126,  123,  121,  119,  117,  115,  114,  112,  110,  108,
    106,  104,  102,  100,  98,   96,   94,   93,   91,   89,   87,   85,
    83,   82,   80,   78,   76,   74,   73,   71,   69,   67,   66,   64,
    62,   61,   59,   57,   55,   54,   52,   50,   49,   47,   46,   44,
    42,   41,   39,   37,   36,   34,   33,   31,   30,   28,   26,   25,
    23,   22,   20,   19,   17,   16,   14,   13,   11,   10,   8,    7,
    5,    4,    2,    1,
};

static size_t
crossEntropyCost4K(const S16 *norm, unsigned accuracyLog,
                   const unsigned *count, unsigned max)
{
    unsigned const shift = 8 - accuracyLog;
    size_t cost = 0;
    unsigned s;
    for (s = 0; s <= max; ++s) {
        if (count[s] == 0) continue;
        {
            unsigned const normAcc = (norm[s] != -1) ? (unsigned)norm[s] : 1U;
            unsigned const norm256 = normAcc << shift;
            cost += (size_t)count[s] * kInvProbLog256[norm256];
        }
    }
    return cost >> 8;
}

static size_t
entropyCost4K(const unsigned *count, unsigned max, size_t total)
{
    unsigned const invTotal = (unsigned)((256ULL << 16) / total);
    unsigned cost = 0;
    unsigned s;
    for (s = 0; s <= max; ++s) {
        unsigned const c = count[s];
        if (!c) continue;
        {
            unsigned norm = (c * invTotal) >> 16;
            if (norm == 0) norm = 1;
            else if (norm > 255) norm = 255;
            cost += c * kInvProbLog256[norm];
        }
    }
    return cost >> 8;
}

static size_t
selectAndBuildFSE4K(const FSE_CTable **outCTablePtr,
                    FSE_CTable *customCTable,
                    const FSE_CTable *defaultCTable,
                    unsigned defaultLog,
                    unsigned maxLog,
                    const BYTE *codes, unsigned nbSeq,
                    unsigned maxSymLimit,
                    BYTE *op, size_t oSpace,
                    U32 *typeOut,
                    void *wksp, size_t wkspSize)
{
    unsigned count[MaxSeq + 1];
    unsigned maxSym = maxSymLimit;
    size_t const mostFrequent = HIST_countFast_wksp(count, &maxSym, codes, nbSeq, wksp, wkspSize);

    if (mostFrequent == nbSeq) {
        if (nbSeq <= 2) {
            *outCTablePtr = defaultCTable;
            *typeOut = set_basic;
            return 0;
        }
        if (UNLIKELY(oSpace < 1)) return ERROR(dstSize_tooSmall);
        *op = codes[0];
        FSE_buildCTable_rle(customCTable, codes[0]);
        *outCTablePtr = customCTable;
        *typeOut = set_rle;
        return 1;
    }

    /* Fast heuristic (zero cross-entropy / division overhead):
     * for dfast (mult=8): dynamicFse_nbSeq_min = (1 << defaultLog) = 32 (OF) or 64 (LL/ML). */
    if (nbSeq < (1U << defaultLog) || mostFrequent < (nbSeq >> (defaultLog - 1))) {
        *outCTablePtr = defaultCTable;
        *typeOut = set_basic;
        return 0;
    }

    {
        S16 norm[MaxSeq + 1];
        unsigned nbSeq1 = nbSeq;
        U32 const tableLog = FSE_optimalTableLog(maxLog, nbSeq, maxSym);
        size_t ncSize;
        if (count[codes[nbSeq - 1]] > 1) {
            count[codes[nbSeq - 1]]--;
            nbSeq1--;
        }
        FORWARD_IF_ERROR(FSE_normalizeCount(norm, tableLog, count, nbSeq1, maxSym, 0), "");
        ncSize = FSE_writeNCount(op, oSpace, norm, maxSym, tableLog);
        FORWARD_IF_ERROR(ncSize, "");
        FORWARD_IF_ERROR(FSE_buildCTable_wksp(customCTable, norm, maxSym,
                                              tableLog, wksp, wkspSize), "");
        *outCTablePtr = customCTable;
        *typeOut = set_compressed;
        return ncSize;
    }
}

static size_t
encodeSequences4K(BYTE *dst, size_t dstCapacity,
                  const FSE_CTable *CTable_ML, const BYTE *mlCodeTable,
                  const FSE_CTable *CTable_OF, const BYTE *ofCodeTable,
                  const FSE_CTable *CTable_LL, const BYTE *llCodeTable,
                  const SeqDef4K *sequences, unsigned nbSeq)
{
    BIT_CStream_t blockStream;
    FSE_CState_t stateMatchLength;
    FSE_CState_t stateOffsetBits;
    FSE_CState_t stateLitLength;
    size_t n = nbSeq - 1;

    RETURN_ERROR_IF(ERR_isError(BIT_initCStream(&blockStream, dst, dstCapacity)),
                    dstSize_tooSmall, "");

    FSE_initCState2(&stateMatchLength, CTable_ML, mlCodeTable[n]);
    FSE_initCState2(&stateOffsetBits, CTable_OF, ofCodeTable[n]);
    FSE_initCState2(&stateLitLength, CTable_LL, llCodeTable[n]);

    BIT_addBits(&blockStream, sequences[n].litLength, LL_bits[llCodeTable[n]]);
    BIT_addBits(&blockStream, sequences[n].mlBase, ML_bits[mlCodeTable[n]]);
    BIT_addBits(&blockStream, sequences[n].offBase, ofCodeTable[n]);
    BIT_flushBits(&blockStream);

    for (; n > 0; ) {
        n--;
        {
            U32 const llCode = llCodeTable[n];
            U32 const ofCode = ofCodeTable[n];
            U32 const mlCode = mlCodeTable[n];
            U32 const llBits = LL_bits[llCode];
            U32 const ofBits = ofCode;
            U32 const mlBits = ML_bits[mlCode];

            /* For 4 KiB pages with FSE logs 8/7/8:
             * max bits = 7 (residual) + 23 (FSE) + 33 (extra) = 63 < 64!
             * Guaranteed single flush per sequence on 64-bit. */
            FSE_encodeSymbol(&blockStream, &stateOffsetBits, ofCode);
            FSE_encodeSymbol(&blockStream, &stateMatchLength, mlCode);
            FSE_encodeSymbol(&blockStream, &stateLitLength, llCode);
            BIT_addBits(&blockStream, sequences[n].litLength, llBits);
            BIT_addBits(&blockStream, sequences[n].mlBase, mlBits);
            BIT_addBits(&blockStream, sequences[n].offBase, ofBits);
            BIT_flushBits(&blockStream);
        }
    }

    FSE_flushCState(&blockStream, &stateMatchLength);
    FSE_flushCState(&blockStream, &stateOffsetBits);
    FSE_flushCState(&blockStream, &stateLitLength);

    {
        size_t const streamSize = BIT_closeCStream(&blockStream);
        RETURN_ERROR_IF(streamSize == 0, dstSize_tooSmall, "");
        return streamSize;
    }
}

size_t ZSTD4K_compressPage(ZSTD4K_CCtx *cctx, void *dst, size_t dstCapacity,
                             const void *src)
{
    BYTE *const ostart = (BYTE *)dst;
    BYTE *op = ostart;
    BYTE *oend;
    unsigned nbSeq, litSize;

    dstCapacity = MIN(dstCapacity, ZSTD4K_PAGE_SIZE - 1);
    if (UNLIKELY(dstCapacity < 4))
        return ERROR(dstSize_tooSmall);
    oend = ostart + dstCapacity;

    cctx->genTag = (U16)(cctx->genTag + ZSTD4K_GEN_STEP);
    if (UNLIKELY(cctx->genTag == 0)) {
        ZSTD4K_clearMatchTables(cctx);
        cctx->genTag = ZSTD4K_GEN_STEP;
    }

    if (cctx->strategy == ZSTD_fast)
        nbSeq = compressBlock_fast4K(cctx, (const BYTE *)src, &litSize);
    else
        nbSeq = compressBlock_doubleFast4K(cctx, (const BYTE *)src, &litSize);

    if (nbSeq)
        seqToCodes4K(cctx, nbSeq);

    {
        size_t const cLitSize = compressLiterals4K(cctx, op, (size_t)(oend - op),
                                                   cctx->litBuf, litSize, nbSeq);
        FORWARD_IF_ERROR(cLitSize, "");
        op += cLitSize;
    }

    if (UNLIKELY((size_t)(oend - op) < 3))
        return ERROR(dstSize_tooSmall);

    if (nbSeq < 128) {
        *op++ = (BYTE)nbSeq;
    } else {
        op[0] = (BYTE)((nbSeq >> 8) + 0x80U);
        op[1] = (BYTE)nbSeq;
        op += 2;
    }

    if (nbSeq == 0)
        return (size_t)(op - ostart);

#if ZSTD4K_STATIC_FSE
    {
        size_t const bitSz = encodeSequences4K(op, (size_t)(oend - op),
                                               cctx->defML, cctx->mlCode,
                                               cctx->defOF, cctx->ofCode,
                                               cctx->defLL, cctx->llCode,
                                               cctx->sequences, nbSeq);
        FORWARD_IF_ERROR(bitSz, "");
        op += bitSz;
    }
#else
    {
        BYTE *const seqHead = op++;
        const FSE_CTable *ctLL, *ctOF, *ctML;
        U32 llType, ofType, mlType;
        size_t hSz;

        hSz = selectAndBuildFSE4K(&ctLL, cctx->scratch.fse.fseLL, cctx->defLL,
                                  ZSTD4K_DEF_LL_LOG, ZSTD4K_LL_FSE_LOG,
                                  cctx->llCode, nbSeq, ZSTD4K_MAX_LL,
                                  op, (size_t)(oend - op), &llType,
                                  cctx->entropyWksp, sizeof(cctx->entropyWksp));
        FORWARD_IF_ERROR(hSz, "");
        op += hSz;

        hSz = selectAndBuildFSE4K(&ctOF, cctx->scratch.fse.fseOF, cctx->defOF,
                                  ZSTD4K_DEF_OF_LOG, ZSTD4K_OF_FSE_LOG,
                                  cctx->ofCode, nbSeq, ZSTD4K_MAX_OF,
                                  op, (size_t)(oend - op), &ofType,
                                  cctx->entropyWksp, sizeof(cctx->entropyWksp));
        FORWARD_IF_ERROR(hSz, "");
        op += hSz;

        hSz = selectAndBuildFSE4K(&ctML, cctx->scratch.fse.fseML, cctx->defML,
                                  ZSTD4K_DEF_ML_LOG, ZSTD4K_ML_FSE_LOG,
                                  cctx->mlCode, nbSeq, ZSTD4K_MAX_ML,
                                  op, (size_t)(oend - op), &mlType,
                                  cctx->entropyWksp, sizeof(cctx->entropyWksp));
        FORWARD_IF_ERROR(hSz, "");
        op += hSz;

        *seqHead = (BYTE)((llType << 6) | (ofType << 4) | (mlType << 2));

        {
            size_t const bitSz = encodeSequences4K(op, (size_t)(oend - op),
                                                   ctML, cctx->mlCode,
                                                   ctOF, cctx->ofCode,
                                                   ctLL, cctx->llCode,
                                                   cctx->sequences, nbSeq);
            FORWARD_IF_ERROR(bitSz, "");
            op += bitSz;
        }
    }
#endif

    return (size_t)(op - ostart);
}

/* ============================================================================
 * 4 KiB-only Decompressor (headerless, no repeatMode, no extDict, no longOff)
 * ============================================================================ */

static void
buildSeqTable4K(ZSTD_seqSymbol *dt, const S16 *norm, unsigned maxSym,
                const U32 *baseValue, const U8 *nbAddBits,
                unsigned tableLog, void *wksp)
{
    ZSTD_seqSymbol *const tableDecode = dt + 1;
    U32 const maxSV1 = maxSym + 1;
    U32 const tableSize = 1U << tableLog;
    U32 const tableMask = tableSize - 1;
    U32 const step = FSE_TABLESTEP(tableSize);
    U32 highThreshold = tableSize - 1;
    U16 *const symbolNext = (U16 *)wksp;
    BYTE *const spread = (BYTE *)(symbolNext + MaxSeq + 1);
    U32 s;

    {
        ZSTD_seqSymbol_header DTableH;
        DTableH.tableLog = tableLog;
        DTableH.fastMode = 1;
        ZSTD_memcpy(dt, &DTableH, sizeof(DTableH));
    }

    for (s = 0; s < maxSV1; s++) {
        if (norm[s] == -1) {
            tableDecode[highThreshold--].baseValue = s;
            symbolNext[s] = 1;
        } else {
            symbolNext[s] = (U16)norm[s];
        }
    }

    if (LIKELY(highThreshold == tableSize - 1)) {
        U64 const add = 0x0101010101010101ULL;
        size_t pos = 0;
        U64 sv = 0;
        size_t position = 0;
        for (s = 0; s < maxSV1; ++s, sv += add) {
            int const n = norm[s];
            int i;
            MEM_write64(spread + pos, sv);
            for (i = 8; i < n; i += 8)
                MEM_write64(spread + pos + i, sv);
            pos += (size_t)n;
        }
        for (s = 0; s < tableSize; s += 2) {
            tableDecode[position].baseValue = spread[s];
            tableDecode[(position + step) & tableMask].baseValue = spread[s + 1];
            position = (position + (step << 1)) & tableMask;
        }
    } else {
        U32 position = 0;
        for (s = 0; s < maxSV1; s++) {
            int const n = norm[s];
            int i;
            for (i = 0; i < n; i++) {
                tableDecode[position].baseValue = s;
                position = (position + step) & tableMask;
                while (UNLIKELY(position > highThreshold))
                    position = (position + step) & tableMask;
            }
        }
    }

    {
        U32 u;
        for (u = 0; u < tableSize; u++) {
            U32 const symbol = tableDecode[u].baseValue;
            U32 const nextState = symbolNext[symbol]++;
            U32 const nbBits = tableLog - ZSTD_highbit32(nextState);
            tableDecode[u].nbBits = (BYTE)nbBits;
            tableDecode[u].nextState = (U16)((nextState << nbBits) - tableSize);
            tableDecode[u].nbAdditionalBits = nbAddBits[symbol];
            tableDecode[u].baseValue = baseValue[symbol];
        }
    }
}

static size_t
buildFSETable4K(const ZSTD_seqSymbol **dtOut, ZSTD_seqSymbol *dtBuf,
                const ZSTD_seqSymbol *defaultDT,
                U32 type, const BYTE *src, size_t srcSize,
                unsigned maxSymLimit, unsigned maxLog,
                const U32 *baseValue, const U8 *nbAddBits,
                void *wksp)
{
    if (type == set_basic) {
        *dtOut = defaultDT;
        return 0;
    }
    if (type == set_rle) {
        ZSTD_seqSymbol_header DTableH;
        BYTE sym;
        if (UNLIKELY(srcSize < 1)) return ERROR(srcSize_wrong);
        sym = *src;
        if (UNLIKELY(sym > maxSymLimit)) return ERROR(corruption_detected);
        DTableH.tableLog = 0;
        DTableH.fastMode = 0;
        ZSTD_memcpy(dtBuf, &DTableH, sizeof(DTableH));
        dtBuf[1].baseValue = baseValue[sym];
        dtBuf[1].nbAdditionalBits = nbAddBits[sym];
        dtBuf[1].nbBits = 0;
        dtBuf[1].nextState = 0;
        *dtOut = dtBuf;
        return 1;
    }
    if (type == set_compressed) {
        S16 norm[MaxSeq + 1];
        unsigned maxSym = maxSymLimit;
        unsigned tableLog = maxLog;
        size_t const hSize = FSE_readNCount(norm, &maxSym, &tableLog, src, srcSize);
        FORWARD_IF_ERROR(hSize, "");
        if (UNLIKELY(tableLog > maxLog)) return ERROR(corruption_detected);
        buildSeqTable4K(dtBuf, norm, maxSym, baseValue, nbAddBits, tableLog, wksp);
        *dtOut = dtBuf;
        return hSize;
    }
    return ERROR(corruption_detected);
}

static size_t
decodeLiterals4K(ZSTD4K_DCtx *dctx, const BYTE *src, size_t srcSize,
                 const BYTE **litPtrOut, size_t *litSizeOut)
{
    U32 const litEncType = src[0] & 3U;

    if (litEncType == set_compressed) {
        U32 const lhlCode = (src[0] >> 2) & 3U;
        size_t lhSize, litSize, litCSize;
        U32 singleStream = 0;
        size_t hufRes;

        if (lhlCode <= 1) {
            if (UNLIKELY(srcSize < 4)) return ERROR(corruption_detected);
            lhSize = 3;
            singleStream = (lhlCode == 0);
            {
                U32 const lhc = MEM_readLE24(src);
                litSize = (lhc >> 4) & 0x3FFU;
                litCSize = (lhc >> 14) & 0x3FFU;
            }
        } else if (lhlCode == 2) {
            if (UNLIKELY(srcSize < 5)) return ERROR(corruption_detected);
            lhSize = 4;
            {
                U32 const lhc = MEM_readLE32(src);
                litSize = (lhc >> 4) & 0x3FFFU;
                litCSize = (lhc >> 18) & 0x3FFFU;
            }
        } else {
            return ERROR(corruption_detected);
        }

        if (UNLIKELY(litSize > ZSTD4K_PAGE_SIZE || lhSize + litCSize > srcSize))
            return ERROR(corruption_detected);

        dctx->hufTable[0] = (HUF_DTable)((ZSTD4K_HUF_MAX_LOG) * 0x1000001U);
        if (singleStream) {
            hufRes = HUF_decompress1X1_DCtx_wksp(dctx->hufTable, dctx->litBuf, litSize,
                                                 src + lhSize, litCSize,
                                                 dctx->wksp, sizeof(dctx->wksp), 0);
        } else {
            hufRes = HUF_decompress4X_hufOnly_wksp(dctx->hufTable, dctx->litBuf, litSize,
                                                   src + lhSize, litCSize,
                                                   dctx->wksp, sizeof(dctx->wksp), 0);
        }
        if (UNLIKELY(HUF_isError(hufRes)))
            return ERROR(corruption_detected);

        *litPtrOut = dctx->litBuf;
        *litSizeOut = litSize;
        return lhSize + litCSize;
    }

    if (litEncType == set_basic) {
        U32 const lhlCode = (src[0] >> 2) & 3U;
        size_t lhSize, litSize;
        if ((lhlCode & 1U) == 0) {
            lhSize = 1;
            litSize = src[0] >> 3;
        } else if (lhlCode == 1) {
            if (UNLIKELY(srcSize < 2)) return ERROR(corruption_detected);
            lhSize = 2;
            litSize = MEM_readLE16(src) >> 4;
        } else {
            if (UNLIKELY(srcSize < 3)) return ERROR(corruption_detected);
            lhSize = 3;
            litSize = MEM_readLE24(src) >> 4;
        }
        if (UNLIKELY(litSize > ZSTD4K_PAGE_SIZE || lhSize + litSize > srcSize))
            return ERROR(corruption_detected);
        *litPtrOut = src + lhSize;
        *litSizeOut = litSize;
        return lhSize + litSize;
    }

    if (litEncType == set_rle) {
        U32 const lhlCode = (src[0] >> 2) & 3U;
        size_t lhSize, litSize;
        if ((lhlCode & 1U) == 0) {
            lhSize = 1;
            litSize = src[0] >> 3;
        } else if (lhlCode == 1) {
            if (UNLIKELY(srcSize < 2)) return ERROR(corruption_detected);
            lhSize = 2;
            litSize = MEM_readLE16(src) >> 4;
        } else {
            if (UNLIKELY(srcSize < 3)) return ERROR(corruption_detected);
            lhSize = 3;
            litSize = MEM_readLE24(src) >> 4;
        }
        if (UNLIKELY(litSize > ZSTD4K_PAGE_SIZE || lhSize + 1 > srcSize))
            return ERROR(corruption_detected);
        ZSTD_memset(dctx->litBuf, src[lhSize], litSize);
        *litPtrOut = dctx->litBuf;
        *litSizeOut = litSize;
        return lhSize + 1;
    }

    return ERROR(corruption_detected);
}

FORCE_INLINE_TEMPLATE void
copy8_4k(BYTE *dst, const BYTE *src)
{
    ZSTD_memcpy(dst, src, 8);
}

FORCE_INLINE_TEMPLATE void
wildcopy8_4k(BYTE *dst, const BYTE *src, ptrdiff_t len)
{
    BYTE *const oend = dst + len;
    do {
        copy8_4k(dst, src);
        dst += 8;
        src += 8;
    } while (dst < oend);
}

size_t ZSTD4K_decompressPage(ZSTD4K_DCtx *dctx, void *dst,
                               const void *src, size_t srcSize)
{
    const BYTE *ip = (const BYTE *)src;
    const BYTE *iend;
    BYTE *const ostart = (BYTE *)dst;
    BYTE *const oend = ostart + ZSTD4K_PAGE_SIZE;
    BYTE *const olimit = oend - 16;
    BYTE *op = ostart;
    const BYTE *litPtr;
    const BYTE *litEnd;
    size_t litSize;
    unsigned nbSeq;

    if (UNLIKELY(srcSize < 2 || srcSize >= ZSTD4K_PAGE_SIZE))
        return ERROR(srcSize_wrong);
    iend = ip + srcSize;

    {
        size_t const litCSize = decodeLiterals4K(dctx, ip, srcSize, &litPtr, &litSize);
        FORWARD_IF_ERROR(litCSize, "");
        ip += litCSize;
    }
    litEnd = litPtr + litSize;
    /* dctx->litBuf has WILDCOPY_OVERLENGTH slack; raw literals in src are safe
     * for 16-byte wildcopy whenever at least 16 bytes remain in src after litEnd. */
    if (litSize && litPtr != dctx->litBuf && (size_t)(iend - litEnd) < 16) {
        ZSTD_memcpy(dctx->litBuf, litPtr, litSize);
        litPtr = dctx->litBuf;
        litEnd = litPtr + litSize;
    }

    if (UNLIKELY(ip >= iend))
        return ERROR(corruption_detected);
    nbSeq = *ip++;
    if (nbSeq >= 128) {
        if (UNLIKELY(nbSeq == 255 || ip >= iend))
            return ERROR(corruption_detected);
        nbSeq = ((nbSeq - 128U) << 8) + *ip++;
        if (UNLIKELY(nbSeq > ZSTD4K_PAGE_SIZE / MINMATCH))
            return ERROR(corruption_detected);
    }

    if (nbSeq == 0) {
        if (UNLIKELY(ip != iend || litSize != ZSTD4K_PAGE_SIZE))
            return ERROR(corruption_detected);
        ZSTD_memcpy(ostart, litPtr, ZSTD4K_PAGE_SIZE);
        return ZSTD4K_PAGE_SIZE;
    }

    {
        const ZSTD_seqSymbol *dtLL, *dtOF, *dtML;
#if ZSTD4K_STATIC_FSE
        dtLL = dctx->defLLTable;
        dtOF = dctx->defOFTable;
        dtML = dctx->defMLTable;
#else
        BYTE seqHead;
        size_t hSz;

        if (UNLIKELY(ip >= iend))
            return ERROR(corruption_detected);
        seqHead = *ip++;

        hSz = buildFSETable4K(&dtLL, dctx->llTable, dctx->defLLTable,
                              (seqHead >> 6) & 3U, ip, (size_t)(iend - ip),
                              ZSTD4K_MAX_LL, ZSTD4K_LL_FSE_LOG, LL_base, LL_bits, dctx->wksp);
        FORWARD_IF_ERROR(hSz, "");
        ip += hSz;

        hSz = buildFSETable4K(&dtOF, dctx->ofTable, dctx->defOFTable,
                              (seqHead >> 4) & 3U, ip, (size_t)(iend - ip),
                              ZSTD4K_MAX_OF, ZSTD4K_OF_FSE_LOG, OF_base, OF_bits, dctx->wksp);
        FORWARD_IF_ERROR(hSz, "");
        ip += hSz;

        hSz = buildFSETable4K(&dtML, dctx->mlTable, dctx->defMLTable,
                              (seqHead >> 2) & 3U, ip, (size_t)(iend - ip),
                              ZSTD4K_MAX_ML, ZSTD4K_ML_FSE_LOG, ML_base, ML_bits, dctx->wksp);
        FORWARD_IF_ERROR(hSz, "");
        ip += hSz;
#endif

        {
            BIT_DStream_t DStream;
            U32 prevOff0 = repStartValue[0];
            U32 prevOff1 = repStartValue[1];
            U32 prevOff2 = repStartValue[2];

            if (UNLIKELY(ERR_isError(BIT_initDStream(&DStream, ip, (size_t)(iend - ip)))))
                return ERROR(corruption_detected);

            {
                const ZSTD_seqSymbol *const tLL = dtLL + 1;
                const ZSTD_seqSymbol *const tOF = dtOF + 1;
                const ZSTD_seqSymbol *const tML = dtML + 1;
                U32 const llLog = ((const ZSTD_seqSymbol_header *)dtLL)->tableLog;
                U32 const ofLog = ((const ZSTD_seqSymbol_header *)dtOF)->tableLog;
                U32 const mlLog = ((const ZSTD_seqSymbol_header *)dtML)->tableLog;
                size_t sLL, sOF, sML;

                if (UNLIKELY(DStream.bitsConsumed + llLog + ofLog + mlLog > 64))
                    return ERROR(corruption_detected);
                sLL = BIT_readBits(&DStream, llLog);
                sOF = BIT_readBits(&DStream, ofLog);
                sML = BIT_readBits(&DStream, mlLog);
                BIT_reloadDStream(&DStream);

                for (; nbSeq; nbSeq--) {
                    ZSTD_seqSymbol const llS = tLL[sLL];
                    ZSTD_seqSymbol const mlS = tML[sML];
                    ZSTD_seqSymbol const ofS = tOF[sOF];
                    U32 const ofAdd = ofS.nbAdditionalBits;
                    U32 const mlAdd = mlS.nbAdditionalBits;
                    U32 const llAdd = llS.nbAdditionalBits;
                    U32 const consumed = DStream.bitsConsumed;
                    U32 const extraBits = ofAdd + mlAdd + llAdd;
                    /* The last sequence can start at end-of-stream with no extra bits. */
                    U64 bits = DStream.bitContainer << (consumed & 63);

                    U32 offset = ofS.baseValue + (U32)((bits >> 1) >> (63 - ofAdd));
                    bits <<= ofAdd;
                    U32 ml = mlS.baseValue + (U32)((bits >> 1) >> (63 - mlAdd));
                    bits <<= mlAdd;
                    U32 ll = llS.baseValue + (U32)((bits >> 1) >> (63 - llAdd));
                    bits <<= llAdd;
                    DStream.bitsConsumed = consumed + extraBits;

                    if (ofAdd <= 1) {
                        U32 const offCode = offset + (ll == 0);
                        if (offCode == 0) {
                            offset = prevOff0;
                        } else if (offCode == 1) {
                            offset = prevOff1;
                            prevOff1 = prevOff0;
                            prevOff0 = offset;
                        } else if (offCode == 2) {
                            offset = prevOff2;
                            prevOff2 = prevOff1;
                            prevOff1 = prevOff0;
                            prevOff0 = offset;
                        } else {
                            offset = prevOff0 - 1;
                            if (UNLIKELY(offset == 0)) return ERROR(corruption_detected);
                            prevOff2 = prevOff1;
                            prevOff1 = prevOff0;
                            prevOff0 = offset;
                        }
                    } else {
                        prevOff2 = prevOff1;
                        prevOff1 = prevOff0;
                        prevOff0 = offset;
                    }

                    if (LIKELY(nbSeq > 1)) {
                        U32 const llNb = llS.nbBits;
                        U32 const mlNb = mlS.nbBits;
                        U32 const ofNb = ofS.nbBits;
                        U32 const total = consumed + extraBits + llNb + mlNb + ofNb;

                        if (UNLIKELY(total > 64))
                            return ERROR(corruption_detected);
#if ZSTD4K_STATIC_FSE
                        /* 4K static tables guarantee nbBits >= 1: single shift! */
                        sLL = llS.nextState + (size_t)(bits >> (64 - llNb));
                        bits <<= llNb;
                        sML = mlS.nextState + (size_t)(bits >> (64 - mlNb));
                        bits <<= mlNb;
                        sOF = ofS.nextState + (size_t)(bits >> (64 - ofNb));
#else
                        sLL = llS.nextState + (size_t)((bits >> 1) >> (63 - llNb));
                        bits <<= llNb;
                        sML = mlS.nextState + (size_t)((bits >> 1) >> (63 - mlNb));
                        bits <<= mlNb;
                        sOF = ofS.nextState + (size_t)((bits >> 1) >> (63 - ofNb));
#endif
                        DStream.bitsConsumed = total;
                        BIT_reloadDStream(&DStream);
                    } else if (UNLIKELY(DStream.bitsConsumed > 64)) {
                        return ERROR(corruption_detected);
                    }

                    {
                        BYTE *oLitEnd, *oMatchEnd;
                        const BYTE *match;

                        if (UNLIKELY(ll + ml > (size_t)(oend - op) ||
                                     ll > (size_t)(litEnd - litPtr) ||
                                     !offset || offset > (size_t)(op - ostart) + ll))
                            return ERROR(corruption_detected);

                        oLitEnd = op + ll;
                        oMatchEnd = oLitEnd + ml;
                        match = oLitEnd - offset;
                        if (LIKELY(oMatchEnd <= olimit)) {
                            if (ll) {
                                copy16_4k(op, litPtr);
                                if (UNLIKELY(ll > 16))
                                    wildcopy16_4k(op + 16, litPtr + 16, (ptrdiff_t)ll - 16);
                            }
                            if (LIKELY(offset >= 8)) {
                                copy8_4k(oLitEnd, match);
                                if (ml > 8) {
                                    if (offset >= 16) {
                                        copy16_4k(oLitEnd + 8, match + 8);
                                        if (UNLIKELY(ml > 24))
                                            wildcopy16_4k(oLitEnd + 24, match + 24, (ptrdiff_t)ml - 24);
                                    } else {
                                        wildcopy8_4k(oLitEnd + 8, match + 8, (ptrdiff_t)ml - 8);
                                    }
                                }
                            } else if (offset == 1) {
                                ZSTD_memset(oLitEnd, *match, ml);
                            } else {
                                BYTE *p = oLitEnd;
                                while (p < oMatchEnd)
                                    *p++ = *match++;
                            }
                        } else {
                            /* Safe tail near end of 4 KiB page */
                            ZSTD_memcpy(op, litPtr, ll);
                            if (offset >= ml) {
                                ZSTD_memcpy(oLitEnd, match, ml);
                            } else {
                                BYTE *p = oLitEnd;
                                while (p < oMatchEnd)
                                    *p++ = *match++;
                            }
                        }
                        op = oMatchEnd;
                        litPtr += ll;
                    }
                }
            }

            if (UNLIKELY(!BIT_endOfDStream(&DStream)))
                return ERROR(corruption_detected);
        }
    }

    {
        size_t const lastLL = (size_t)(litEnd - litPtr);
        if (UNLIKELY(lastLL != (size_t)(oend - op)))
            return ERROR(corruption_detected);
        ZSTD_memcpy(op, litPtr, lastLL);
    }

    return ZSTD4K_PAGE_SIZE;
}
