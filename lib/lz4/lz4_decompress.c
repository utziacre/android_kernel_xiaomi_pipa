// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
/*
 * LZ4 - Fast LZ compression algorithm
 * Copyright (C) 2011-2026, Yann Collet.
 * BSD 2-Clause License (http://www.opensource.org/licenses/bsd-license.php)
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *	* Redistributions of source code must retain the above copyright
 *	  notice, this list of conditions and the following disclaimer.
 *	* Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following disclaimer
 * in the documentation and/or other materials provided with the
 * distribution.
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * You can contact the author at :
 *	- LZ4 homepage : http://www.lz4.org
 *	- LZ4 source repository : https://github.com/lz4/lz4
 *
 *	Changed for kernel usage by:
 *	Sven Schmidt <4sschmid@informatik.uni-hamburg.de>
 *	Updated to LZ4 v1.12.0 core routines.
 */

/*-************************************
 *	Dependencies
 **************************************/
#include "lz4defs.h"
#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/unaligned.h>

/*-*****************************
 *	Decompression functions
 *******************************/

#define DEBUGLOG(l, ...) do {} while (0)

#ifndef assert
#define assert(condition) ((void)0)
#endif

#define LZ4_MIN(a, b) ((a) < (b) ? (a) : (b))

static const unsigned int inc32table[8] = {0, 1, 2, 1, 0, 4, 4, 4};
static const int dec64table[8] = {0, 0, 0, -1, -4, 1, 2, 3};

/*
 * LZ4_memcpy_using_offset_base() :
 * copy a match of length >= MINMATCH (srcPtr + offset == dstPtr, overlap allowed),
 * can overwrite up to 12 bytes beyond dstEnd.
 */
static FORCE_INLINE void
LZ4_memcpy_using_offset_base(BYTE *dstPtr, const BYTE *srcPtr,
			     BYTE *dstEnd, const size_t offset)
{
	assert(srcPtr + offset == dstPtr);
	if (unlikely(offset < 8)) {
		LZ4_write32(dstPtr, 0);
		dstPtr[0] = srcPtr[0];
		dstPtr[1] = srcPtr[1];
		dstPtr[2] = srcPtr[2];
		dstPtr[3] = srcPtr[3];
		srcPtr += inc32table[offset];
		LZ4_memcpy(dstPtr + 4, srcPtr, 4);
		srcPtr -= dec64table[offset];
	} else {
		LZ4_copy8(dstPtr, srcPtr);
		srcPtr += 8;
	}
	dstPtr += 8;

	/* srcPtr is now at least 8 bytes behind dstPtr */
	LZ4_copy8(dstPtr, srcPtr);
	if (dstEnd > dstPtr + 8)
		LZ4_wildCopy8(dstPtr + 8, srcPtr + 8, dstEnd);
}

#if LZ4_FAST_DEC_LOOP
/*
 * LZ4_memcpy_using_offset() presumes :
 * - dstEnd >= dstPtr + MINMATCH
 * - there is at least 12 bytes available to write after dstEnd
 */
static FORCE_INLINE void
LZ4_memcpy_using_offset(BYTE *dstPtr, const BYTE *srcPtr,
			BYTE *dstEnd, const size_t offset)
{
	BYTE v[8];

	assert(dstEnd >= dstPtr + MINMATCH);

	switch (offset) {
	case 1: {
		U64 const fill = (U64)(*srcPtr) * 0x0101010101010101ULL;

		LZ4_memcpy(v, &fill, 8);
		break;
	}
	case 2:
		LZ4_memcpy(v, srcPtr, 2);
		LZ4_memcpy(&v[2], srcPtr, 2);
		LZ4_memcpy(&v[4], v, 4);
		break;
	case 4:
		LZ4_memcpy(v, srcPtr, 4);
		LZ4_memcpy(&v[4], srcPtr, 4);
		break;
	default:
		LZ4_memcpy_using_offset_base(dstPtr, srcPtr, dstEnd, offset);
		return;
	}

	LZ4_copy8(dstPtr, v);
	dstPtr += 8;
	while (dstPtr < dstEnd) {
		LZ4_copy8(dstPtr, v);
		dstPtr += 8;
	}
}
#endif

/*
 * Read the variable-length literal or match length.
 * @ipPtr : pointer to input pointer, will be advanced
 * @ilimit : read is forbidden beyond this position (must be within input buffer)
 */
typedef size_t Rvl_t;
static const Rvl_t rvl_error = (Rvl_t)(-1);

static FORCE_INLINE Rvl_t
read_variable_length(const BYTE **ipPtr, const BYTE *ilimit)
{
	Rvl_t s, length = 0;

	assert(ipPtr != NULL);
	assert(*ipPtr != NULL);
	assert(ilimit != NULL);
	if (unlikely((*ipPtr) >= ilimit))
		return rvl_error;
	s = **ipPtr;
	(*ipPtr)++;
	length += s;
	if (likely(s != 255))
		return length;
	do {
		if (unlikely((*ipPtr) >= ilimit))
			return rvl_error;
		s = **ipPtr;
		(*ipPtr)++;
		length += s;
		if ((sizeof(length) < 8) && unlikely(length > ((Rvl_t)(-1) / 2)))
			return rvl_error;
	} while (s == 255);

	return length;
}

/*
 * LZ4_copyMatchExact() :
 * copy a match of length bytes from match to op (match < op, overlap allowed),
 * writing nothing beyond op+length. Invalid offset 0 (match == op) produces 0 bytes.
 */
static noinline BYTE *
LZ4_copyMatchExact(BYTE *op, const BYTE *match, size_t length)
{
	if (unlikely(match == op)) {
		MEM_INIT(op, 0, length);
		return op + length;
	}
	while (length > (size_t)(op - match)) {
		size_t const available = (size_t)(op - match);

		LZ4_memcpy(op, match, available);
		op += available;
		length -= available;
		if (available >= 2048)
			match += available;
	}
	LZ4_memcpy(op, match, length);
	return op + length;
}

/*
 * LZ4_copyExtDictMatch() :
 * copy a match starting `inDict` bytes before `dictEnd` (within the external dictionary),
 * possibly stretching into the current block at `lowPrefix`.
 */
static FORCE_INLINE BYTE *
LZ4_copyExtDictMatch(BYTE *op, size_t inDict, size_t length,
		     const BYTE *lowPrefix, const BYTE *dictEnd)
{
	if (length <= inDict) {
		LZ4_memmove(op, dictEnd - inDict, length);
		return op + length;
	}
	LZ4_memcpy(op, dictEnd - inDict, inDict);
	return LZ4_copyMatchExact(op + inDict, lowPrefix, length - inDict);
}

static int LZ4_decompress_safe_withPrefix64k(const char *source, char *dest,
	int compressedSize, int maxOutputSize);
static int LZ4_decompress_safe_partial_withPrefix64k(const char *source,
	char *dest, int compressedSize, int targetOutputSize, int dstCapacity);

/*
 * LZ4_decompress_generic() :
 * This generic decompression function covers all safe decoding use cases.
 * It shall be instantiated several times, using different sets of directives.
 */
static FORCE_INLINE int LZ4_decompress_generic(
	const char *const src,
	char *const dst,
	int srcSize,
	int outputSize,
	earlyEnd_directive partialDecoding,
	dict_directive dict,
	const BYTE *const lowPrefix,
	const BYTE *const dictStart,
	const size_t dictSize)
{
	if ((src == NULL) || (outputSize < 0))
		return -1;

	/* Special cases (checked before pointer arithmetic on src/dst) */
	if (unlikely(outputSize == 0)) {
		if (partialDecoding)
			return 0;
		if ((srcSize == 1) && ((*(const BYTE *)src >> ML_BITS) == 0))
			return 0;
		return (srcSize > 1) ? -2 : -1;
	}
	if (unlikely(srcSize <= 0))
		return -1;
	assert(dst != NULL);
	assert((dict != usingExtDict) || (dictSize == 0) || (dictStart != NULL));

	{
		const BYTE *ip = (const BYTE *)src;
		const BYTE *const iend = ip + srcSize;

		BYTE *op = (BYTE *)dst;
		BYTE *const oend = op + outputSize;

		const BYTE *const dictEnd = (dictStart == NULL) ? NULL : dictStart + dictSize;

		/* withPrefix64k : offset <= 65535 can't reach beyond the 64 KB prefix */
		const int checkOffset = (dict != withPrefix64k) && (dictSize < (size_t)(64 * KB));

		const BYTE *shortiend;
		const BYTE *shortoend;
		const BYTE *iendRvlLit;
		const BYTE *iendRvlMatch;

		const BYTE *match;
		size_t offset;
		size_t ml;

		assert(lowPrefix <= op);

#if LZ4_FAST_DEC_LOOP
		if ((((oend - op) < FASTLOOP_SAFE_DISTANCE) | ((iend - ip) < 18))
		    || ((dict == usingExtDict) && (dictEnd == NULL)))
			goto safe_decode;

		if ((dict == usingExtDict)
		    && (((uptrval)lowPrefix < (64 * KB))
			|| ((uptrval)dictEnd - (uptrval)lowPrefix - LZ4_DISTANCE_ABSOLUTE_MAX < FASTLOOP_SAFE_DISTANCE)))
			goto safe_decode;

		{
			const BYTE *const fastOend =
				((dict == usingExtDict)
				 && ((size_t)(oend - lowPrefix) > (64 * KB) + FASTLOOP_SAFE_DISTANCE))
				? (lowPrefix + (64 * KB)) : (oend - FASTLOOP_SAFE_DISTANCE);
			const uptrval dictFloor = ((dict == usingExtDict) && (dictSize < (64 * KB)))
				? ((uptrval)lowPrefix - dictSize) : 0;
			(void)dictFloor;

			while (1) {
				unsigned int token;
				size_t ll;
				BYTE *cpy;

				assert(oend - op >= FASTLOOP_SAFE_DISTANCE);
				assert(ip < iend);
				token = *ip++;
				ll = token >> ML_BITS;

				if (ip > iend - (16 + 1)) {
					ip--;
					break;
				}

				/* decode literal length */
				if (ll == RUN_MASK) {
					const BYTE *const tokenPos = ip - 1;
					size_t const addl = read_variable_length(&ip, iend - RUN_MASK);

					if (addl == rvl_error)
						goto _output_error;
					ll += addl;

					LZ4_STATIC_ASSERT(MFLIMIT >= WILDCOPYLENGTH);
#if LZ4_WILDCOPY64
					if ((ll + 64 > (size_t)(oend - op)) ||
					    (ll + 64 > (size_t)(iend - ip))) {
						ip = tokenPos;
						break;
					}
					cpy = op + ll;
					LZ4_wildCopy64(op, ip, cpy);
#else
					if ((ll + 32 > (size_t)(oend - op)) ||
					    (ll + 32 > (size_t)(iend - ip))) {
						ip = tokenPos;
						break;
					}
					cpy = op + ll;
					LZ4_wildCopy32(op, ip, cpy);
#endif
					ip += ll;
					op = cpy;
				} else {
					LZ4_copy16(op, ip);
					ip += ll;
					op += ll;
				}

				/* get offset */
				offset = LZ4_readLE16(ip);
				ip += 2;
				match = op - offset;
				assert(match <= op);

				/* get matchlength */
				ml = token & ML_MASK;

				if (ml == ML_MASK) {
					size_t const addl = read_variable_length(&ip, iend - (1 + LASTLITERALS));

					if (addl == rvl_error)
						goto _output_error;
					ml += addl;
					if (unlikely(ml > (size_t)(-1) - (MINMATCH + MATCH_SAFEGUARD_DISTANCE)))
						goto _output_error;
					ml += MINMATCH;
					if ((op >= fastOend) || (ml >= (size_t)(fastOend - op)))
						goto safe_match_copy;
				} else {
					ml += MINMATCH;
					if (unlikely(op + ml >= fastOend))
						goto safe_match_copy;
				}

				/* match length from token only (<= 18), no overlap : copy 18 bytes */
				if (((token & ML_MASK) != ML_MASK) && (offset >= 8)) {
					if ((dict == withPrefix64k) ||
					    ((dict == noDict) && (match >= lowPrefix))) {
						assert(match >= lowPrefix);
						assert(match <= op);
						assert(op + 18 <= oend);
						LZ4_copy18(op, match);
						op += ml;
						continue;
					}
					if (dict == usingExtDict) {
						if (unlikely((uptrval)match < dictFloor))
							goto _offset_error;
						{
							uptrval const inDict = (uptrval)lowPrefix - (uptrval)match;

							if (likely((uptrval)(inDict - 1) >= 17)) {
								const BYTE *const m = (match < lowPrefix)
									? (dictEnd - inDict) : match;

								assert(op + 18 <= oend);
								LZ4_copy18(op, m);
								op += ml;
								continue;
							}
						}
					}
				}

				assert(op + ml < oend - FASTLOOP_SAFE_DISTANCE);

				if ((dict == usingExtDict) ? unlikely((uptrval)match < dictFloor)
							   : (checkOffset && unlikely(match + dictSize < lowPrefix)))
					goto _offset_error;

				/* match starting within external dictionary */
				if ((dict == usingExtDict) && (match < lowPrefix)) {
					size_t const inDict = (size_t)(lowPrefix - match);

					assert(dictEnd != NULL);
					if (ml + 16 <= inDict) {
						LZ4_wildCopy16(op, dictEnd - inDict, op + ml);
						op += ml;
						continue;
					}
					op = LZ4_copyExtDictMatch(op, inDict, ml, lowPrefix, dictEnd);
					continue;
				}

				/* copy match within block */
				cpy = op + ml;
				assert((op <= oend) && (oend - op >= 64));
				if (unlikely(offset < 16)) {
					LZ4_memcpy_using_offset(op, match, cpy, offset);
#if LZ4_WILDCOPY64
				} else if (offset >= 64) {
					LZ4_wildCopy64(op, match, cpy);
#endif
				} else {
					LZ4_wildCopy32(op, match, cpy);
				}

				op = cpy;
			}
		}
		goto safe_decode;
safe_match_copy:
		shortiend = iend - 14 - 2;
		shortoend = oend - 14 - 18;
		iendRvlLit = iend - RUN_MASK;
		iendRvlMatch = iend - (1 + LASTLITERALS);
		goto safe_match_copy_body;
safe_decode:
#endif

		shortiend = (((iend - ip) >= 14 + 2) && ((oend - op) >= 14 + 18))
			    ? (iend - 14 - 2) : ip;
		shortoend = ((oend - op) >= 14 + 18)
			    ? (oend - 14 - 18) : op;
		iendRvlLit = ((size_t)(iend - ip) >= RUN_MASK) ? (iend - RUN_MASK) : ip;
		iendRvlMatch = ((iend - ip) >= 1 + LASTLITERALS) ? (iend - (1 + LASTLITERALS)) : ip;

		while (1) {
			unsigned int token;
			size_t ll;
			BYTE *cpy;

			assert(ip < iend);
			if ((dict == usingExtDict)
			    && unlikely((size_t)(op - lowPrefix) >= (64 * KB))
			    && ((oend - op) >= FASTLOOP_SAFE_DISTANCE)) {
				int const rem = partialDecoding
					? LZ4_decompress_safe_partial_withPrefix64k((const char *)ip,
						(char *)op, (int)(iend - ip),
						(int)(oend - op), (int)(oend - op))
					: LZ4_decompress_safe_withPrefix64k((const char *)ip,
						(char *)op, (int)(iend - ip),
						(int)(oend - op));
				return (rem < 0) ? rem : (int)(op - (BYTE *)dst) + rem;
			}

			token = *ip++;
			ll = token >> ML_BITS;

			/*
			 * Deliberate use of `&' instead of `&&' so compilers can
			 * parallelize both boundary checks without extra branches.
			 */
			if ((ll != RUN_MASK)
			    && likely((ip < shortiend) & (op <= shortoend))) {
				LZ4_copy16(op, ip);
				op += ll;
				ip += ll;

				offset = LZ4_readLE16(ip);
				ip += 2;
				match = op - offset;
				assert(match <= op);
				ml = token & ML_MASK;

				if ((ml != ML_MASK)
				    && (offset >= 8)
				    && (dict == withPrefix64k || match >= lowPrefix)) {
					LZ4_copy18(op, match);
					op += ml + MINMATCH;
					continue;
				}
			} else {
				if (ll == RUN_MASK) {
					size_t const addl = read_variable_length(&ip, iendRvlLit);

					if (addl == rvl_error)
						goto _output_error;
					ll += addl;
					if (unlikely(ll > (size_t)(-1) - MFLIMIT))
						goto _output_error;
				}

				LZ4_STATIC_ASSERT(MFLIMIT >= WILDCOPYLENGTH);
				if ((ll + MFLIMIT > (size_t)(oend - op)) ||
				    (ll + (2 + 1 + LASTLITERALS) > (size_t)(iend - ip))) {
					if (partialDecoding) {
						ll = LZ4_MIN(ll, (size_t)(iend - ip));
						ll = LZ4_MIN(ll, (size_t)(oend - op));
					} else if ((ll != (size_t)(iend - ip)) ||
						   (ll > (size_t)(oend - op))) {
						if ((ll <= (size_t)(iend - ip)) &&
						    (ll + MFLIMIT > (size_t)(oend - op)))
							goto _dst_too_small;
						goto _output_error;
					}
					/*
					 * supports overlapping memory regions; only matters
					 * for in-place decompression scenarios
					 */
					LZ4_memmove(op, ip, ll);
					ip += ll;
					op += ll;
					if (!partialDecoding || (op == oend) ||
					    ((size_t)(iend - ip) <= 2))
						break;
				} else {
					cpy = op + ll;
					LZ4_wildCopy8(op, ip, cpy);
					ip += ll;
					op = cpy;
				}

				offset = LZ4_readLE16(ip);
				ip += 2;
				match = op - offset;
				ml = token & ML_MASK;
			}

			if (ml == ML_MASK) {
				size_t const addl = read_variable_length(&ip, iendRvlMatch);

				if (addl == rvl_error)
					goto _output_error;
				ml += addl;
				if (unlikely(ml > (size_t)(-1) - (MINMATCH + MATCH_SAFEGUARD_DISTANCE)))
					goto _output_error;
			}
			ml += MINMATCH;

#if LZ4_FAST_DEC_LOOP
safe_match_copy_body:
#endif
			assert(op <= oend);
			if (dict == usingExtDict) {
				if (match < lowPrefix) {
					size_t const inDict = (size_t)(lowPrefix - match);

					if (checkOffset && unlikely(inDict > dictSize))
						goto _offset_error;
					if (unlikely(ml + LASTLITERALS > (size_t)(oend - op))) {
						if (partialDecoding)
							ml = LZ4_MIN(ml, (size_t)(oend - op));
						else
							goto _dst_too_small;
					}
					assert(dictEnd != NULL);
					op = LZ4_copyExtDictMatch(op, inDict, ml, lowPrefix, dictEnd);
					continue;
				}
			} else if (checkOffset && unlikely(match < lowPrefix)) {
				goto _offset_error;
			}
			assert(match >= lowPrefix);

			LZ4_STATIC_ASSERT(MATCH_SAFEGUARD_DISTANCE >= LASTLITERALS);
			if (unlikely(ml + MATCH_SAFEGUARD_DISTANCE > (size_t)(oend - op))) {
				if (ml + LASTLITERALS > (size_t)(oend - op)) {
					if (partialDecoding)
						ml = LZ4_MIN(ml, (size_t)(oend - op));
					else
						goto _dst_too_small;
				}
				op = LZ4_copyMatchExact(op, match, ml);
				if (op == oend)
					break;
				continue;
			}

			cpy = op + ml;
			LZ4_memcpy_using_offset_base(op, match, cpy, offset);
			op = cpy;
		}

		return (int)(((char *)op) - dst);

_output_error:
		return -1;
_dst_too_small:
		return -2;
_offset_error:
		return -3;
	}
}

/*===== Instantiate the API decoding functions. =====*/

LZ4_FORCE_O2
int LZ4_decompress_safe(const char *source, char *dest,
	int compressedSize, int maxDecompressedSize)
{
	return LZ4_decompress_generic(source, dest,
				      compressedSize, maxDecompressedSize,
				      decode_full_block, noDict,
				      (BYTE *)dest, NULL, 0);
}

LZ4_FORCE_O2
int LZ4_decompress_safe_partial(const char *src, char *dst,
	int compressedSize, int targetOutputSize, int dstCapacity)
{
	dstCapacity = LZ4_MIN(targetOutputSize, dstCapacity);
	return LZ4_decompress_generic(src, dst, compressedSize, dstCapacity,
				      partial_decode, noDict,
				      (BYTE *)dst, NULL, 0);
}

/*===== Instantiate a few more decoding cases, used more than once. =====*/

LZ4_FORCE_O2
static int LZ4_decompress_safe_withPrefix64k(const char *source, char *dest,
	int compressedSize, int maxOutputSize)
{
	return LZ4_decompress_generic(source, dest,
				      compressedSize, maxOutputSize,
				      decode_full_block, withPrefix64k,
				      (BYTE *)dest - LZ4_DISTANCE_ABSOLUTE_MAX,
				      NULL, 0);
}

LZ4_FORCE_O2
static int LZ4_decompress_safe_partial_withPrefix64k(const char *source,
	char *dest, int compressedSize, int targetOutputSize, int dstCapacity)
{
	dstCapacity = LZ4_MIN(targetOutputSize, dstCapacity);
	return LZ4_decompress_generic(source, dest, compressedSize, dstCapacity,
				      partial_decode, withPrefix64k,
				      (BYTE *)dest - LZ4_DISTANCE_ABSOLUTE_MAX,
				      NULL, 0);
}

LZ4_FORCE_O2
static int LZ4_decompress_safe_withSmallPrefix(const char *source, char *dest,
	int compressedSize, int maxOutputSize, size_t prefixSize)
{
	return LZ4_decompress_generic(source, dest,
				      compressedSize, maxOutputSize,
				      decode_full_block, noDict,
				      (BYTE *)dest - prefixSize, NULL, 0);
}

LZ4_FORCE_O2
static int LZ4_decompress_safe_partial_withSmallPrefix(const char *source,
	char *dest, int compressedSize, int targetOutputSize, int dstCapacity,
	size_t prefixSize)
{
	dstCapacity = LZ4_MIN(targetOutputSize, dstCapacity);
	return LZ4_decompress_generic(source, dest, compressedSize, dstCapacity,
				      partial_decode, noDict,
				      (BYTE *)dest - prefixSize, NULL, 0);
}

LZ4_FORCE_O2
static int LZ4_decompress_safe_forceExtDict(const char *source, char *dest,
	int compressedSize, int maxOutputSize,
	const void *dictStart, size_t dictSize)
{
	return LZ4_decompress_generic(source, dest,
				      compressedSize, maxOutputSize,
				      decode_full_block, usingExtDict,
				      (BYTE *)dest, (const BYTE *)dictStart, dictSize);
}

LZ4_FORCE_O2
static int LZ4_decompress_safe_partial_forceExtDict(const char *source,
	char *dest, int compressedSize, int targetOutputSize, int dstCapacity,
	const void *dictStart, size_t dictSize)
{
	dstCapacity = LZ4_MIN(targetOutputSize, dstCapacity);
	return LZ4_decompress_generic(source, dest, compressedSize, dstCapacity,
				      partial_decode, usingExtDict,
				      (BYTE *)dest, (const BYTE *)dictStart, dictSize);
}

static FORCE_INLINE int LZ4_decompress_safe_doubleDict(
	const char *source, char *dest,
	int compressedSize, int maxOutputSize,
	size_t prefixSize, const void *dictStart, size_t dictSize)
{
	return LZ4_decompress_generic(source, dest,
				      compressedSize, maxOutputSize,
				      decode_full_block, usingExtDict,
				      (BYTE *)dest - prefixSize,
				      (const BYTE *)dictStart, dictSize);
}

/*===== streaming decompression functions =====*/

int LZ4_setStreamDecode(LZ4_streamDecode_t *LZ4_streamDecode,
	const char *dictionary, int dictSize)
{
	LZ4_streamDecode_t_internal *lz4sd = &LZ4_streamDecode->internal_donotuse;

	if (dictSize < 0)
		return 0;
	lz4sd->prefixSize = (size_t)dictSize;
	if (dictSize) {
		assert(dictionary != NULL);
		lz4sd->prefixEnd = (const BYTE *)dictionary + dictSize;
	} else {
		lz4sd->prefixEnd = (const BYTE *)dictionary;
	}
	lz4sd->externalDict = NULL;
	lz4sd->extDictSize = 0;
	return 1;
}

LZ4_FORCE_O2
int LZ4_decompress_safe_continue(LZ4_streamDecode_t *LZ4_streamDecode,
	const char *source, char *dest, int compressedSize, int maxOutputSize)
{
	LZ4_streamDecode_t_internal *lz4sd = &LZ4_streamDecode->internal_donotuse;
	int result;

	if (lz4sd->prefixSize == 0) {
		assert(lz4sd->extDictSize == 0);
		result = LZ4_decompress_safe(source, dest,
			compressedSize, maxOutputSize);
		if (result <= 0)
			return result;
		lz4sd->prefixSize = (size_t)result;
		lz4sd->prefixEnd = (BYTE *)dest + result;
	} else if (lz4sd->prefixEnd == (BYTE *)dest) {
		if (lz4sd->prefixSize >= 64 * KB - 1)
			result = LZ4_decompress_safe_withPrefix64k(source, dest,
				compressedSize, maxOutputSize);
		else if (lz4sd->extDictSize == 0)
			result = LZ4_decompress_safe_withSmallPrefix(source,
				dest, compressedSize, maxOutputSize,
				lz4sd->prefixSize);
		else
			result = LZ4_decompress_safe_doubleDict(source, dest,
				compressedSize, maxOutputSize,
				lz4sd->prefixSize,
				lz4sd->externalDict, lz4sd->extDictSize);
		if (result <= 0)
			return result;
		lz4sd->prefixSize += (size_t)result;
		lz4sd->prefixEnd += result;
	} else {
		const BYTE *const externalDict = lz4sd->prefixEnd - lz4sd->prefixSize;

		result = LZ4_decompress_safe_forceExtDict(source, dest,
			compressedSize, maxOutputSize,
			externalDict, lz4sd->prefixSize);
		if (result <= 0)
			return result;
		lz4sd->extDictSize = lz4sd->prefixSize;
		lz4sd->externalDict = externalDict;
		lz4sd->prefixSize = (size_t)result;
		lz4sd->prefixEnd = (BYTE *)dest + result;
	}

	return result;
}

int LZ4_decompress_safe_usingDict(const char *source, char *dest,
	int compressedSize, int maxOutputSize,
	const char *dictStart, int dictSize)
{
	if (dictSize < 0)
		return -1;
	if (dictSize == 0)
		return LZ4_decompress_safe(source, dest,
					   compressedSize, maxOutputSize);
	assert(dictStart != NULL);
	if (dictStart + dictSize == dest) {
		if (dictSize >= 64 * KB - 1)
			return LZ4_decompress_safe_withPrefix64k(source, dest,
				compressedSize, maxOutputSize);
		return LZ4_decompress_safe_withSmallPrefix(source, dest,
			compressedSize, maxOutputSize, (size_t)dictSize);
	}
	return LZ4_decompress_safe_forceExtDict(source, dest,
		compressedSize, maxOutputSize, dictStart, (size_t)dictSize);
}

int LZ4_decompress_safe_partial_usingDict(const char *source, char *dest,
	int compressedSize, int targetOutputSize, int dstCapacity,
	const char *dictStart, int dictSize)
{
	if (dictSize < 0)
		return -1;
	if (dictSize == 0)
		return LZ4_decompress_safe_partial(source, dest,
			compressedSize, targetOutputSize, dstCapacity);
	assert(dictStart != NULL);
	if (dictStart + dictSize == dest) {
		if (dictSize >= 64 * KB - 1)
			return LZ4_decompress_safe_partial_withPrefix64k(source, dest,
				compressedSize, targetOutputSize, dstCapacity);
		return LZ4_decompress_safe_partial_withSmallPrefix(source, dest,
			compressedSize, targetOutputSize, dstCapacity, (size_t)dictSize);
	}
	return LZ4_decompress_safe_partial_forceExtDict(source, dest,
		compressedSize, targetOutputSize, dstCapacity,
		dictStart, (size_t)dictSize);
}

/*-*************************************************
 *	Legacy LZ4_decompress_fast*() variants
 *	(kept for kernel ABI and PREBOOT unlz4 compatibility)
 ***************************************************/
static size_t read_long_length_no_check(const BYTE **pp)
{
	size_t b, l = 0;

	do {
		b = **pp;
		(*pp)++;
		l += b;
	} while (b == 255);
	return l;
}

static FORCE_INLINE int LZ4_decompress_unsafe_generic(
	const BYTE *const istart,
	BYTE *const ostart,
	int decompressedSize,
	size_t prefixSize,
	const BYTE *const dictStart,
	const size_t dictSize)
{
	const BYTE *ip = istart;
	BYTE *op = ostart;
	BYTE *oend;
	const BYTE *const prefixStart = ostart - prefixSize;

	if (dictStart == NULL)
		assert(dictSize == 0);
	if (decompressedSize < 0)
		return -1;
	oend = ostart + decompressedSize;

	while (1) {
		unsigned int token = *ip++;

		/* literals */
		{
			size_t ll = token >> ML_BITS;

			if (ll == 15)
				ll += read_long_length_no_check(&ip);
			if ((size_t)(oend - op) < ll)
				return -1;
			LZ4_memmove(op, ip, ll);
			op += ll;
			ip += ll;
			if ((size_t)(oend - op) < MFLIMIT) {
				if (op == oend)
					break;
				return -1;
			}
		}

		/* match */
		{
			size_t ml = token & 15;
			size_t const offset = LZ4_readLE16(ip);

			ip += 2;
			if (ml == 15)
				ml += read_long_length_no_check(&ip);
			ml += MINMATCH;

			if ((size_t)(oend - op) < ml)
				return -1;

			{
				const BYTE *match = op - offset;

				if (offset > (size_t)(op - prefixStart) + dictSize)
					return -1;

				if (offset > (size_t)(op - prefixStart)) {
					const BYTE *const dictEnd = dictStart + dictSize;
					const BYTE *extMatch =
						dictEnd - (offset - (size_t)(op - prefixStart));
					size_t const extml = (size_t)(dictEnd - extMatch);

					if (extml > ml) {
						LZ4_memmove(op, extMatch, ml);
						op += ml;
						ml = 0;
					} else {
						LZ4_memmove(op, extMatch, extml);
						op += extml;
						ml -= extml;
					}
					match = prefixStart;
				}

				{
					size_t u;

					for (u = 0; u < ml; u++)
						op[u] = match[u];
				}
			}
			op += ml;
			if ((size_t)(oend - op) < LASTLITERALS)
				return -1;
		}
	}
	return (int)(ip - istart);
}

LZ4_FORCE_O2
int LZ4_decompress_fast(const char *source, char *dest, int originalSize)
{
	return LZ4_decompress_unsafe_generic((const BYTE *)source, (BYTE *)dest,
					     originalSize, 0, NULL, 0);
}

LZ4_FORCE_O2
static int LZ4_decompress_fast_extDict(const char *source, char *dest,
	int originalSize, const void *dictStart, size_t dictSize)
{
	return LZ4_decompress_unsafe_generic((const BYTE *)source, (BYTE *)dest,
					     originalSize, 0,
					     (const BYTE *)dictStart, dictSize);
}

LZ4_FORCE_O2
int LZ4_decompress_fast_continue(LZ4_streamDecode_t *LZ4_streamDecode,
	const char *source, char *dest, int originalSize)
{
	LZ4_streamDecode_t_internal *const lz4sd = &LZ4_streamDecode->internal_donotuse;
	int result;

	assert(originalSize >= 0);

	if (lz4sd->prefixSize == 0) {
		assert(lz4sd->extDictSize == 0);
		result = LZ4_decompress_fast(source, dest, originalSize);
		if (result <= 0)
			return result;
		lz4sd->prefixSize = (size_t)originalSize;
		lz4sd->prefixEnd = (BYTE *)dest + originalSize;
	} else if (lz4sd->prefixEnd == (BYTE *)dest) {
		result = LZ4_decompress_unsafe_generic(
			(const BYTE *)source, (BYTE *)dest, originalSize,
			lz4sd->prefixSize,
			lz4sd->externalDict, lz4sd->extDictSize);
		if (result <= 0)
			return result;
		lz4sd->prefixSize += (size_t)originalSize;
		lz4sd->prefixEnd += originalSize;
	} else {
		const BYTE *const externalDict = lz4sd->prefixEnd - lz4sd->prefixSize;

		result = LZ4_decompress_fast_extDict(source, dest,
			originalSize, externalDict, lz4sd->prefixSize);
		if (result <= 0)
			return result;
		lz4sd->extDictSize = lz4sd->prefixSize;
		lz4sd->externalDict = externalDict;
		lz4sd->prefixSize = (size_t)originalSize;
		lz4sd->prefixEnd = (BYTE *)dest + originalSize;
	}
	return result;
}

int LZ4_decompress_fast_usingDict(const char *source, char *dest,
	int originalSize, const char *dictStart, int dictSize)
{
	if (dictSize < 0)
		return -1;
	assert((dictSize == 0) || (dictStart != NULL));
	if (dictSize == 0 || dictStart + dictSize == dest)
		return LZ4_decompress_unsafe_generic(
			(const BYTE *)source, (BYTE *)dest, originalSize,
			(size_t)dictSize, NULL, 0);
	return LZ4_decompress_fast_extDict(source, dest, originalSize,
		dictStart, (size_t)dictSize);
}

#ifndef STATIC
EXPORT_SYMBOL(LZ4_decompress_safe);
EXPORT_SYMBOL(LZ4_decompress_safe_partial);
EXPORT_SYMBOL(LZ4_decompress_fast);
EXPORT_SYMBOL(LZ4_setStreamDecode);
EXPORT_SYMBOL(LZ4_decompress_safe_continue);
EXPORT_SYMBOL(LZ4_decompress_fast_continue);
EXPORT_SYMBOL(LZ4_decompress_safe_usingDict);
EXPORT_SYMBOL(LZ4_decompress_safe_partial_usingDict);
EXPORT_SYMBOL(LZ4_decompress_fast_usingDict);

MODULE_LICENSE("Dual BSD/GPL");
MODULE_DESCRIPTION("LZ4 decompressor");
#endif
