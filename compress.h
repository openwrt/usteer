/*
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 */

#ifndef __USTEER_COMPRESS_H
#define __USTEER_COMPRESS_H

#include <stdbool.h>
#include <stddef.h>

/*
 * Codec identifiers. COMPRESS_NONE is the wire format used by unpatched
 * usteer: a raw libubox blob. The others wrap the same blob.
 */
enum compress_codec {
	COMPRESS_NONE = 0,
	COMPRESS_ZLIB,
	COMPRESS_ZSTD,
	__COMPRESS_MAX
};

/*
 * Codecs are resolved at runtime with dlopen(), so the usteer package
 * itself carries no dependency on libz/libzstd. A build without either
 * library simply reports the codec as unavailable.
 */
void compress_init(void);

bool compress_codec_available(enum compress_codec codec);
const char *compress_codec_name(enum compress_codec codec);

/*
 * Human readable list of codecs that failed to load, with the package
 * name the user needs to install. Empty string when everything loaded.
 */
const char *compress_missing_hint(void);

/*
 * Detect the wire format from the leading bytes. Returns COMPRESS_NONE
 * for anything that is not a recognised compressed stream, which is
 * exactly the legacy blob case.
 */
enum compress_codec compress_detect(const void *data, size_t len);

/*
 * Compress `in` into `out`. Returns the compressed length, or -1 on
 * error. `out_size` must be at least compress_bound(in_len).
 */
int compress_encode(enum compress_codec codec, const void *in, size_t in_len,
		    void *out, size_t out_size);

/*
 * Decompress `in` into `out`. Returns the decompressed length, or -1 on
 * error. Never writes more than `out_size` bytes.
 */
int compress_decode(enum compress_codec codec, const void *in, size_t in_len,
		    void *out, size_t out_size);

/* Worst case output size for compress_encode(). */
size_t compress_bound(enum compress_codec codec, size_t in_len);

#endif
