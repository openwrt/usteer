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

/*
 * Optional compression of the inter-AP update message.
 *
 * The update blob is broadcast once per second and is highly repetitive:
 * interface names, SSIDs, BSSIDs and the neighbour report repeat almost
 * verbatim between messages. Compressing it cuts the wire size to roughly
 * a third and, more importantly, keeps the datagram inside a single
 * Ethernet frame instead of being IP-fragmented into two.
 *
 * Libraries are resolved with dlopen() so that the usteer package keeps
 * its current dependency set. Codec availability is therefore a runtime
 * property, not a build one: the same binary works on an AP with libzstd
 * installed and on one without it.
 */

#include <dlfcn.h>
#include <string.h>
#include <stdint.h>
#include <stdio.h>

#include <libubox/blobmsg.h>

#include "usteer.h"
#include "compress.h"

/* ---------------------------------------------------------------- zlib */


#define Z_OK		0
#define Z_BUF_ERROR	(-5)
#define Z_DEFAULT_COMPRESSION (-1)
#define Z_BEST_SPEED	1

typedef int (*fn_compress2)(unsigned char *dest, unsigned long *destLen,
			    const unsigned char *source, unsigned long sourceLen,
			    int level);
typedef int (*fn_uncompress)(unsigned char *dest, unsigned long *destLen,
			     const unsigned char *source, unsigned long sourceLen);
typedef unsigned long (*fn_compressBound)(unsigned long sourceLen);

static fn_compress2 z_compress2;
static fn_uncompress z_uncompress;
static fn_compressBound z_compressBound;

/* ---------------------------------------------------------------- zstd */

#define ZSTD_CONTENTSIZE_ERROR   ((unsigned long long)-2ULL)
#define ZSTD_CONTENTSIZE_UNKNOWN ((unsigned long long)-1ULL)
/*
 * zstd frame magic, as the byte sequence that appears on the wire. It is
 * compared as bytes rather than as a uint32_t: the wire order is fixed while
 * a word read would be interpreted in host byte order, which silently failed
 * on big-endian targets (ath79). Not named ZSTD_MAGICNUMBER to avoid clashing
 * with <zstd.h> if a build ever includes it.
 */
static const uint8_t ZSTD_FRAME_MAGIC[4] = {0x28, 0xb5, 0x2f, 0xfd};

typedef size_t (*fn_ZSTD_compress)(void *dst, size_t dstCapacity,
				   const void *src, size_t srcSize, int level);
typedef size_t (*fn_ZSTD_decompress)(void *dst, size_t dstCapacity,
				     const void *src, size_t compressedSize);
typedef unsigned long long (*fn_ZSTD_getFrameContentSize)(const void *src,
							  size_t srcSize);
typedef size_t (*fn_ZSTD_compressBound)(size_t srcSize);
typedef unsigned (*fn_ZSTD_isError)(size_t code);
typedef const char *(*fn_ZSTD_getErrorName)(size_t code);

static fn_ZSTD_compress zstd_compress;
static fn_ZSTD_decompress zstd_decompress;
static fn_ZSTD_getFrameContentSize zstd_getFrameContentSize;
static fn_ZSTD_compressBound zstd_compressBound;
static fn_ZSTD_isError zstd_isError;
static fn_ZSTD_getErrorName zstd_getErrorName;

/* ------------------------------------------------------------ globals */

static bool zlib_ok;
static bool zstd_ok;
static char missing_hint[256];
static bool initialised;

static const char *const codec_names[__COMPRESS_MAX] = {
	[COMPRESS_NONE] = "none",
	[COMPRESS_ZLIB] = "zlib",
	[COMPRESS_ZSTD] = "zstd",
};

const char *compress_codec_name(enum compress_codec codec)
{
	if (codec < 0 || codec >= __COMPRESS_MAX)
		return "unknown";

	return codec_names[codec];
}

static void append_hint(const char *fmt, const char *arg)
{
	size_t len = strlen(missing_hint);

	if (len >= sizeof(missing_hint) - 2)
		return;

	if (len)
		missing_hint[len++] = ',';
	missing_hint[len++] = ' ';

	snprintf(missing_hint + len, sizeof(missing_hint) - len, fmt, arg);
}

const char *compress_missing_hint(void)
{
	return missing_hint;
}

void compress_init(void)
{
	void *h;

	if (initialised)
		return;
	initialised = true;
	missing_hint[0] = '\0';

	h = dlopen("libz.so.1", RTLD_LAZY);
	if (h) {
		z_compress2 = (fn_compress2)dlsym(h, "compress2");
		z_uncompress = (fn_uncompress)dlsym(h, "uncompress");
		z_compressBound = (fn_compressBound)dlsym(h, "compressBound");
		zlib_ok = z_compress2 && z_uncompress && z_compressBound;
	}
	if (!zlib_ok)
		append_hint("zlib (install package '%s')", "zlib");

	h = dlopen("libzstd.so.1", RTLD_LAZY);
	if (h) {
		zstd_compress = (fn_ZSTD_compress)dlsym(h, "ZSTD_compress");
		zstd_decompress = (fn_ZSTD_decompress)dlsym(h, "ZSTD_decompress");
		zstd_getFrameContentSize =
			(fn_ZSTD_getFrameContentSize)dlsym(h, "ZSTD_getFrameContentSize");
		zstd_compressBound =
			(fn_ZSTD_compressBound)dlsym(h, "ZSTD_compressBound");
		zstd_isError = (fn_ZSTD_isError)dlsym(h, "ZSTD_isError");
		zstd_getErrorName =
			(fn_ZSTD_getErrorName)dlsym(h, "ZSTD_getErrorName");
		zstd_ok = zstd_compress && zstd_decompress &&
			  zstd_getFrameContentSize && zstd_compressBound &&
			  zstd_isError;
	}
	if (!zstd_ok)
		append_hint("zstd (install package '%s')", "libzstd");
}

bool compress_codec_available(enum compress_codec codec)
{
	compress_init();

	switch (codec) {
	case COMPRESS_NONE:
		return true;
	case COMPRESS_ZLIB:
		return zlib_ok;
	case COMPRESS_ZSTD:
		return zstd_ok;
	default:
		return false;
	}
}

/*
 * A compressed stream is recognised by its own framing, so no extra
 * header byte is needed on the wire. Unpatched peers reject such a
 * datagram anyway: blob_pad_len() of the first four bytes will not match
 * the UDP length, and the packet is dropped before any parsing happens.
 */
enum compress_codec compress_detect(const void *data, size_t len)
{
	const uint8_t *p = data;

	compress_init();

	if (len >= 4 && zstd_ok &&
	    !memcmp(p, ZSTD_FRAME_MAGIC, sizeof(ZSTD_FRAME_MAGIC)))
		return COMPRESS_ZSTD;

	/* zlib header: CM == 8 (deflate) and the FCHECK bits validate. */
	if (len >= 2) {
		unsigned cmf = p[0];
		unsigned flg = p[1];

		if ((cmf & 0x0f) == 8 && ((cmf << 8) | flg) % 31 == 0 && zlib_ok)
			return COMPRESS_ZLIB;
	}

	return COMPRESS_NONE;
}

size_t compress_bound(enum compress_codec codec, size_t in_len)
{
	compress_init();

	switch (codec) {
	case COMPRESS_ZLIB:
		if (zlib_ok)
			return z_compressBound(in_len);
		break;
	case COMPRESS_ZSTD:
		if (zstd_ok)
			return zstd_compressBound(in_len);
		break;
	default:
		break;
	}

	return in_len;
}

int compress_encode(enum compress_codec codec, const void *in, size_t in_len,
		    void *out, size_t out_size)
{
	compress_init();

	switch (codec) {
	case COMPRESS_ZLIB: {
		unsigned long dest_len = out_size;
		int ret;

		if (!zlib_ok)
			return -1;

		ret = z_compress2(out, &dest_len, in, in_len, Z_BEST_SPEED);
		if (ret != Z_OK)
			return -1;

		return (int)dest_len;
	}
	case COMPRESS_ZSTD: {
		size_t ret;

		if (!zstd_ok)
			return -1;

		ret = zstd_compress(out, out_size, in, in_len, 1);
		if (zstd_isError(ret))
			return -1;

		return (int)ret;
	}
	default:
		return -1;
	}
}

int compress_decode(enum compress_codec codec, const void *in, size_t in_len,
		    void *out, size_t out_size)
{
	compress_init();

	switch (codec) {
	case COMPRESS_ZLIB: {
		unsigned long dest_len = out_size;
		int ret;

		if (!zlib_ok)
			return -1;

		ret = z_uncompress(out, &dest_len, in, in_len);
		if (ret != Z_OK)
			return -1;

		return (int)dest_len;
	}
	case COMPRESS_ZSTD: {
		unsigned long long content_size;
		size_t ret;

		if (!zstd_ok)
			return -1;

		content_size = zstd_getFrameContentSize(in, in_len);
		if (content_size == ZSTD_CONTENTSIZE_ERROR ||
		    content_size == ZSTD_CONTENTSIZE_UNKNOWN)
			return -1;
		if (content_size > out_size)
			return -1;

		ret = zstd_decompress(out, out_size, in, in_len);
		if (zstd_isError(ret))
			return -1;

		return (int)ret;
	}
	default:
		return -1;
	}
}

/* ------------------------------------------------------ config hooks */

/*
 * Accepted values: none, zlib, zstd, auto. "auto" picks the best codec
 * whose library actually loaded at runtime.
 *
 * "auto" is only safe on a fleet where every AP has the same set of codec
 * libraries installed: a receiver without the matching library sees a
 * payload it cannot decode and drops the update silently. The startup
 * warning below says which codec this node settled on, so a mixed fleet
 * can be spotted from the logs instead of showing up as lost updates.
 */
void config_set_remote_compression(struct blob_attr *data)
{
	const char *name = data ? blobmsg_get_string(data) : NULL;
	enum compress_codec codec;

	compress_init();

	if (!name || !strlen(name) || !strcmp(name, "none"))
		codec = COMPRESS_NONE;
	else if (!strcmp(name, "zlib"))
		codec = COMPRESS_ZLIB;
	else if (!strcmp(name, "zstd"))
		codec = COMPRESS_ZSTD;
	else if (!strcmp(name, "auto")) {
		if (compress_codec_available(COMPRESS_ZSTD))
			codec = COMPRESS_ZSTD;
		else if (compress_codec_available(COMPRESS_ZLIB))
			codec = COMPRESS_ZLIB;
		else
			codec = COMPRESS_NONE;

		MSG(INFO, "remote_compression=auto resolved to %s on this node; "
		    "every peer must be able to decode it, or its updates will "
		    "be dropped\n", compress_codec_name(codec));
	} else {
		MSG(FATAL, "remote_compression: unknown value '%s' "
		    "(expected none|zlib|zstd|auto)\n", name);
		return;
	}

	if (codec != COMPRESS_NONE && !compress_codec_available(codec)) {
		MSG(FATAL, "remote_compression: '%s' requested but not available: %s\n",
		    compress_codec_name(codec), compress_missing_hint());
		return;
	}

	config.remote_compression = codec;

	MSG(INFO, "remote_compression: %s\n", compress_codec_name(codec));
}

void config_get_remote_compression(struct blob_buf *buf)
{
	compress_init();

	blobmsg_add_string(buf, "remote_compression",
			   compress_codec_name(config.remote_compression));

	if (missing_hint[0])
		blobmsg_add_string(buf, "remote_compression_unavailable",
				   missing_hint);
}
