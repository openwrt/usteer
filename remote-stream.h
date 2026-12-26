/*
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License.
 */

#ifndef __USTEER_REMOTE_STREAM_H
#define __USTEER_REMOTE_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <libubox/blobmsg.h>

/*
 * How an update that does not fit one datagram is handled.
 *
 * CHUNKING_BLOB splits the raw blob on station boundaries. Every piece is a
 * complete message of the legacy format, so peers without any support for
 * this option still understand it, but the host and node metadata are
 * repeated in every piece and the wire volume grows.
 *
 * CHUNKING_OFF sends the update as one datagram, as usteer did before the
 * message splitter existed: it may be IP-fragmented, and losing a single
 * fragment loses the whole update.
 *
 * CHUNKING_STREAM compresses the whole blob and splits the compressed stream.
 * The metadata appears once, so a piece costs only its framing, at the price
 * of a reassembly table on the receiving side and incompatibility with peers
 * that do not support it.
 *
 * CHUNKING_BLOB is the default, because it keeps updates within the MTU.
 */
enum remote_chunking {
	CHUNKING_BLOB = 0,
	CHUNKING_OFF,
	CHUNKING_STREAM,
	__CHUNKING_MAX
};

/*
 * Framing of one streamed piece. The first four bytes are chosen so that they
 * can never be mistaken for a legacy blob: libubox reads them as a big-endian
 * length, so 0x01FFFFFF declares a blob of about 16 MB, which blob_pad_len()
 * can never match against a UDP datagram. A peer without stream support
 * therefore drops the datagram silently in its existing length check.
 *
 *	0..3	marker 01 ff ff ff (byte 0 carries the framing version)
 *	4..5	seq, big endian, distinguishes updates from one peer
 *	6	idx, zero based
 *	7	cnt, total number of pieces
 *	8..9	total, big endian, length of the compressed stream
 */
#define USTEER_STREAM_HDR		10
#define USTEER_STREAM_TOTAL_MAX		0xffff
/* A whole stream fits in 64 pieces at the smallest payload limit. */
#define USTEER_STREAM_PIECES_MAX	64

/*
 * How long an incomplete set is kept. This bounds the memory a lost piece can
 * hold; it does not describe how old a datagram may be, because pieces of one
 * update arrive within microseconds and the update is re-sent every
 * remote_update_interval anyway.
 */
#define USTEER_STREAM_TTL_MS		500

#define USTEER_STREAM_MAX_SETS		32

typedef void (*usteer_stream_deliver)(const void *data, size_t len, void *priv);

/* True when the datagram carries our framing rather than a blob. */
bool usteer_stream_is_piece(const void *buf, size_t len);

/*
 * Emit one update as pieces. Returns the number of pieces sent, or a negative
 * errno. The caller supplies the emit callback and, through it, the transport.
 */
int usteer_stream_send(const void *data, size_t len, size_t limit,
		       int (*emit)(const void *data, size_t len, void *priv),
		       void *priv);

/*
 * Feed one received datagram. Returns 1 when the set was completed and handed
 * to deliver(), 0 when the piece was stored, and a negative errno when the
 * datagram was rejected.
 */
int usteer_stream_input(const char *addr, int ifindex, const void *buf,
			size_t len,
			usteer_stream_deliver deliver, void *priv);

/* Drop sets that will never complete. */
void usteer_stream_gc(void);

const char *usteer_chunking_name(enum remote_chunking mode);

void config_set_remote_chunking(struct blob_attr *data);
void config_get_remote_chunking(struct blob_buf *buf);

#endif
