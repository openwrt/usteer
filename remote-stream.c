/*
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License.
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <libubox/blobmsg.h>
#include <libubox/uloop.h>

#include "usteer.h"
#include "remote-stream.h"
#include "compress.h"

static const uint8_t stream_marker[4] = { 0x01, 0xff, 0xff, 0xff };

static uint16_t stream_seq;

struct stream_set {
	bool used;
	char addr[64];
	int ifindex;
	uint16_t seq;
	uint16_t total;
	uint8_t cnt;
	uint64_t stamp;
	uint32_t have;			/* bitmap, 32 pieces */
	uint8_t **piece;
	size_t *piece_len;
	size_t received;
};

static struct stream_set sets[USTEER_STREAM_MAX_SETS];

static void set_clear(struct stream_set *s)
{
	unsigned int i;

	if (s->piece) {
		for (i = 0; i < s->cnt; i++)
			free(s->piece[i]);
		free(s->piece);
	}
	free(s->piece_len);
	memset(s, 0, sizeof(*s));
}

static uint16_t get_be16(const uint8_t *p)
{
	return ((uint16_t)p[0] << 8) | p[1];
}

static void put_be16(uint8_t *p, uint16_t v)
{
	p[0] = v >> 8;
	p[1] = v & 0xff;
}

static const char *chunking_names[__CHUNKING_MAX] = {
	[CHUNKING_OFF] = "off",
	[CHUNKING_BLOB] = "blob",
	[CHUNKING_STREAM] = "stream",
};

const char *usteer_chunking_name(enum remote_chunking mode)
{
	if (mode >= __CHUNKING_MAX)
		return "unknown";

	return chunking_names[mode];
}

bool usteer_stream_is_piece(const void *buf, size_t len)
{
	if (len < USTEER_STREAM_HDR)
		return false;

	return !memcmp(buf, stream_marker, sizeof(stream_marker));
}

int usteer_stream_send(const void *data, size_t len, size_t limit,
		       int (*emit)(const void *data, size_t len, void *priv),
		       void *priv)
{
	size_t body;
	uint16_t seq;
	unsigned int i, cnt;
	int ret;

	if (limit <= USTEER_STREAM_HDR)
		return -EINVAL;

	/* total is carried in two bytes; a stream that large is not sliceable. */
	if (len > USTEER_STREAM_TOTAL_MAX)
		return -EMSGSIZE;

	body = limit - USTEER_STREAM_HDR;
	cnt = (len + body - 1) / body;
	if (cnt > USTEER_STREAM_PIECES_MAX)
		return -EMSGSIZE;

	seq = stream_seq++;
	for (i = 0; i < cnt; i++) {
		size_t off = i * body;
		size_t plen = len - off > body ? body : len - off;
		uint8_t *out;

		out = malloc(USTEER_STREAM_HDR + plen);
		if (!out)
			return -ENOMEM;

		memcpy(out, stream_marker, sizeof(stream_marker));
		put_be16(out + 4, seq);
		out[6] = i;
		out[7] = cnt;
		put_be16(out + 8, len);
		memcpy(out + USTEER_STREAM_HDR, (const char *)data + off, plen);

		ret = emit(out, USTEER_STREAM_HDR + plen, priv);
		free(out);
		if (ret)
			return ret;
	}

	return cnt;
}

static struct stream_set *set_find(const char *addr, int ifindex, uint16_t seq)
{
	struct stream_set *s;
	unsigned int i;

	for (i = 0; i < USTEER_STREAM_MAX_SETS; i++) {
		s = &sets[i];
		if (!s->used)
			continue;
		/*
		 * Expiry is checked here, not only in the collector: the
		 * collector runs on the update timer, so a set could otherwise
		 * outlive its TTL by a full interval and swallow pieces of a
		 * newer stream that reuses the same sequence number.
		 */
		if (current_time - s->stamp >= USTEER_STREAM_TTL_MS) {
			set_clear(s);
			continue;
		}
		if (s->seq != seq)
			continue;
		if (s->ifindex != ifindex)
			continue;
		if (strcmp(s->addr, addr))
			continue;

		return s;
	}

	return NULL;
}

static struct stream_set *set_new(const char *addr, int ifindex, uint16_t seq,
				  uint8_t cnt, uint16_t total)
{
	struct stream_set *s = NULL;
	unsigned int i;

	for (i = 0; i < USTEER_STREAM_MAX_SETS; i++) {
		if (!sets[i].used) {
			s = &sets[i];
			break;
		}
	}

	if (!s) {
		/* Reclaim the oldest set rather than drop the newest update. */
		s = &sets[0];
		for (i = 1; i < USTEER_STREAM_MAX_SETS; i++)
			if (sets[i].stamp < s->stamp)
				s = &sets[i];
		set_clear(s);
	}

	s->piece = calloc(cnt, sizeof(*s->piece));
	s->piece_len = calloc(cnt, sizeof(*s->piece_len));
	if (!s->piece || !s->piece_len) {
		set_clear(s);
		return NULL;
	}

	s->used = true;
	snprintf(s->addr, sizeof(s->addr), "%s", addr);
	s->ifindex = ifindex;
	s->seq = seq;
	s->cnt = cnt;
	s->total = total;
	s->stamp = current_time;
	s->have = 0;
	s->received = 0;

	return s;
}

int usteer_stream_input(const char *addr, int ifindex, const void *buf,
			 size_t len,
			 usteer_stream_deliver deliver, void *priv)
{
	const uint8_t *p = buf;
	struct stream_set *s;
	uint16_t seq, total;
	uint8_t idx, cnt;
	char *joined;
	size_t off;
	unsigned int i;

	if (!usteer_stream_is_piece(buf, len))
		return -EBADMSG;

	seq = get_be16(p + 4);
	idx = p[6];
	cnt = p[7];
	total = get_be16(p + 8);

	/*
	 * Reject anything that cannot describe a real update before allocating.
	 * The piece count is bounded by the bitmap: a set with more pieces than
	 * bits can never be recognised as complete, and shifting by an index
	 * past the last bit is undefined behaviour.
	 */
	if (!cnt || !total || idx >= cnt || cnt > USTEER_STREAM_PIECES_MAX)
		return -EBADMSG;
	if (len - USTEER_STREAM_HDR > total)
		return -EBADMSG;

	s = set_find(addr, ifindex, seq);
	if (!s) {
		s = set_new(addr, ifindex, seq, cnt, total);
		if (!s)
			return -ENOMEM;
	} else if (s->cnt != cnt || s->total != total) {
		/*
		 * Same seq but a different geometry: the peer restarted its
		 * counter while we still hold the old set.
		 */
		set_clear(s);
		s = set_new(addr, ifindex, seq, cnt, total);
		if (!s)
			return -ENOMEM;
	}

	if (s->piece[idx])
		return 0;		/* broadcast duplicate */

	s->piece[idx] = malloc(len - USTEER_STREAM_HDR);
	if (!s->piece[idx])
		return -ENOMEM;
	memcpy(s->piece[idx], p + USTEER_STREAM_HDR, len - USTEER_STREAM_HDR);
	s->piece_len[idx] = len - USTEER_STREAM_HDR;
	s->have |= 1u << idx;
	s->received += s->piece_len[idx];
	if (s->received > total) {
		MSG(DEBUG, "Stream pieces from %s exceed the declared total\n", addr);
		set_clear(s);
		return -EBADMSG;
	}

	off = 0;
	for (i = 0; i < cnt; i++) {
		if (!(s->have & (1u << i)))
			return 0;	/* still waiting */
		if (!s->piece[i])
			return 0;
		off += s->piece_len[i];
	}

	if (off != total) {
		MSG(DEBUG, "Stream piece set from %s has %zu bytes, header said %u\n",
		    addr, off, total);
		set_clear(s);
		return -EBADMSG;
	}

	joined = malloc(total);
	if (!joined) {
		set_clear(s);
		return -ENOMEM;
	}

	off = 0;
	for (i = 0; i < cnt; i++) {
		memcpy(joined + off, s->piece[i], s->piece_len[i]);
		off += s->piece_len[i];
	}

	set_clear(s);

	MSG(DEBUG, "Reassembled %u pieces from %s: %zu bytes\n", cnt, addr, off);
	deliver(joined, off, priv);
	free(joined);

	return 1;
}

void usteer_stream_gc(void)
{
	struct stream_set *s;
	unsigned int i;

	for (i = 0; i < USTEER_STREAM_MAX_SETS; i++) {
		s = &sets[i];
		if (!s->used)
			continue;
		if (current_time - s->stamp < USTEER_STREAM_TTL_MS)
			continue;

		MSG(DEBUG, "Dropping incomplete update from %s (%u of %u pieces)\n",
		    s->addr, __builtin_popcount(s->have), s->cnt);
		set_clear(s);
	}
}

void config_set_remote_chunking(struct blob_attr *data)
{
	const char *val = data ? blobmsg_get_string(data) : NULL;
	enum remote_chunking mode;

	/*
	 * An unset option arrives as no attribute at all, not as an empty
	 * string: the init script only forwards what uci has, and the option
	 * ships commented out. Reading the attribute unconditionally used to
	 * hand strcmp() a NULL pointer and kill the daemon on the first ubus
	 * set_config, so treat "absent" the same as "off".
	 */
	if (!val || !strlen(val) || !strcmp(val, "off"))
		mode = CHUNKING_OFF;
	else if (!strcmp(val, "blob"))
		mode = CHUNKING_BLOB;
	else if (!strcmp(val, "stream"))
		mode = CHUNKING_STREAM;
	else {
		MSG(FATAL, "remote_chunking: unknown value '%s' "
		    "(expected off, blob or stream)\n", val);
		return;
	}

	config.remote_chunking = mode;
	MSG(INFO, "remote_chunking: %s\n", usteer_chunking_name(mode));
}

void config_get_remote_chunking(struct blob_buf *buf)
{
	blobmsg_add_string(buf, "remote_chunking",
			   usteer_chunking_name(config.remote_chunking));
}
