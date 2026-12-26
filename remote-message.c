/* SPDX-License-Identifier: GPL-2.0-only */
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "remote-message.h"
#include "remote.h"

size_t usteer_message_payload_limit(unsigned int mtu, bool ipv6)
{
	unsigned int overhead = ipv6 ? 48 : 28;

	if (mtu <= overhead)
		return 0;

	return mtu - overhead < USTEER_REMOTE_MAX_PAYLOAD ?
		mtu - overhead : USTEER_REMOTE_MAX_PAYLOAD;
}

/* The input is a locally constructed message, not an untrusted receive buffer. */
static struct blob_attr *message_field(struct blob_attr *data, unsigned int id)
{
	struct blob_attr *cur;
	int rem;

	blob_for_each_attr(cur, data, rem)
		if (blob_id(cur) == id)
			return cur;

	return NULL;
}

static size_t metadata_size(struct blob_attr *data, unsigned int skip)
{
	struct blob_attr *cur;
	size_t len = sizeof(*data);
	int rem;

	blob_for_each_attr(cur, data, rem)
		if (blob_id(cur) != skip)
			len += blob_pad_len(cur);

	return len;
}

static size_t copy_metadata(char *out, struct blob_attr *data, unsigned int skip)
{
	struct blob_attr *cur;
	size_t len = sizeof(*data);
	int rem;

	memcpy(out, data, sizeof(*data));
	blob_for_each_attr(cur, data, rem) {
		if (blob_id(cur) == skip)
			continue;
		memcpy(out + len, cur, blob_pad_len(cur));
		len += blob_pad_len(cur);
	}

	return len;
}

/*
 * Finish a chunk and hand it to the emitter.
 *
 * With a measure callback the chunk is sized by what it will occupy once
 * encoded, not by its plain length; a chunk that would exceed `limit` sets
 * *overflow instead of being sent, so the caller can repack with a smaller
 * budget rather than letting the datagram fragment. With dry set nothing is
 * emitted at all, which verifies a packing before it is committed.
 */
static int chunk_emit(char *out, size_t len, size_t nodes, size_t limit,
		      usteer_message_emit emit,
		      usteer_message_measure measure, void *priv,
		      bool dry, bool *overflow)
{
	blob_set_raw_len((struct blob_attr *)out, len);
	blob_set_raw_len((struct blob_attr *)(out + nodes), len - nodes);

	if (measure && measure((struct blob_attr *)out, len) > limit) {
		*overflow = true;
		return 0;
	}

	if (dry)
		return 0;

	return emit((struct blob_attr *)out, priv);
}

static void finish_node(char *out, size_t len, size_t node, size_t stations)
{
	blob_set_raw_len((struct blob_attr *)(out + node), len - node);
	blob_set_raw_len((struct blob_attr *)(out + stations), len - stations);
}

/* Check all indivisible records before emitting any part of this node. */
static bool node_can_split(struct blob_attr *node, struct blob_attr *stations, size_t room)
{
	size_t overhead = metadata_size(node, APMSG_NODE_STATIONS) + sizeof(*stations);
	struct blob_attr *sta;
	int rem;

	if (overhead > room)
		return false;

	blob_for_each_attr(sta, stations, rem)
		if (blob_pad_len(sta) > room - overhead)
			return false;

	return true;
}

/*
 * Pack the update into chunks of at most `budget` plain bytes. Each chunk is
 * checked against `limit` once encoded, and with dry set nothing is sent.
 * Returns the number of skipped oversized nodes through skipped, or a negative
 * error: -EMSGSIZE when nothing could be sent, -EINVAL on a malformed input,
 * and whatever the emit callback returned.
 */
static int split_pass(struct blob_attr *data, size_t budget, size_t limit,
		      usteer_message_emit emit,
		      usteer_message_measure measure, void *priv,
		      bool dry, bool *overflow, int *skipped_out)
{
	struct blob_attr *nodes, *node, *stations, *sta;
	size_t top_len, overhead, nodes_off, sta_off, len;
	int rem, sta_rem, ret = -EMSGSIZE, skipped = 0;
	char *out;

	*skipped_out = 0;

	nodes = message_field(data, APMSG_NODES);
	if (!nodes)
		return -EINVAL;

	top_len = metadata_size(data, APMSG_NODES) + sizeof(*nodes);
	if (top_len > budget)
		return -EMSGSIZE;

	out = malloc(budget);
	if (!out)
		return -ENOMEM;

	nodes_off = copy_metadata(out, data, APMSG_NODES);
	memcpy(out + nodes_off, nodes, sizeof(*nodes));
	len = top_len;
	blob_for_each_attr(node, nodes, rem) {
		stations = message_field(node, APMSG_NODE_STATIONS);
		if (!stations) {
			ret = -EINVAL;
			goto out;
		}
		if (blob_pad_len(node) > budget - top_len &&
		    !node_can_split(node, stations, budget - top_len)) {
			skipped++;
			continue;
		}

		/* Keep whole nodes together whenever possible. */
		if (len > top_len && blob_pad_len(node) > budget - len) {
			ret = chunk_emit(out, len, nodes_off, limit, emit,
					 measure, priv, dry, overflow);
			if (ret || *overflow)
				goto out;
			len = top_len;
		}
		if (blob_pad_len(node) <= budget - len) {
			memcpy(out + len, node, blob_pad_len(node));
			len += blob_pad_len(node);
			continue;
		}

		/* Split only at station boundaries. Keep the final batch open. */
		sta_off = top_len + copy_metadata(out + top_len, node, APMSG_NODE_STATIONS);
		memcpy(out + sta_off, stations, sizeof(*stations));
		overhead = sta_off + sizeof(*stations);
		len = overhead;

		blob_for_each_attr(sta, stations, sta_rem) {
			if (blob_pad_len(sta) > budget - len) {
				finish_node(out, len, top_len, sta_off);
				ret = chunk_emit(out, len, nodes_off, limit, emit,
						 measure, priv, dry, overflow);
				if (ret || *overflow)
					goto out;
				len = overhead;
			}
			memcpy(out + len, sta, blob_pad_len(sta));
			len += blob_pad_len(sta);
		}
		finish_node(out, len, top_len, sta_off);
	}
	if (len > top_len)
		ret = chunk_emit(out, len, nodes_off, limit, emit, measure,
				 priv, dry, overflow);
out:
	free(out);
	if (ret || *overflow)
		return ret;

	*skipped_out = skipped;
	return 0;
}

int usteer_message_send(struct blob_attr *data, size_t limit,
			usteer_message_emit emit,
			usteer_message_measure measure, void *priv)
{
	size_t blob_len = blob_pad_len(data);
	size_t budget = limit;
	bool overflow = false;
	int ret, attempt, skipped = 0;

	if (blob_len <= limit)
		return emit(data, priv);

	/*
	 * Without an encoding to account for there is nothing to measure and
	 * the packing is exactly what it always was.
	 */
	if (!measure) {
		ret = split_pass(data, limit, limit, emit, NULL, priv, false,
				 &overflow, &skipped);
		return ret ? ret : skipped;
	}

	/*
	 * With one, packing to the plain limit wastes most of every datagram:
	 * a chunk cut at the plain limit shrinks to a fraction of it once
	 * encoded. Size the chunks by the ratio the whole update achieves, so
	 * that a chunk fills the wire limit instead of a third of it.
	 */
	{
		size_t wire = measure(data, blob_len);

		if (wire <= limit)
			return emit(data, priv);

		if (wire < blob_len) {
			budget = (size_t)((unsigned long long)limit * blob_len / wire);
			if (budget < limit)
				budget = limit;
			if (budget > blob_len)
				budget = blob_len;
		}
	}

	/*
	 * The ratio is not uniform, so the packing is verified before anything
	 * is sent: a dry pass measures every chunk, and if one is still over the
	 * limit the budget shrinks and the pass repeats. Emitting only once a
	 * full pass fits is what keeps a retry from duplicating a chunk.
	 */
	for (attempt = 0; attempt < 5; attempt++) {
		overflow = false;
		ret = split_pass(data, budget, limit, emit, measure, priv,
				 true, &overflow, &skipped);
		if (ret)
			return ret;
		if (!overflow || budget <= limit)
			break;

		budget = budget * 3 / 4;
		if (budget < limit)
			budget = limit;
	}

	/*
	 * The dry pass has to be known to fit before anything is emitted: if
	 * the attempts ran out with an overflow still reported, the remaining
	 * budget is unverified and the send below would put chunks over the
	 * limit, which is exactly the fragmentation this file exists to avoid.
	 *
	 * A measure callback says what the encoder will do to a chunk. If no
	 * budget it can name fits, the encoding is not helping this update, so
	 * drop the callback and pack plainly: chunks are then cut at the limit
	 * itself, which always fits, and the emitter still passes a chunk
	 * through unencoded whenever encoding would not shrink it. Falling back
	 * loses the size win but never the update.
	 */
	if (overflow) {
		budget = limit;
		measure = NULL;
		overflow = false;
	}

	ret = split_pass(data, budget, limit, emit, measure, priv, false,
			 &overflow, &skipped);
	if (ret)
		return ret;
	if (overflow)
		return -EMSGSIZE;

	return skipped;
}
