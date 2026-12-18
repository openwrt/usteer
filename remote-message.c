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

static void chunk_finalize(char *out, size_t len, size_t nodes, size_t node,
			   size_t stations)
{
	blob_set_raw_len((struct blob_attr *)out, len);
	blob_set_raw_len((struct blob_attr *)(out + nodes), len - nodes);
	blob_set_raw_len((struct blob_attr *)(out + node), len - node);
	blob_set_raw_len((struct blob_attr *)(out + stations), len - stations);
}

/*
 * Finish a chunk and hand it over. When the caller can report the encoded
 * size, a chunk that still does not fit the wire limit is reported through
 * *overflow instead of being sent: the caller then repacks with a smaller
 * budget rather than letting the datagram fragment.
 */
static int chunk_emit(char *out, size_t len, size_t nodes, size_t node,
		      size_t stations, size_t limit,
		      usteer_message_emit emit,
		      usteer_message_measure measure, void *priv,
		      bool dry, bool *overflow)
{
	chunk_finalize(out, len, nodes, node, stations);

	if (measure && measure((struct blob_attr *)out, len) > limit) {
		*overflow = true;
		return 0;
	}

	if (dry)
		return 0;

	return emit((struct blob_attr *)out, priv);
}

/*
 * Pack the update into chunks of at most `budget` plain bytes. `limit` is the
 * encoded size a chunk must not exceed. With dry set nothing is sent, which
 * lets the caller measure the packing before committing to it.
 */
static int split_pass(struct blob_attr *data, size_t budget, size_t limit,
		      usteer_message_emit emit,
		      usteer_message_measure measure, void *priv,
		      bool dry, bool *overflow)
{
	struct blob_attr *nodes, *node, *stations, *sta;
	size_t top_len, node_len, overhead, nodes_off, node_off, sta_off, len;
	int rem, sta_rem, ret = 0;
	char *out;

	nodes = message_field(data, APMSG_NODES);
	if (!nodes)
		return -EINVAL;

	top_len = metadata_size(data, APMSG_NODES) + sizeof(*nodes);
	if (top_len > budget)
		return -EMSGSIZE;

	/* Validate the entire update before emitting any part of it. Metadata and
	 * individual station records are indivisible in the existing protocol.
	 * Never silently truncate them or fall back to IP fragmentation.
	 */
	blob_for_each_attr(node, nodes, rem) {
		stations = message_field(node, APMSG_NODE_STATIONS);
		if (!stations)
			return -EINVAL;

		node_len = metadata_size(node, APMSG_NODE_STATIONS) + sizeof(*stations);
		if (node_len > budget - top_len)
			return -EMSGSIZE;

		overhead = top_len + node_len;
		blob_for_each_attr(sta, stations, sta_rem)
			if (blob_pad_len(sta) > budget - overhead)
				return -EMSGSIZE;
	}

	out = malloc(budget);
	if (!out)
		return -ENOMEM;

	nodes_off = copy_metadata(out, data, APMSG_NODES);
	memcpy(out + nodes_off, nodes, sizeof(*nodes));
	node_off = nodes_off + sizeof(*nodes);
	blob_for_each_attr(node, nodes, rem) {
		stations = message_field(node, APMSG_NODE_STATIONS);
		sta_off = node_off + copy_metadata(out + node_off, node, APMSG_NODE_STATIONS);
		memcpy(out + sta_off, stations, sizeof(*stations));
		overhead = sta_off + sizeof(*stations);
		len = overhead;

		blob_for_each_attr(sta, stations, sta_rem) {
			if (blob_pad_len(sta) > budget - len) {
				ret = chunk_emit(out, len, nodes_off, node_off, sta_off,
						 limit, emit, measure, priv, dry, overflow);
				if (ret || *overflow)
					goto out;
				len = overhead;
			}
			memcpy(out + len, sta, blob_pad_len(sta));
			len += blob_pad_len(sta);
		}
		ret = chunk_emit(out, len, nodes_off, node_off, sta_off,
				 limit, emit, measure, priv, dry, overflow);
		if (ret || *overflow)
			goto out;
	}
out:
	free(out);
	return ret;
}

int usteer_message_send(struct blob_attr *data, size_t limit,
			usteer_message_emit emit,
			usteer_message_measure measure, void *priv)
{
	size_t blob_len = blob_pad_len(data);
	size_t budget;
	bool overflow = false;
	int ret, attempt;

	if (blob_len <= limit)
		return emit(data, priv);

	budget = limit;

	/*
	 * Without an encoding to account for, the plain limit is the right
	 * budget and the packing is exactly what it always was.
	 *
	 * With one, packing to the plain limit wastes most of every datagram:
	 * a chunk cut at the plain limit shrinks to a fraction of it once
	 * encoded. Size the chunks by the ratio the whole update achieves, so
	 * that a chunk fills the wire limit instead of a third of it.
	 */
	if (measure) {
		size_t wire = measure(data, blob_len);

		if (wire <= limit)
			return emit(data, priv);

		if (wire < blob_len) {
			budget = (size_t)((unsigned long long)limit * blob_len / wire);
			if (budget > blob_len)
				budget = blob_len;
			if (budget < limit)
				budget = limit;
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
				 true, &overflow);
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
		ret = split_pass(data, budget, limit, emit, measure, priv,
				 true, &overflow);
		if (ret)
			return ret;
		if (overflow)
			return -EMSGSIZE;
	}

	/*
	 * The packing is deterministic, so the chunks of this pass are the ones
	 * the dry pass just measured: send them without measuring again. Passing
	 * the callback here would make an uncompressible chunk block its own
	 * delivery instead of simply being sent whole.
	 */
	overflow = false;
	return split_pass(data, budget, limit, emit, NULL, priv, false, &overflow);
}
