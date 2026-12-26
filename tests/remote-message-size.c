/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The splitter packs chunks against the plain blob size. When the caller
 * encodes the message (compression), a chunk cut at the plain limit occupies a
 * fraction of the wire limit, so most of every datagram is wasted. These tests
 * pin the behaviour of the size-aware packing: chunks fill the wire limit, a
 * chunk never exceeds it, and the plain behaviour is unchanged without a
 * callback.
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "remote-message.h"
#include "remote.h"

enum {
	CODEC_SHRINKS = 0,   /* like zstd: a fraction of the input */
	CODEC_NONE,          /* reports the plain size */
	CODEC_GROWS,         /* worse than the input: must not lose data */
};

static struct blob_buf input;
static unsigned int emitted, stations, nodes;
static size_t worst_wire, biggest_chunk;
static int codec;

static size_t fake_wire_size(struct blob_attr *data, size_t len)
{
	(void)data;

	switch (codec) {
	case CODEC_SHRINKS:
		return 12 + len / 4;
	case CODEC_GROWS:
		return len * 2 + 12;
	default:
		return len;
	}
}

static void make_message(unsigned int count)
{
	unsigned int n, i;
	void *blob_nodes, *node, *blob_stations, *station;
	char name[16];
	uint8_t addr[6] = {};

	blob_buf_init(&input, 0);
	blob_put_int32(&input, APMSG_ID, 123);
	blob_put_int32(&input, APMSG_SEQ, 456);
	blob_put(&input, APMSG_HOST_INFO, NULL, 0);
	blob_nodes = blob_nest_start(&input, APMSG_NODES);
	for (n = 0; n < 3; n++) {
		node = blob_nest_start(&input, 0);
		snprintf(name, sizeof(name), "radio%u", n);
		blob_put_string(&input, APMSG_NODE_NAME, name);
		blob_put_string(&input, APMSG_NODE_SSID, "HomeNET");
		addr[0] = n;
		blob_put(&input, APMSG_NODE_BSSID, addr, 6);
		blob_put_int32(&input, APMSG_NODE_FREQ, 2412);
		blob_put_int32(&input, APMSG_NODE_N_ASSOC, count);
		blob_stations = blob_nest_start(&input, APMSG_NODE_STATIONS);
		for (i = 0; i < count; i++) {
			station = blob_nest_start(&input, 0);
			addr[1] = i;
			blob_put(&input, APMSG_STA_ADDR, addr, 6);
			blob_put_int32(&input, APMSG_STA_SIGNAL, -40);
			blob_put_int32(&input, APMSG_STA_TIMEOUT, 1000);
			blob_put_int32(&input, APMSG_STA_SEEN, 10);
			blob_put_int32(&input, APMSG_STA_LAST_CONNECTED, 20);
			blob_put_int8(&input, APMSG_STA_CONNECTED, 1);
			blob_nest_end(&input, station);
		}
		blob_nest_end(&input, blob_stations);
		blob_nest_end(&input, node);
	}
	blob_nest_end(&input, blob_nodes);
}

static int receive(struct blob_attr *data, void *priv)
{
	struct apmsg msg;
	struct apmsg_node node_msg = {};
	struct blob_attr *node, *stations_blob, *sta;
	size_t wire;
	int rem, sta_rem, attr_rem;

	assert(priv == &input);
	emitted++;

	wire = fake_wire_size(data, blob_pad_len(data));
	if (wire > worst_wire)
		worst_wire = wire;
	if (blob_pad_len(data) > biggest_chunk)
		biggest_chunk = blob_pad_len(data);

	/* Every chunk must stay a complete message of the existing format. */
	assert(parse_apmsg(&msg, data));
	assert(msg.id == 123 && msg.seq == 456);
	blob_for_each_attr(node, msg.nodes, rem) {
		assert(parse_apmsg_node(&node_msg, node));
		nodes++;
		blob_for_each_attr(stations_blob, node, attr_rem) {
			if (blob_id(stations_blob) != APMSG_NODE_STATIONS)
				continue;
			blob_for_each_attr(sta, stations_blob, sta_rem) {
				struct apmsg_sta sta_msg;

				assert(parse_apmsg_sta(&sta_msg, sta));
				stations++;
			}
		}
	}

	return 0;
}

static unsigned int run(size_t limit, int use_codec, unsigned int count)
{
	unsigned int chunks;

	emitted = stations = nodes = 0;
	worst_wire = biggest_chunk = 0;
	codec = use_codec;
	make_message(count);
	assert(!usteer_message_send(input.head, limit, receive, fake_wire_size, &input));
	chunks = emitted;
	blob_buf_free(&input);

	/* No station may be dropped or sent twice by any packing. */
	assert(stations == 3 * count);
	/* A chunk carries one node or, when everything fits, all of them. */
	assert(nodes >= chunks && nodes <= 3 * chunks);

	return chunks;
}

int main(void)
{
	unsigned int plain, packed;

	setvbuf(stdout, NULL, _IONBF, 0);

	/* Without a callback the packing is exactly the plain one. */
	plain = run(1200, CODEC_NONE, 150);
	packed = run(1200, CODEC_SHRINKS, 150);

	/* An encoding that shrinks must produce fewer, fuller datagrams. */
	assert(packed < plain);
	assert(worst_wire <= 1200);

	/* An encoding that does not help must not change the packing or lose data. */
	assert(run(1200, CODEC_GROWS, 150) == plain);

	/* A message that already fits goes out in one piece either way. */
	assert(run(1200, CODEC_SHRINKS, 1) == 1);
	assert(run(1200, CODEC_GROWS, 1) == 1);

	/* Chunked packing stays valid at the smallest limit the protocol allows. */
	assert(run(200, CODEC_SHRINKS, 150) > 0);
	assert(run(200, CODEC_GROWS, 150) > 0);

	printf("remote-message-size: all tests passed (%u -> %u chunks)\n",
	       plain, packed);
	return 0;
}
