/*
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program; if not, write to the Free Software
 *   Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA 02111-1307, USA.
 *
 *   Copyright (C) 2020 embedd.ch 
 *   Copyright (C) 2020 Felix Fietkau <nbd@nbd.name> 
 *   Copyright (C) 2020 John Crispin <john@phrozen.org> 
 */

#define _GNU_SOURCE

#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <netinet/in.h>
#include <net/if.h>
#include <arpa/inet.h>
#include <errno.h>
#include <unistd.h>

#include <libubox/vlist.h>
#include <libubox/avl-cmp.h>
#include <libubox/usock.h>
#include "usteer.h"
#include "remote.h"
#include "remote-message.h"
#include "node.h"
#include "compress.h"
#include "remote-stream.h"

static uint32_t local_id;
static struct uloop_fd remote_fd = { .fd = -1 };
static struct uloop_timeout remote_timer;
static struct uloop_timeout reload_timer;

static struct blob_buf buf;
static uint32_t msg_seq;

struct interface {
	struct vlist_node node;
	int ifindex;
	int size_warning; /* skipped count, or -EMSGSIZE if nothing fit */
};

static void
interfaces_update_cb(struct vlist_tree *tree,
		     struct vlist_node *node_new,
		     struct vlist_node *node_old);

static int remote_host_cmp(const void *k1, const void *k2, void *ptr)
{
	unsigned long v1 = (unsigned long) k1;
	unsigned long v2 = (unsigned long) k2;

	return v2 - v1;
}

static VLIST_TREE(interfaces, avl_strcmp, interfaces_update_cb, true, true);
LIST_HEAD(remote_nodes);
AVL_TREE(remote_hosts, remote_host_cmp, false, NULL);

static const char *
interface_name(struct interface *iface)
{
	return iface->node.avl.key;
}

static void
interface_check(struct interface *iface)
{
	iface->ifindex = if_nametoindex(interface_name(iface));
	uloop_timeout_set(&reload_timer, 1);
}

static void
interface_init(struct interface *iface)
{
	interface_check(iface);
}

static void
interface_free(struct interface *iface)
{
	avl_delete(&interfaces.avl, &iface->node.avl);
	free(iface);
}

static void
interfaces_update_cb(struct vlist_tree *tree,
		     struct vlist_node *node_new,
		     struct vlist_node *node_old)
{
	struct interface *iface;

	if (node_new && node_old) {
		iface = container_of(node_new, struct interface, node);
		free(iface);
		iface = container_of(node_old, struct interface, node);
		interface_check(iface);
	} else if (node_old) {
		iface = container_of(node_old, struct interface, node);
		interface_free(iface);
	} else {
		iface = container_of(node_new, struct interface, node);
		interface_init(iface);
	}
}

void usteer_interface_add(const char *name)
{
	struct interface *iface;
	char *name_buf;

	iface = calloc_a(sizeof(*iface), &name_buf, strlen(name) + 1);
	strcpy(name_buf, name);
	vlist_add(&interfaces, &iface->node, name_buf);
}

void config_set_interfaces(struct blob_attr *data)
{
	struct blob_attr *cur;
	int rem;

	if (!data)
		return;

	if (!blobmsg_check_attr_list(data, BLOBMSG_TYPE_STRING))
		return;

	vlist_update(&interfaces);
	blobmsg_for_each_attr(cur, data, rem) {
		usteer_interface_add(blobmsg_data(cur));
	}
	vlist_flush(&interfaces);
}

void config_get_interfaces(struct blob_buf *buf)
{
	struct interface *iface;
	void *c;

	c = blobmsg_open_array(buf, "interfaces");
	vlist_for_each_element(&interfaces, iface, node) {
		blobmsg_add_string(buf, NULL, interface_name(iface));
	}
	blobmsg_close_array(buf, c);
}

static void
interface_add_station(struct usteer_remote_node *node, struct blob_attr *data)
{
	struct sta *sta;
	struct sta_info *si, *local_si;
	struct apmsg_sta msg;
	struct usteer_node *local_node;
	bool create;
	bool connect_change;

	if (!parse_apmsg_sta(&msg, data)) {
		MSG(DEBUG, "Cannot parse station in message\n");
		return;
	}

	if (msg.timeout <= 0) {
		MSG(DEBUG, "Refuse to add an already expired station entry\n");
		return;
	}

	sta = usteer_sta_get(msg.addr, true);
	if (!sta)
		return;

	si = usteer_sta_info_get(sta, &node->node, &create);
	if (!si)
		return;

	connect_change = si->connected != msg.connected;
	si->connected = msg.connected;
	si->signal = msg.signal;
	si->seen = current_time - msg.seen;
	si->last_connected = current_time - msg.last_connected;

	/* Check if client roamed to this foreign node */
	if ((connect_change || create) && si->connected == STA_CONNECTED) {
		for_each_local_node(local_node) {
			local_si = usteer_sta_info_get(sta, local_node, NULL);
			if (!local_si)
				continue;

			if (current_time - local_si->last_connected < config.roam_process_timeout) {
				node->node.roam_events.target++;
				break;
			}
		}
	}

	usteer_sta_info_update_timeout(si, msg.timeout);
}

static void
remote_node_free(struct usteer_remote_node *node)
{
	struct usteer_remote_host *host = node->host;

	list_del(&node->list);
	list_del(&node->host_list);
	usteer_sta_node_cleanup(&node->node);
	usteer_measurement_report_node_cleanup(&node->node);
	free(node);

	if (!list_empty(&host->nodes))
		return;

	avl_delete(&remote_hosts, &host->avl);
	free(host->addr);
	free(host);
}

static struct usteer_remote_host *
interface_get_host(const char *addr, unsigned long id)
{
	struct usteer_remote_host *host;

	host = avl_find_element(&remote_hosts, (void *)id, host, avl);
	if (host)
		goto out;

	host = calloc(1, sizeof(*host));
	host->avl.key = (void *)id;
	INIT_LIST_HEAD(&host->nodes);
	avl_insert(&remote_hosts, &host->avl);

out:
	if (host->addr && !strcmp(host->addr, addr))
		return host;

	free(host->addr);
	host->addr = strdup(addr);

	return host;
}

static struct usteer_remote_node *
interface_get_node(struct usteer_remote_host *host, const char *name)
{
	struct usteer_remote_node *node;
	int addr_len = strlen(host->addr);
	char *buf;

	list_for_each_entry(node, &host->nodes, host_list)
		if (!strcmp(node->name, name))
			return node;

	node = calloc_a(sizeof(*node), &buf, addr_len + 1 + strlen(name) + 1);
	node->node.type = NODE_TYPE_REMOTE;
	node->node.created = current_time;

	sprintf(buf, "%s#%s", host->addr, name);
	node->node.avl.key = buf;
	node->name = buf + addr_len + 1;
	node->host = host;
	INIT_LIST_HEAD(&node->node.sta_info);
	INIT_LIST_HEAD(&node->node.measurements);

	list_add_tail(&node->list, &remote_nodes);
	list_add_tail(&node->host_list, &host->nodes);

	return node;
}

static void
interface_add_node(struct usteer_remote_host *host, struct blob_attr *data)
{
	struct usteer_remote_node *node;
	struct apmsg_node msg;
	struct blob_attr *cur;
	int rem;

	if (!parse_apmsg_node(&msg, data)) {
		MSG(DEBUG, "Cannot parse node in message\n");
		return;
	}

	node = interface_get_node(host, msg.name);
	node->check = 0;
	node->node.freq = msg.freq;
	node->node.channel = msg.channel;
	node->node.op_class = msg.op_class;
	node->node.n_assoc = msg.n_assoc;
	node->node.max_assoc = msg.max_assoc;
	node->node.noise = msg.noise;
	node->node.load = msg.load;

	memcpy(node->node.bssid, msg.bssid, sizeof(node->node.bssid));

	snprintf(node->node.ssid, sizeof(node->node.ssid), "%s", msg.ssid);
	usteer_node_set_blob(&node->node.rrm_nr, msg.rrm_nr);
	usteer_node_set_blob(&node->node.node_info, msg.node_info);

	blob_for_each_attr(cur, msg.stations, rem)
		interface_add_station(node, cur);
}

/*
 * Apply an already decoded blob: validate it and update the peer state. Split
 * out of the transport so that a reassembled streamed update takes exactly the
 * same path as a datagram that arrived whole.
 */
static void
interface_process_blob(struct interface *iface, char *addr_str, void *buf, int len)
{
	struct usteer_remote_host *host;
	struct blob_attr *data = buf;
	struct apmsg msg;
	struct blob_attr *cur;
	int rem;

	/*
	 * len can be as small as the payload of a single stream piece, which
	 * may be shorter than the blob header itself. Reject it before
	 * blob_pad_len() reads four bytes out of a shorter buffer.
	 */
	if (len < (int)sizeof(*data)) {
		MSG(DEBUG, "Message too short (%d bytes)\n", len);
		return;
	}

	if (blob_pad_len(data) != len) {
		MSG(DEBUG, "Invalid message length (header: %d, real: %d)\n", blob_pad_len(data), len);
		return;
	}

	if (!parse_apmsg(&msg, data)) {
		MSG(DEBUG, "Missing fields in message\n");
		return;
	}

	if (msg.id == local_id)
		return;

	MSG(NETWORK, "Received message on %s (id=%08x->%08x seq=%d len=%d)\n",
		interface_name(iface), msg.id, local_id, msg.seq, len);

	host = interface_get_host(addr_str, msg.id);
	usteer_node_set_blob(&host->host_info, msg.host_info);

	blob_for_each_attr(cur, msg.nodes, rem)
		interface_add_node(host, cur);
}

struct interface_stream_ctx {
	struct interface *iface;
	char *addr_str;
};

static void
interface_stream_deliver(const void *data, size_t len, void *priv)
{
	static char decomp_buf[APMGR_BUFLEN];
	struct interface_stream_ctx *ctx = priv;
	enum compress_codec codec;
	int dlen;

	codec = compress_detect(data, len);
	if (codec == COMPRESS_NONE) {
		/*
		 * Slicing runs on the encoded payload, and that payload is the
		 * plain blob whenever compression is off, unavailable, failed or
		 * did not shrink. Such an update is valid, so parse it as the
		 * blob it is instead of dropping it.
		 */
		MSG(DEBUG, "Streamed update from %s carries no codec, using as blob\n",
		    ctx->addr_str);
		interface_process_blob(ctx->iface, ctx->addr_str, (void *)data, len);
		return;
	}

	dlen = compress_decode(codec, data, len, decomp_buf, sizeof(decomp_buf));
	if (dlen < 0) {
		MSG(DEBUG, "Failed to decompress streamed update from %s (%zu bytes)\n",
		    ctx->addr_str, len);
		return;
	}

	interface_process_blob(ctx->iface, ctx->addr_str, decomp_buf, dlen);
}

static void
interface_recv_msg(struct interface *iface, char *addr_str, void *buf, int len)
{
	static char decomp_buf[APMGR_BUFLEN];
	enum compress_codec codec;

	if (config.local_mode)
		return;

	/*
	 * A streamed update is compressed first and then cut, so a piece is
	 * not a blob at all. Recognise the framing, collect the pieces, and
	 * decode only once the whole set has arrived.
	 */
	if (usteer_stream_is_piece(buf, len)) {
		struct interface_stream_ctx ctx = {
			.iface = iface,
			.addr_str = addr_str,
		};
		int ret;

		ret = usteer_stream_input(addr_str, iface->ifindex, buf, len,
					  interface_stream_deliver, &ctx);
		if (ret < 0)
			MSG(DEBUG, "Rejected streamed piece from %s: %s\n",
			    addr_str, strerror(-ret));
		return;
	}

	/*
	 * Compressed updates carry their own framing, so the format can be
	 * told apart from a legacy blob without any extra header. A peer
	 * without compression support never reaches this point with a
	 * compressed payload: blob_pad_len() of the first four bytes does
	 * not match the UDP length and the datagram is dropped below.
	 */
	codec = compress_detect(buf, len);
	if (codec != COMPRESS_NONE) {
		int dlen;

		dlen = compress_decode(codec, buf, len, decomp_buf,
				       sizeof(decomp_buf));
		if (dlen < 0) {
			MSG(DEBUG, "Failed to decompress %s message (%d bytes)\n",
			    compress_codec_name(codec), len);
			return;
		}

		MSG(DEBUG, "Decompressed %s message: %d -> %d bytes\n",
		    compress_codec_name(codec), len, dlen);

		buf = decomp_buf;
		len = dlen;
	}

	interface_process_blob(iface, addr_str, buf, len);
}

static struct interface *
interface_find_by_ifindex(int index)
{
	struct interface *iface;

	vlist_for_each_element(&interfaces, iface, node) {
		if (iface->ifindex == index)
			return iface;
	}

	return NULL;
}

static void
interface_recv_v4(struct uloop_fd *u, unsigned int events)
{
	static char buf[APMGR_BUFLEN];
	static char cmsg_buf[( CMSG_SPACE(sizeof(struct in_pktinfo)) + sizeof(int)) + 1];
	static struct sockaddr_in sin;
	char addr_str[INET_ADDRSTRLEN];
	static struct iovec iov = {
		.iov_base = buf,
		.iov_len = sizeof(buf)
	};
	static struct msghdr msg = {
		.msg_name = &sin,
		.msg_namelen = sizeof(sin),
		.msg_iov = &iov,
		.msg_iovlen = 1,
		.msg_control = cmsg_buf,
		.msg_controllen = sizeof(cmsg_buf),
	};
	struct cmsghdr *cmsg;
	int len;

	do {
		struct in_pktinfo *pkti = NULL;
		struct interface *iface;

		len = recvmsg(u->fd, &msg, 0);
		if (len < 0) {
			switch (errno) {
			case EAGAIN:
				return;
			case EINTR:
				continue;
			default:
				perror("recvmsg");
				uloop_fd_delete(u);
				return;
			}
		}

		for (cmsg = CMSG_FIRSTHDR(&msg); cmsg; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
			if (cmsg->cmsg_type != IP_PKTINFO)
				continue;

			pkti = (struct in_pktinfo *) CMSG_DATA(cmsg);
		}

		if (!pkti) {
			MSG(DEBUG, "Received packet without ifindex\n");
			continue;
		}

		iface = interface_find_by_ifindex(pkti->ipi_ifindex);
		if (!iface) {
			MSG(DEBUG, "Received packet from unconfigured interface %d\n", pkti->ipi_ifindex);
			continue;
		}

		inet_ntop(AF_INET, &sin.sin_addr, addr_str, sizeof(addr_str));

		interface_recv_msg(iface, addr_str, buf, len);
	} while (1);
}


static void interface_recv_v6(struct uloop_fd *u, unsigned int events){
	static char buf[APMGR_BUFLEN];
	static char cmsg_buf[( CMSG_SPACE(sizeof(struct in6_pktinfo)) + sizeof(int)) + 1];
	static struct sockaddr_in6 sin;
	static struct iovec iov = {
		.iov_base = buf,
		.iov_len = sizeof(buf)
	};
	static struct msghdr msg = {
		.msg_name = &sin,
		.msg_namelen = sizeof(sin),
		.msg_iov = &iov,
		.msg_iovlen = 1,
		.msg_control = cmsg_buf,
		.msg_controllen = sizeof(cmsg_buf),
	};
	struct cmsghdr *cmsg;
	char addr_str[INET6_ADDRSTRLEN];
	int len;

	do {
		struct in6_pktinfo *pkti = NULL;
		struct interface *iface;

		len = recvmsg(u->fd, &msg, 0);
		if (len < 0) {
			switch (errno) {
			case EAGAIN:
				return;
			case EINTR:
				continue;
			default:
				perror("recvmsg");
				uloop_fd_delete(u);
				return;
			}
		}

		for (cmsg = CMSG_FIRSTHDR(&msg); cmsg; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
			if (cmsg->cmsg_type != IPV6_PKTINFO)
				continue;

			pkti = (struct in6_pktinfo *) CMSG_DATA(cmsg);
		}

		if (!pkti) {
			MSG(DEBUG, "Received packet without ifindex\n");
			continue;
		}

		iface = interface_find_by_ifindex(pkti->ipi6_ifindex);
		if (!iface) {
			MSG(DEBUG, "Received packet from unconfigured interface %d\n", pkti->ipi6_ifindex);
			continue;
		}

		inet_ntop(AF_INET6, &sin.sin6_addr, addr_str, sizeof(addr_str));
		if (sin.sin6_addr.s6_addr[0] == 0) {
			/* IPv4 mapped address. Ignore. */
			continue;
		}

		interface_recv_msg(iface, addr_str, buf, len);
	} while (1);
}

/*
 * Encode the update blob for the wire. Returns the payload to send and
 * stores its length in *out_len. When compression is disabled, not
 * negotiated yet, or not beneficial, the original blob is returned
 * unchanged so that peers without the codec keep understanding it.
 */
static void *
interface_encode_payload(struct blob_attr *data, size_t *out_len)
{
	static char comp_buf[APMGR_BUFLEN];
	size_t len = blob_pad_len(data);
	enum compress_codec codec = config.remote_compression;
	int clen;

	*out_len = len;

	/*
	 * A receiver decodes into an APMGR_BUFLEN buffer, so compressing an
	 * update that is larger than that would produce a datagram that fits
	 * but is dropped by every peer. Leave such updates alone: the
	 * splitter then reports the failure, or blob mode splits them.
	 */
	if (codec == COMPRESS_NONE || len > APMGR_BUFLEN)
		return data;

	if (!compress_codec_available(codec))
		return data;

	clen = compress_encode(codec, data, len, comp_buf, sizeof(comp_buf));
	if (clen < 0)
		return data;

	/*
	 * Only use the compressed form when it saves space: tiny blobs can
	 * grow slightly.
	 */
	if ((size_t)clen >= len)
		return data;

	*out_len = clen;

	return comp_buf;
}

static int interface_send_raw_v4(struct interface *iface, void *payload, size_t len)
{
	static size_t cmsg_data[( CMSG_SPACE(sizeof(struct in_pktinfo)) / sizeof(size_t)) + 1];
	static struct sockaddr_in a;
	static struct iovec iov;
	static struct msghdr m = {
		.msg_name = (struct sockaddr *) &a,
		.msg_namelen = sizeof(a),
		.msg_iov = &iov,
		.msg_iovlen = 1,
		.msg_control = cmsg_data,
		.msg_controllen = CMSG_LEN(sizeof(struct in_pktinfo)),
	};
	struct in_pktinfo *pkti;
	struct cmsghdr *cmsg;

	a.sin_family = AF_INET;
	a.sin_port = htons(APMGR_PORT);
	a.sin_addr.s_addr = ~0;

	memset(cmsg_data, 0, sizeof(cmsg_data));
	cmsg = CMSG_FIRSTHDR(&m);
	cmsg->cmsg_len = m.msg_controllen;
	cmsg->cmsg_level = IPPROTO_IP;
	cmsg->cmsg_type = IP_PKTINFO;

	pkti = (struct in_pktinfo *) CMSG_DATA(cmsg);
	pkti->ipi_ifindex = iface->ifindex;

	iov.iov_base = payload;
	iov.iov_len = len;

	if (sendmsg(remote_fd.fd, &m, 0) < 0)
		return -errno;
	return 0;
}


static int interface_send_raw_v6(struct interface *iface, void *payload, size_t len) {
	static struct sockaddr_in6 groupSock = {};

	groupSock.sin6_family = AF_INET6;
	inet_pton(AF_INET6, APMGR_V6_MCAST_GROUP, &groupSock.sin6_addr);
	groupSock.sin6_port = htons(APMGR_PORT);

	setsockopt(remote_fd.fd, IPPROTO_IPV6, IPV6_MULTICAST_IF, &iface->ifindex, sizeof(iface->ifindex));

	if (sendto(remote_fd.fd, payload, len, 0, (const struct sockaddr *)&groupSock, sizeof(groupSock)) < 0)
		return -errno;
	return 0;
}

struct update_context {
	struct interface *iface;
	bool emitted;
};

static int interface_emit_msg(struct blob_attr *data, void *priv)
{
	struct update_context *ctx = priv;
	size_t len;
	void *payload = interface_encode_payload(data, &len);

	ctx->emitted = true;
	if (config.ipv6)
		return interface_send_raw_v6(ctx->iface, payload, len);
	return interface_send_raw_v4(ctx->iface, payload, len);
}

/*
 * Encoded size of a message, used by the splitter to pack chunks against what
 * actually goes on the wire. interface_encode_payload() never returns more
 * than the plain length, so an incompressible chunk still reports its real
 * size and is cut further instead of being sent oversized.
 */
static size_t interface_wire_size(struct blob_attr *data, size_t len)
{
	size_t out_len;

	(void)len;
	interface_encode_payload(data, &out_len);

	return out_len;
}

static int interface_emit_raw(const void *data, size_t len, void *priv)
{
	struct interface *iface = priv;

	if (config.ipv6)
		return interface_send_raw_v6(iface, (void *)data, len);

	return interface_send_raw_v4(iface, (void *)data, len);
}

static void interface_send_msg(struct interface *iface, struct blob_attr *data, bool full_update)
{
	static bool warned_blob_codec;
	struct update_context ctx = { .iface = iface };
	struct ifreq ifr = {};
	size_t limit;
	int ret;

	/* Node notifications can arrive before the remote socket is ready. */
	if (remote_fd.fd < 0)
		return;

	/*
	 * With chunking off the update goes out as one datagram, as it did
	 * before the splitter existed: no payload limit is needed, so the MTU
	 * is never read and a failing SIOCGIFMTU cannot lose the update.
	 */
	if (config.remote_chunking == CHUNKING_OFF) {
		ret = interface_emit_msg(data, &ctx);
		if (ret)
			MSG(FATAL, "Cannot send remote update on %s: %s\n",
			    interface_name(iface), strerror(-ret));
		return;
	}

	snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", interface_name(iface));
	if (ioctl(remote_fd.fd, SIOCGIFMTU, &ifr) < 0 || ifr.ifr_mtu <= 0) {
		MSG(DEBUG, "Cannot read MTU for %s: %s, assuming 1500\n",
		    interface_name(iface), strerror(errno));
		ifr.ifr_mtu = 1500;
	}
	limit = usteer_message_payload_limit(ifr.ifr_mtu, config.ipv6);
	if (!limit) {
		MSG(FATAL, "Payload limit is zero for %s\n",
		    interface_name(iface));
		return;
	}

	if (config.remote_chunking == CHUNKING_BLOB) {
		/*
		 * Every chunk is a valid blob, so a peer without compression
		 * support can parse it -- but only while the payload is not
		 * encoded: a compressed chunk has no framing an older usteer
		 * understands. Say it once instead of leaving the
		 * compatibility claim ambiguous.
		 */
		if (config.remote_compression != COMPRESS_NONE && !warned_blob_codec) {
			warned_blob_codec = true;
			MSG(INFO, "remote_chunking=blob with remote_compression=%s: "
			    "every peer must support compressed updates\n",
			    compress_codec_name(config.remote_compression));
		}

		ret = usteer_message_send(data, limit, interface_emit_msg,
					  config.remote_compression != COMPRESS_NONE ?
						  interface_wire_size : NULL,
					  &ctx);

		/* The socket can also return EMSGSIZE. Only suppress local size errors. */
		if (ret == -EMSGSIZE && !ctx.emitted) {
			if (iface->size_warning == ret || (!full_update && iface->size_warning))
				return;
			iface->size_warning = ret;
		} else if (full_update && ret >= 0) {
			if (ret && ret != iface->size_warning)
				MSG(FATAL, "Skipped %d oversized node(s) on %s (payload limit %zu)\n",
				    ret, interface_name(iface), limit);
			iface->size_warning = ret;
		}
		if (ret < 0)
			MSG(FATAL, "Cannot send remote update on %s (payload limit %zu): %s\n",
			    interface_name(iface), limit, strerror(-ret));
		return;
	}

	if (config.remote_chunking == CHUNKING_STREAM) {
		size_t clen;
		void *payload = interface_encode_payload(data, &clen);

		/*
		 * Slicing happens on the encoded bytes, never on the blob: the
		 * metadata appears once in the stream, so a piece carries only
		 * its framing. This is what makes chunking cheaper than the IP
		 * fragmentation it removes.
		 */
		if (clen > limit) {
			ret = usteer_stream_send(payload, clen, limit,
						 interface_emit_raw, iface);
			if (ret < 0)
				MSG(FATAL, "Cannot send streamed update on %s: %s\n",
				    interface_name(iface), strerror(-ret));
			return;
		}

		ret = interface_emit_raw(payload, clen, iface);
		if (ret)
			MSG(FATAL, "Cannot send remote update on %s: %s\n",
			    interface_name(iface), strerror(-ret));
	}
}

static void usteer_send_sta_info(struct sta_info *sta)
{
	int seen = current_time - sta->seen;
	int last_connected = !!sta->connected ? 0 : current_time - sta->last_connected;
	void *c;

	c = blob_nest_start(&buf, 0);
	blob_put(&buf, APMSG_STA_ADDR, sta->sta->addr, 6);
	blob_put_int8(&buf, APMSG_STA_CONNECTED, !!sta->connected);
	blob_put_int32(&buf, APMSG_STA_SIGNAL, sta->signal);
	blob_put_int32(&buf, APMSG_STA_SEEN, seen);
	blob_put_int32(&buf, APMSG_STA_LAST_CONNECTED, last_connected);
	blob_put_int32(&buf, APMSG_STA_TIMEOUT, config.local_sta_timeout - seen);
	blob_nest_end(&buf, c);
}

static void usteer_send_node(struct usteer_node *node, struct sta_info *sta)
{
	void *c, *s, *r;

	c = blob_nest_start(&buf, 0);

	blob_put_string(&buf, APMSG_NODE_NAME, usteer_node_name(node));
	blob_put_string(&buf, APMSG_NODE_SSID, node->ssid);
	blob_put_int32(&buf, APMSG_NODE_FREQ, node->freq);
	blob_put_int32(&buf, APMSG_NODE_NOISE, node->noise);
	blob_put_int32(&buf, APMSG_NODE_LOAD, node->load);
	blob_put_int32(&buf, APMSG_NODE_N_ASSOC, node->n_assoc);
	blob_put_int32(&buf, APMSG_NODE_MAX_ASSOC, node->max_assoc);
	blob_put_int32(&buf, APMSG_NODE_OP_CLASS, node->op_class);
	blob_put_int32(&buf, APMSG_NODE_CHANNEL, node->channel);
	blob_put(&buf, APMSG_NODE_BSSID, node->bssid, sizeof(node->bssid));
	if (node->rrm_nr) {
		r = blob_nest_start(&buf, APMSG_NODE_RRM_NR);
		blobmsg_add_field(&buf, BLOBMSG_TYPE_ARRAY, "",
				  blobmsg_data(node->rrm_nr),
				  blobmsg_data_len(node->rrm_nr));
		blob_nest_end(&buf, r);
	}

	if (node->node_info)
		blob_put(&buf, APMSG_NODE_NODE_INFO,
			 blob_data(node->node_info),
			 blob_len(node->node_info));

	s = blob_nest_start(&buf, APMSG_NODE_STATIONS);

	if (sta) {
		usteer_send_sta_info(sta);
	} else {
		list_for_each_entry(sta, &node->sta_info, node_list)
			usteer_send_sta_info(sta);
	}

	blob_nest_end(&buf, s);

	blob_nest_end(&buf, c);
}

static void
usteer_check_timeout(void)
{
	struct usteer_remote_node *node, *tmp;
	int timeout = config.remote_node_timeout;

	list_for_each_entry_safe(node, tmp, &remote_nodes, list) {
		if (config.local_mode || node->check++ > timeout)
			remote_node_free(node);
	}
}

static void *
usteer_update_init(void)
{
	blob_buf_init(&buf, 0);
	blob_put_int32(&buf, APMSG_ID, local_id);
	blob_put_int32(&buf, APMSG_SEQ, ++msg_seq);
	if (host_info_blob)
		blob_put(&buf, APMSG_HOST_INFO,
			 blob_data(host_info_blob),
			 blob_len(host_info_blob));

	return blob_nest_start(&buf, APMSG_NODES);
}

static void
usteer_update_send(void *c, bool full_update)
{
	struct interface *iface;

	blob_nest_end(&buf, c);

	vlist_for_each_element(&interfaces, iface, node)
		interface_send_msg(iface, buf.head, full_update);
}

void
usteer_send_sta_update(struct sta_info *si)
{
	void *c = usteer_update_init();
	usteer_send_node(si->node, si);
	usteer_update_send(c, false);
}

static void
usteer_send_update_timer(struct uloop_timeout *t)
{
	struct usteer_node *node;
	void *c;

	usteer_update_time();
	uloop_timeout_set(t, config.remote_update_interval);
	usteer_stream_gc();

	if (!config.local_mode &&
	    (!avl_is_empty(&local_nodes) || host_info_blob)) {
		c = usteer_update_init();
		for_each_local_node(node)
			usteer_send_node(node, NULL);

		usteer_update_send(c, true);
	}
	usteer_check_timeout();
}

static int
usteer_init_local_id(void)
{
	FILE *f;

	f = fopen("/dev/urandom", "r");
	if (!f) {
		perror("fopen(/dev/urandom)");
		return -1;
	}

	if (fread(&local_id, sizeof(local_id), 1, f) < 1) {
		fclose(f);
		return -1;
	}

	fclose(f);
	return 0;
}

static int usteer_create_v4_socket() {
	int yes = 1;
	int fd;

	fd = usock(USOCK_UDP | USOCK_SERVER | USOCK_NONBLOCK |
		   USOCK_NUMERIC | USOCK_IPV4ONLY,
		   "0.0.0.0", APMGR_PORT_STR);
	if (fd < 0) {
		perror("usock");
		return - 1;
	}

	if (setsockopt(fd, IPPROTO_IP, IP_PKTINFO, &yes, sizeof(yes)) < 0)
		perror("setsockopt(IP_PKTINFO)");

	if (setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes)) < 0)
		perror("setsockopt(SO_BROADCAST)");

	return fd;
}


static int usteer_create_v6_socket() {
	struct interface *iface;
	struct ipv6_mreq group;
	int yes = 1;
	int fd;

	fd = usock(USOCK_UDP | USOCK_SERVER | USOCK_NONBLOCK |
		   USOCK_NUMERIC | USOCK_IPV6ONLY,
		   "::", APMGR_PORT_STR);
	if (fd < 0) {
		perror("usock");
		return fd;
	}

	if (!inet_pton(AF_INET6, APMGR_V6_MCAST_GROUP, &group.ipv6mr_multiaddr.s6_addr))
		perror("inet_pton(AF_INET6)");

	/* Membership has to be added for every interface we listen on. */
	vlist_for_each_element(&interfaces, iface, node) {
		group.ipv6mr_interface = iface->ifindex;
		if(setsockopt(fd, IPPROTO_IPV6, IPV6_ADD_MEMBERSHIP, (char *)&group, sizeof group) < 0)
			perror("setsockopt(IPV6_ADD_MEMBERSHIP)");
	}

	if (setsockopt(fd, IPPROTO_IPV6, IPV6_RECVPKTINFO, &yes, sizeof(yes)) < 0)
		perror("setsockopt(IPV6_RECVPKTINFO)");

	if (setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes)) < 0)
		perror("setsockopt(SO_BROADCAST)");

	return fd;
}

static void usteer_reload_timer(struct uloop_timeout *t) {
	/* Remove uloop descriptor */
	if (remote_fd.fd >= 0) {
		uloop_fd_delete(&remote_fd);
		close(remote_fd.fd);
	}

	if (config.ipv6) {
		remote_fd.fd = usteer_create_v6_socket();
		remote_fd.cb = interface_recv_v6;
	} else {
		remote_fd.fd = usteer_create_v4_socket();
		remote_fd.cb = interface_recv_v4;
	}

	if (remote_fd.fd < 0)
		return;

	uloop_fd_add(&remote_fd, ULOOP_READ);
}

int usteer_interface_init(void)
{
	if (usteer_init_local_id())
		return -1;

	reload_timer.cb = usteer_reload_timer;
	reload_timer.cb(&reload_timer);

	remote_timer.cb = usteer_send_update_timer;
	remote_timer.cb(&remote_timer);

	return 0;
}
