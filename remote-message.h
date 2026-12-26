/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __USTEER_REMOTE_MESSAGE_H
#define __USTEER_REMOTE_MESSAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <libubox/blob.h>

/* Leave room for IPv6 and UDP even on a 1280-byte link. */
#define USTEER_REMOTE_MAX_PAYLOAD 1200

typedef int (*usteer_message_emit)(struct blob_attr *data, void *priv);

/*
 * Returns the number of bytes the message occupies once encoded for the wire
 * (for example after compression). Chunks are packed against this size rather
 * than against the plain blob, so an encoding that shrinks the message is not
 * paid for twice.
 */
typedef size_t (*usteer_message_measure)(struct blob_attr *data, size_t len);

size_t usteer_message_payload_limit(unsigned int mtu, bool ipv6);
/* Return the number of skipped oversized nodes, or a negative error if
 * nothing fits or the emit callback fails. The callback returns 0 or -errno.
 * With a measure callback, chunks are sized by their encoded length and a
 * packing that cannot fit the limit falls back to plain packing.
 */
int usteer_message_send(struct blob_attr *data, size_t limit,
			usteer_message_emit emit,
			usteer_message_measure measure, void *priv);

#endif
