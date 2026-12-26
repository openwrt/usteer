# Testing bounded remote updates

With the regular Usteer build dependencies installed:

```sh
cmake -S . -B build-test -DBUILD_TESTING=ON
cmake --build build-test
ctest --test-dir build-test --output-on-failure
```

For ASan/UBSan, also pass these options when configuring:

```sh
-DCMAKE_C_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
-DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
```

The test uses the unchanged parser from `parse.c`. It checks byte-identical
forwarding of small messages, limits exactly at and just below the message
size, and 1,001 payload limits from 200 to 1,200 bytes with 300 stations
across two nodes plus a third, empty node. Station records must not be lost
or duplicated. Four equal nodes must fit in two datagrams at the exact
two-node boundary and require four datagrams one byte below it.
Metadata, unknown node fields and the input buffer must be
preserved. Further cases cover indivisible oversized metadata in each
node position, oversized station records, small MTUs, host-only updates
and send errors. Two tests send and receive messages through actual IPv4/IPv6
loopback UDP sockets. Only the IPv6 subtest is skipped if the address family
or the loopback address is unavailable. Use `ctest -V` to see skip messages.

`remote-socket` also exercises the actual send path with mocked system
calls: no MTU query without an open socket, continued sends after removal of
the receive watch, valid descriptor 0 and a controlled MTU query failure.
The initial periodic send is started only after socket initialization.

`remote-message-size` covers the optional size callback. With it the splitter
packs chunks against the encoded size instead of the plain blob, so an
encoding that shrinks the message yields fewer, fuller datagrams; without it
the packing is bit-for-bit the plain one. The tests also check that no chunk
exceeds the wire limit, that an encoding which does not help leaves the
packing unchanged, and that no station is dropped or duplicated at any limit.

## Protocol and limitations

Consecutive nodes share a datagram while they fit. A node too large for
one datagram is split at station boundaries. Its last batch can share
space with the next node. Splitting uses only existing message fields.
Each chunk contains the same
host metadata and sequence number as the logical update. The existing
receiver does not use the sequence number to suppress duplicates and
updates station records individually; missing stations are not deleted
because an update contains only a subset. No new receive logic or
simultaneous upgrade of all peers is required. Parser and data tests
support this, but do not replace a multi-AP deployment test.

The UDP payload limit is at most 1,200 bytes and is reduced further for
smaller local interface MTUs, accounting for IPv4/IPv6 and UDP headers.
This is not general path-MTU discovery for tunnels or routed networks.
Each node is checked before any part of it is sent. If its metadata or an
individual station record cannot fit, that node is skipped and the sender
logs the first nonzero skipped count and changes to it per interface.
A successful full update with no skips silently clears the count. Single
station updates and failed sends cannot clear it. Send errors are still
reported independently. If the host metadata or every node is too large,
the sender reports `EMSGSIZE` once per interface until the result of a
full update changes. A station update cannot repeat an existing size
warning. Socket errors, including `EMSGSIZE`, are always logged.
No record is truncated.
A later socket send error can still leave a partially received update,
as with ordinary UDP loss; subsequent periodic updates continue normally.

The patch is intended to avoid IP fragmentation of Usteer updates on the
intended LAN interfaces. It does not establish a fix for unrelated radio
or client connectivity problems.
