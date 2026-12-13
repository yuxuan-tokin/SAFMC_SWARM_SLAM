#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/* Matching little-endian firmware only. Bump version on semantic changes. */
#define PEER_MAGIC UINT32_C(0x31534e43)
#define PEER_VERSION 3
#define PEER_CHUNK 1024u
enum { PEER_QUERY = 1, PEER_REPLY, PEER_SCAN, PEER_POSE, PEER_TOKEN, PEER_ACK };
typedef struct {
    uint32_t magic, session, target, sequence, epoch;
    uint16_t index, size, offset, schema;
    uint8_t version, from, to, kind;
    uint32_t group, generation;
    /* QUERY requests verification of verify_round (zero for discovery).
     * REPLY snapshots state within epoch/generation. */
    uint32_t verify_round, received, forwarded, holding;
} peer_header_t;
typedef struct {
    peer_header_t h;
    uint8_t bytes[PEER_CHUNK];
} peer_packet_t;

bool peer_valid(const peer_header_t *h, size_t received, uint16_t scan_bytes,
                uint16_t pose_bytes, uint16_t capacity);
bool peer_ack_matches(const peer_header_t *sent, const peer_header_t *ack);
bool peer_newer(uint32_t serial, uint32_t last);

typedef struct {
    uint32_t sequence;
    uint16_t index, next;
    bool done;
} peer_rx_t;
enum { PEER_DROP, PEER_PARTIAL, PEER_DUPLICATE, PEER_COMPLETE };
/* Pass validated packets only. Set done after successful final commit. */
int peer_fragment(peer_rx_t *rx, const peer_packet_t *packet, uint8_t *out,
                  size_t capacity);

typedef struct {
    uint32_t generation, round, received, forwarded, holding;
} peer_turn_t;

bool peer_sync(peer_turn_t *t, uint32_t generation);
bool peer_accept(peer_turn_t *t, uint32_t generation, uint32_t round, int leader);
bool peer_verify(peer_turn_t *t, uint32_t generation, uint32_t round);
