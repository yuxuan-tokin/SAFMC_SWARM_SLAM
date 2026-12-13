#include "peer_wire.h"
#include <string.h>

_Static_assert(sizeof(peer_header_t) == 56, "peer wire layout changed");

bool peer_newer(uint32_t serial, uint32_t last)
{
    return serial != last && serial - last < UINT32_C(0x80000000);
}

bool peer_valid(const peer_header_t *h, size_t received, uint16_t scan_bytes,
                uint16_t pose_bytes, uint16_t capacity)
{
    if (received < sizeof(*h) || h->magic != PEER_MAGIC ||
        h->version != PEER_VERSION || h->schema != scan_bytes ||
        !h->session || !h->sequence || h->from == h->to ||
        (h->kind != PEER_QUERY && !h->target)) return false;
    size_t n = received - sizeof(*h);
    switch (h->kind) {
    case PEER_QUERY:
    case PEER_REPLY:
        return !n && !h->size && !h->offset && !h->index && h->holding <= 1;
    case PEER_TOKEN:
        if (!h->generation || !h->epoch) return false;
        return !n && !h->size && !h->offset && !h->index;
    case PEER_ACK:
        return !n;
    case PEER_SCAN:
    case PEER_POSE:
        if (h->group > 255 || h->index >= capacity ||
            h->size != (h->kind == PEER_SCAN ? scan_bytes : pose_bytes) ||
            h->offset >= h->size || h->offset % PEER_CHUNK) return false;
        size_t rem = h->size - h->offset;
        return n == (rem > PEER_CHUNK ? PEER_CHUNK : rem);
    default:
        return false;
    }
}

bool peer_ack_matches(const peer_header_t *s, const peer_header_t *a)
{
    return a->group == s->group && a->kind == PEER_ACK && a->from == s->to && a->to == s->from &&
           a->session == s->target && a->target == s->session &&
           a->sequence == s->sequence && a->index == s->index &&
           a->offset == s->offset && a->size == s->size && a->epoch == s->epoch &&
           a->generation == s->generation;
}

int peer_fragment(peer_rx_t *r, const peer_packet_t *p, uint8_t *out, size_t cap)
{
    const peer_header_t *h = &p->h;
    if (h->size > cap || h->offset >= h->size || h->offset % PEER_CHUNK)
        return PEER_DROP;
    if (r->sequence != h->sequence) {
        if (h->offset || (r->sequence && !peer_newer(h->sequence, r->sequence)))
            return PEER_DROP;
        *r = (peer_rx_t){ .sequence = h->sequence, .index = h->index };
    }
    if (r->index != h->index || h->offset > r->next) return PEER_DROP;
    if (r->done || h->offset < r->next) return PEER_DUPLICATE;
    size_t n = h->size - h->offset;
    if (n > PEER_CHUNK) n = PEER_CHUNK;
    memcpy(out + h->offset, p->bytes, n);
    if (h->offset + n == h->size) return PEER_COMPLETE;
    r->next += n;
    return PEER_PARTIAL;
}

/* Caller checks the leader session before comparing generations. */
bool peer_sync(peer_turn_t *t, uint32_t generation)
{
    if (!generation) return false;
    if (generation == t->generation) return true;
    if (t->generation && !peer_newer(generation, t->generation)) return false;
    *t = (peer_turn_t){.generation=generation};
    return true;
}

bool peer_accept(peer_turn_t *t, uint32_t generation, uint32_t round, int leader)
{
    if (!round || !peer_sync(t,generation)) return false;
    if (round == t->received) return true; /* ACK again without another turn */
    if (leader ? round != t->round :
        (t->round && !peer_newer(round,t->round))) return false;
    t->round = t->received = round;
    t->holding = 1;
    return true;
}

/* Close an unreceived round before confirming a skip. A late datagram
 * cannot grant this member a turn after the sender has moved on. */
bool peer_verify(peer_turn_t *t, uint32_t generation, uint32_t round)
{
    if (!round || !peer_sync(t,generation)) return false;
    if (t->received == round) return true;
    if (!t->round || peer_newer(round,t->round)) t->round = round;
    return false;
}
