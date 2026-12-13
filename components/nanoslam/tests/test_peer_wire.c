#include "peer_wire.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static bool valid(peer_packet_t *p, size_t n)
{
    return peer_valid(&p->h, sizeof(p->h) + n, 1436, 12, 64);
}

int main(void)
{
    peer_packet_t p = {.h = {.magic=PEER_MAGIC, .version=PEER_VERSION,
        .from=0,.to=2,.session=101,.target=202,.sequence=7,
        .size=1436,.schema=1436,.index=4,.kind=PEER_SCAN}};
    peer_rx_t r = {0};
    uint8_t out[1436] = {0};
    assert(valid(&p,1024) && !valid(&p,1025) && !valid(&p,1023));
    assert(!peer_valid(&p.h, 1, 1436, 12, 64));
    p.h.offset=1024;
    assert(valid(&p,412));
    assert(peer_fragment(&r,&p,out,sizeof out)==PEER_DROP);
    p.h.offset=0;
    memset(p.bytes,0x55,sizeof p.bytes);
    assert(peer_fragment(&r,&p,out,sizeof out)==PEER_PARTIAL);
    assert(peer_fragment(&r,&p,out,sizeof out)==PEER_DUPLICATE);
    p.h.offset=1024;
    memset(p.bytes,0xaa,sizeof p.bytes);
    assert(peer_fragment(&r,&p,out,sizeof out)==PEER_COMPLETE);
    assert(out[1023]==0x55 && out[1024]==0xaa && out[1435]==0xaa);
    r.done=true;
    assert(peer_fragment(&r,&p,out,sizeof out)==PEER_DUPLICATE);
    peer_header_t ack=p.h;
    ack.kind=PEER_ACK; ack.from=2; ack.to=0; ack.session=202; ack.target=101;
    assert(peer_ack_matches(&p.h,&ack));
    ack.target++;
    assert(!peer_ack_matches(&p.h,&ack));
    ack.target--; ack.offset=0;
    assert(!peer_ack_matches(&p.h,&ack));
    p.h.offset=0; p.h.sequence--;
    assert(peer_fragment(&r,&p,out,sizeof out)==PEER_DROP);
    p.h.kind=PEER_POSE; p.h.size=12;
    assert(valid(&p,12));
    p.h.from=3;
    assert(valid(&p,12)); /* reverse direction is map-only */
    p.h.group=256; assert(!valid(&p,12)); p.h.group=0;
    p.h.from=0; p.h.index=64;
    assert(!valid(&p,12));
    p.h.kind=PEER_TOKEN; p.h.index=0; p.h.size=0;
    assert(valid(&p,0) && !valid(&p,1));
    p.h.schema++;
    assert(!valid(&p,0));
    assert(peer_newer(1,UINT32_MAX) && !peer_newer(UINT32_MAX,1));
    puts("peer wire tests passed");
}
