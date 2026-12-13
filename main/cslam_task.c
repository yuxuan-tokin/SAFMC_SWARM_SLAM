#include "sdkconfig.h"
#include "cslam_task.h"
#include "cslam_config.h"
#include "peer_wire.h"
#include "group_roster.h"
#include "slam_bridge.h"
#include "wifi_task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include <math.h>
#include <string.h>
#include <unistd.h>

#if CONFIG_NANOSLAM_CSLAM_ENABLED

static const member_t roster[] = { CSLAM_ROSTER };
enum { CAPACITY = sizeof roster / sizeof roster[0] };
_Static_assert(CAPACITY <= 31, "too many drone IDs");
static member_t members[CAPACITY];
static int member_count;
static uint8_t group_id;

static bool sane(const slam_pose_t *p)
{
    return fabsf(p->x) < 10000 && fabsf(p->y) < 10000 && fabsf(p->yaw) < 1000;
}

bool cslam_start_pose(uint8_t id, slam_pose_t *out)
{
    int found = -1;
    struct in_addr ip[CAPACITY];
    member_count = 0;
    for (int i = 0; i < CAPACITY; ++i) {
        const member_t *m = &roster[i];
        if (m->id < 0 || m->id > 30 || m->group < 0 || m->group > 255 ||
            !sane(&m->start) || !m->ip || inet_pton(AF_INET, m->ip, &ip[i]) != 1)
            return false;
        uint32_t first = ntohl(ip[i].s_addr) >> 24;
        if (!first || first == 127 || first >= 224) return false;
        for (int j = 0; j < i; ++j)
            if (roster[j].id == m->id || ip[j].s_addr == ip[i].s_addr) return false;
        if (id == m->id) found = i;
    }
    if (found < 0 || !out) return false;
    *out = roster[found].start;
    group_id = roster[found].group;
    member_count = select_group(roster,CAPACITY,group_id,members);
    return true;
}

bool cslam_is_first(void) { return !member_count || members[0].id == CONFIG_DRONE_ID; }
uint8_t cslam_group(void) { return group_id; }

typedef struct { slam_pose_t pose; scan_t scan; } record_t;
_Static_assert(sizeof(record_t) < UINT16_MAX, "record too large");

typedef struct {
    uint32_t session, challenge;
    int64_t seen;
    uint16_t next_scan, next_pose;
    peer_rx_t rx;
    record_t incoming;
} link_state_t;

static struct sockaddr_in address[CAPACITY];
static link_state_t *links;
static int fd, self;
static uint32_t session, revision, request_id;
static peer_turn_t token;
static uint32_t verifying, verified_round;
static int verify_peer;
static bool confirmed;
static int64_t last_turn, next_query;
static record_t outgoing;
static peer_packet_t tx;
/* Extra byte makes an oversized/truncated UDP datagram detectable. */
static union { peer_packet_t packet; uint8_t raw[sizeof(peer_packet_t)+1]; } buffer;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }
static uint32_t nonce(void)
{
    uint32_t n = esp_random();
    return n ? n : 1;
}

static peer_header_t header(int i, uint8_t kind, uint32_t seq)
{
    return (peer_header_t){
        .magic=PEER_MAGIC, .group=group_id, .version=PEER_VERSION, .schema=sizeof(record_t),
        .from=members[self].id, .to=members[i].id, .session=session,
        .target=links[i].session, .sequence=seq, .kind=kind
    };
}

static void status_fields(peer_header_t *h)
{
    h->epoch = links[0].session;
    h->generation = token.generation;
    h->received = token.received;
    h->forwarded = token.forwarded;
    h->holding = token.holding;
}

static void send_packet(int i, const void *p, size_t n)
{
    sendto(fd, p, n, MSG_DONTWAIT, (struct sockaddr *)&address[i], sizeof address[i]);
}

static bool commit(int i, const peer_header_t *h)
{
    record_t *r = &links[i].incoming;
    if (!sane(&r->pose)) return false;
    scan_t *scan = h->kind == PEER_SCAN ? &r->scan : NULL;
    if (scan) {
        if (scan->projected != 1 ||
            scan->pose != h->index) return false;
        for (int k = 0; k < SCAN_NUM_FRAMES; ++k) {
            const scan_frame_t *f = &scan->frames[k];
            if (!(fabsf(f->dx) < 100 && fabsf(f->dy) < 100 &&
                  fabsf(f->dyaw) < 100)) return false;
        }
    }
    return slam_bridge_session() == session &&
        slam_bridge_import(session, members[i].id, h->session, h->index, h->sequence,
                           &r->pose, scan);
}

/* Drain a bounded batch even while waiting for an ACK. All state belongs
 * exclusively to this task. No bridge lock is held during network I/O. */
static bool receive_batch(const peer_header_t *waiting)
{
    for (int n = 0; n < 12; ++n) {
        struct sockaddr_in src = {0};
        socklen_t len = sizeof src;
        int got = recvfrom(fd, buffer.raw, sizeof buffer.raw, MSG_DONTWAIT,
                           (struct sockaddr *)&src, &len);
        if (got < 0) break;
        const peer_header_t *h = &buffer.packet.h;
        if (!peer_valid(h, got, sizeof(record_t), sizeof(slam_pose_t), GRAPH_MAX_POSES)
            || h->group != group_id || h->to != members[self].id) continue;
        int i = 0;
        while (i < member_count && members[i].id != h->from) ++i;
        if (i == member_count || src.sin_port != address[i].sin_port ||
            src.sin_addr.s_addr != address[i].sin_addr.s_addr) continue;
        link_state_t *l = &links[i];
        if (h->kind == PEER_QUERY) {
            peer_header_t reply = header(i, PEER_REPLY, h->sequence);
            reply.target = h->session;
            if (h->target == session && l->session == h->session &&
                h->epoch && h->epoch == links[0].session &&
                peer_sync(&token,h->generation) && h->verify_round) {
                if (self && i < self)
                    peer_verify(&token,h->generation,h->verify_round);
                reply.verify_round = h->verify_round;
            }
            status_fields(&reply);
            send_packet(i, &reply, sizeof reply);
            continue;
        }
        if (h->target != session) continue;
        if (h->kind == PEER_REPLY && h->sequence == l->challenge) {
            /* Only a fresh challenge response can switch an incarnation.
             * Old data, ACKs or delayed queries cannot roll back a session. */
            if (l->session != h->session) {
                memset(l, 0, sizeof *l);
                l->session = h->session;
                slam_bridge_peer_changed(h->from, h->session);
                if (i == 0) { token = (peer_turn_t){0}; }
            }
            if (h->epoch && h->epoch == links[0].session &&
                peer_sync(&token,h->generation) && verifying &&
                i == verify_peer && h->sequence == verifying &&
                h->verify_round == verified_round && h->session == tx.h.target) {
                confirmed = true;
                if (h->received == verified_round || (i && h->forwarded == verified_round) ||
                    peer_newer(h->received,verified_round))
                    token.forwarded = verified_round;
            }
            l->seen = now_ms();
            l->challenge = 0;
            continue;
        }
        if (l->session != h->session) continue;
        if (h->kind == PEER_ACK) {
            if (waiting && peer_ack_matches(waiting, h)) return true;
            continue;
        }
        if (h->kind == PEER_TOKEN) {
            if (!h->epoch || h->epoch != links[0].session ||
                (self && i >= self)) continue;
            if (!peer_accept(&token,h->generation,h->sequence,!self)) continue;
        } else if (h->kind == PEER_SCAN || h->kind == PEER_POSE) {
            int result = peer_fragment(&l->rx, &buffer.packet,
                                       (uint8_t *)&l->incoming, sizeof l->incoming);
            if (result == PEER_DROP) continue;
            if (result == PEER_COMPLETE) {
                if (!commit(i, h)) continue;
                l->rx.done = true;
            }
        } else continue;
        peer_header_t ack = *h;
        ack.kind = PEER_ACK;
        ack.from = h->to; ack.to = h->from;
        ack.session = session; ack.target = h->session;
        send_packet(i, &ack, sizeof ack);
    }
    return false;
}

static void query(int i, uint32_t round)
{
    if (!++request_id) ++request_id;
    links[i].challenge = request_id;
    peer_header_t q = header(i, PEER_QUERY, request_id);
    status_fields(&q);
    q.verify_round = round;
    send_packet(i,&q,sizeof q);
}

static void poll_peers(void)
{
    if (now_ms() < next_query) return;
    next_query = now_ms() + 1000;
    for (int i = 0; i < member_count; ++i) {
        if (i == self) continue;
        if (!verifying || i != verify_peer) query(i,0);
    }
}

static bool deliver(int i, size_t bytes)
{
    for (int attempt = 0; attempt < 3; ++attempt) {
        if ((tx.h.kind == PEER_TOKEN && (tx.h.generation != token.generation ||
            tx.h.sequence != token.round)) || session != slam_bridge_session() || tx.h.target != links[i].session)
            return false;
        send_packet(i, &tx, sizeof tx.h + bytes);
        int64_t deadline = now_ms() + 45;
        do {
            vTaskDelay(1);
            poll_peers();
            if (receive_batch(&tx.h)) return true;
        } while (now_ms() < deadline);
    }
    return false;
}

static bool publish(int i, uint16_t index, bool scan)
{
    if (!slam_bridge_export(session, index, &outgoing.pose,
                            scan ? &outgoing.scan : NULL)) return false;
    if (++revision == 0) ++revision;
    tx.h = header(i, scan ? PEER_SCAN : PEER_POSE, revision);
    tx.h.index = index;
    tx.h.size = scan ? sizeof outgoing : sizeof outgoing.pose;
    while (tx.h.offset < tx.h.size) {
        size_t n = tx.h.size - tx.h.offset;
        if (n > PEER_CHUNK) n = PEER_CHUNK;
        memcpy(tx.bytes, (uint8_t *)&outgoing + tx.h.offset, n);
        if (!deliver(i, n)) return false;
        tx.h.offset += n;
    }
    return true;
}

static bool online(int i)
{
    return links[i].session && now_ms() - links[i].seen < 3500;
}

static void take_turn(void)
{
    if (!self && !++token.round) ++token.round;
    uint32_t turn = token.round, gen = token.generation;
    /* One new scan and one rotating pose update per destination. An
     * unreachable receiver keeps its own cursor and cannot starve others. */
    for (int i = 0; i < member_count; ++i) {
        if (i == self) continue;
        if (!online(i)) continue;
        link_state_t *l = &links[i];
        if (l->next_scan < GRAPH_MAX_POSES && publish(i, l->next_scan, true))
            ++l->next_scan;
        if (l->next_scan && publish(i, l->next_pose, false))
            l->next_pose = (l->next_pose + 1) % l->next_scan;
        if (token.round != turn || token.generation != gen || session != slam_bridge_session()) return;
    }
    last_turn = now_ms();
    token.holding = 0;
    for (int k = self+1; k <= member_count; ++k) {
        int next = k == member_count ? 0 : k;
        if (next == self) { token.holding = 1; return; }
        if (!online(next)) continue;
        tx.h = header(next, PEER_TOKEN, turn);
        tx.h.epoch = links[0].session;
        tx.h.generation = gen;
        bool ack = deliver(next,0);
        if (token.generation != gen || token.round != turn ||
            session != slam_bridge_session()) return;
        if (ack) { token.forwarded = turn; return; }
        if (links[next].session != tx.h.target) return;
        verify_peer = next;
        verified_round = turn;
        confirmed = false;
        query(next,turn);
        verifying = links[next].challenge;
        int64_t deadline = now_ms()+45;
        do {
            vTaskDelay(1);
            receive_batch(NULL);
        } while (!confirmed && now_ms()<deadline);
        verifying = 0;
        if (!confirmed || token.forwarded == turn || token.round != turn ||
            token.generation != gen || session != slam_bridge_session()) return;
        /* Confirmed negative. Only higher members can be bypassed.
         * If the leader missed the return, wait for leader recovery. */
    }
}

void cslam_task(void *arg)
{
    (void)arg;
    if (member_count < 2) {
        ESP_LOGI("cslam", "Solo mapping group");
        vTaskDelete(NULL);
        return;
    }
    links = heap_caps_calloc(member_count, sizeof *links, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!links) {
        ESP_LOGE("cslam", "Insufficient PSRAM for peer buffers");
        vTaskDelete(NULL);
        return;
    }
    for (int i = 0; i < member_count; ++i) {
        if (members[i].id == CONFIG_DRONE_ID) self = i;
        address[i].sin_family = AF_INET;
        address[i].sin_port = htons(CONFIG_NANOSLAM_CSLAM_PORT);
        inet_pton(AF_INET, members[i].ip, &address[i].sin_addr);
    }
    for (;;) {
        while (!wifi_is_connected() || !slam_bridge_session())
            vTaskDelay(pdMS_TO_TICKS(200));
        fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (fd < 0 || bind(fd, (struct sockaddr *)&address[self],
                           sizeof address[self]) != 0) {
            if (fd >= 0) close(fd);
            ESP_LOGW("cslam", "Cannot bind peer port. Check station address and roster");
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        while (wifi_is_connected() && slam_bridge_session()) {
            uint32_t current = slam_bridge_session();
            if (session != current) {
                memset(links, 0, member_count * sizeof *links);
                session = current;
                links[self].session = session;
                revision = 0;
                request_id = nonce();
                token = (peer_turn_t){.generation=!self,.holding=!self};
                last_turn = now_ms();
                next_query = 0;
            }
            poll_peers();
            receive_batch(NULL);
            int64_t elapsed = now_ms() - last_turn;
            /* Allow a full ring of bounded retry windows before recovery. */
            if (!self && !token.holding && elapsed > 1000 + member_count * member_count * 600)
            {
                peer_sync(&token,token.generation+1u ? token.generation+1u : 1u);
                token.holding = 1;
            }
            if (token.holding && elapsed >= 100) take_turn();
            vTaskDelay(1);
        }
        close(fd);
    }
}
#endif
