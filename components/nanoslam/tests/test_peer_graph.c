/* Standalone host regression. Link the same component sources as test_nanoslam.c. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "slam.h"

static scan_t scan, empty;
static float x[GRAPH_MAX_POSES][3];

static void solve(unsigned attempts, unsigned active) {
    slam_report_t report;
    assert(slam_optimize(x, &report) == slam_graph_pose_count());
    assert(report.solved);
    assert(report.peer_attempts == attempts && report.peer_accepted == active);
    const uint8_t *kinds;
    const constraint *edges;
    size_t count = slam_last_constraints(&edges, &kinds);
    unsigned peers = 0;
    for (size_t i = 0; i < count; i++) {
        if (kinds[i] != SLAM_CONSTRAINT_PEER) continue;
        assert(edges[i].fromIdx == 2 && edges[i].toIdx == 0);
        peers++;
    }
    assert(peers == active);
}

static void fixed_target_tests(void) {
    /* One external pose rotates and translates the whole straight track. */
    float track[] = {0,0,0, 1,0,0, 2,0,0};
    float a = 0.1f;
    constraint end = {2, LS_FIXED_TARGET, {2*cosf(a)+.1f, 2*sinf(a), a}};
    assert(ls_slam(track, NULL, &end, 3, 1));
    for (int i=0;i<3;++i) {
        assert(fabsf(track[3*i] - (.1f+i*cosf(a))) < .001f);
        assert(fabsf(track[3*i+1] - i*sinf(a)) < .001f);
        assert(fabsf(track[3*i+2] - a) < .001f);
    }
    /* Symmetric conflicting targets should balance, regardless of order. */
    constraint pair[] = {{1, LS_FIXED_TARGET, {1.1f,0,0}},
                         {1, LS_FIXED_TARGET, {.9f,0,0}}};
    float line[] = {0,0,0, 1,0,0};
    assert(ls_slam(line, NULL, pair, 2, 2));
    assert(fabsf(line[3]-1.f)<.001f);
    float wrap[] = {0,0,3.13f, 0,0,3.13f};
    constraint crossing = {1, LS_FIXED_TARGET, {0,0,-3.13f}};
    assert(ls_slam(wrap, NULL, &crossing, 2, 1));
    assert(fabsf(wrap[2]-3.1531853f)<.001f);
}

int main(void) {
    fixed_target_tests();
    assert(slam_graph_init());
    slam_graph_reset();
    slam_peer_reset(3);
    slam_set_icp_method(SLAM_ICP_POINT_TO_POINT);
    scan_set_columns(8);
    for (int f = 0; f < SCAN_NUM_FRAMES; f++)
        for (int d = 0; d < SCAN_NUM_DIRS; d++)
            for (int k = 0; k < SCAN_NUM_COLS; k++)
                scan.frames[f].dists[d][k] = 900 + 100 * d + 23 * k;
    slam_pose_t start = {10, 20, 0}, local = {12, 20, 0}, peer = local;
    assert(slam_graph_add(&start, &start, &empty) == 0);
    assert(slam_graph_add(&start, &start, &empty) == 1);
    assert(!slam_peer_scan_ref(3, 1, 0, 0, &peer, &scan));
    assert(!slam_peer_scan_ref(4, 1, 0, 0, &peer, &scan));
    assert(!slam_peer_scan_ref(0, 1, GRAPH_MAX_POSES, 0, &peer, &scan));
    assert(slam_peer_scan_ref(0, 1, 0, 0, &peer, &scan));
    assert(!slam_peer_scan_ref(0, 2, 0, 0, &peer, &scan));
    solve(0, 0); /* remote arrives first, both local nodes are far away */
    assert(slam_graph_add(&local, &local, &scan) == 2);
    solve(1, 1);
    assert(slam_peer_scan_ref(0, 1, 0, 0, &peer, &scan));
    solve(0, 1);
    /* Fill the recent reference list. Retain the measurement, apply the newer pose once. */
    for (unsigned i = 0; i < GRAPH_MAX_POSES; i++)
        assert(slam_peer_scan_ref(1, 9, i, 0, &start, &empty));
    peer.x += 0.1f;
    assert(slam_peer_pose(0, 1, 0, 2, &peer));
    assert(slam_peer_pose(0, 1, 0, 1, &local));
    solve(GRAPH_MAX_POSES, 1);
    assert(x[2][0] > local.x + 0.05f && x[2][0] < peer.x + 0.001f);
    assert(fabsf(x[0][0] - (start.x + .1f)) < .001f);
    float corrected = x[2][0];
    slam_commit_poses(x, 3);
    solve(0, 1);
    assert(fabsf(x[2][0] - corrected) < 0.001f);
    slam_pose_t raw;
    assert(slam_graph_get_odom(2, &raw) && raw.x == local.x);
    peer.x += 5;
    assert(slam_peer_pose(0, 1, 0, 3, &peer));
    solve(0, 0); /* implausible revision */
    slam_peer_forget(0);
    assert(slam_peer_pose(0, 2, 0, 1, &local));
    assert(slam_peer_scan_ref(0, 2, 0, 0, &peer, &scan)); /* stale scan pose */
    solve(GRAPH_MAX_POSES + 1, 1); /* all 64 surviving records plus the replacement peer */
    slam_peer_reset(3);
    solve(0, 0);
    /* A peer observed the location long before we arrived. The remaining
     * 127 scans are out of range. Reusing one immutable scan is intentional. */
    slam_pose_t far = {100,100,0};
    assert(slam_peer_scan_ref(0,1,0,0,&local,&scan));
    for (unsigned i=1;i<128;i++)
        assert(slam_peer_scan_ref(i/64,1,i%64,0,&far,&empty));
    solve(1,1);
    slam_peer_forget(0);
    solve(0,0);
    /* 25 members. Only the first and last peer records are close.
     * One factor is allowed per local pose. Removing the last peer
     * must expose the oldest valid reference again. */
    slam_peer_reset(24);
    for (unsigned id = 0; id < 24; ++id) {
        for (unsigned k = 0; k < GRAPH_MAX_POSES; ++k) {
            bool close = (id == 0 && k == 0) || (id == 23 && k == GRAPH_MAX_POSES-1);
            assert(slam_peer_scan_ref(id, 1, k, 0, close ? &local : &far,
                                      close ? &scan : &empty));
        }
    }
    solve(1, 1);
    slam_peer_forget(23);
    solve(1, 1);
    slam_peer_forget(0);
    solve(0, 0);
    slam_peer_reset(24);
    solve(0, 0);
    puts("ordered peer graph tests passed");
    return 0;
}
