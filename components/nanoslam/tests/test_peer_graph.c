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

int main(void) {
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
    assert(!slam_peer_scan(3, 1, 0, 0, &peer, &scan));
    assert(!slam_peer_scan(4, 1, 0, 0, &peer, &scan));
    assert(!slam_peer_scan(0, 1, GRAPH_MAX_POSES, 0, &peer, &scan));
    assert(slam_peer_scan(0, 1, 0, 0, &peer, &scan));
    assert(!slam_peer_scan(0, 2, 0, 0, &peer, &scan));
    solve(0, 0); /* remote arrives first, both local nodes are far away */
    assert(slam_graph_add(&local, &local, &scan) == 2);
    solve(1, 1);
    assert(slam_peer_scan(0, 1, 0, 0, &peer, &scan));
    solve(0, 1);
    /* Evict all raw scans. Retain the measurement, apply the newer pose once. */
    for (unsigned i = 0; i < GRAPH_MAX_POSES; i++)
        assert(slam_peer_scan(1, 9, i, 0, &start, &empty));
    peer.x += 0.1f;
    assert(slam_peer_pose(0, 1, 0, 2, &peer));
    assert(slam_peer_pose(0, 1, 0, 1, &local));
    solve(GRAPH_MAX_POSES, 1);
    assert(x[2][0] > local.x + 0.05f && x[2][0] < peer.x + 0.001f);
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
    assert(slam_peer_scan(0, 2, 0, 0, &peer, &scan)); /* stale scan pose */
    solve(GRAPH_MAX_POSES, 1);
    slam_peer_reset(3);
    solve(0, 0);
    puts("ordered peer graph tests passed");
    return 0;
}
