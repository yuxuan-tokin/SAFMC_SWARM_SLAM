/* Same corner, two noisy scans. A change of map axes must preserve both
 * sequential and peer measurements, including voxel selection. */
#include "slam.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static scan_t scans[2];
static float poses[GRAPH_MAX_POSES][3];

static void run(float yaw, float z[2][3]) {
    slam_graph_reset();
    slam_peer_reset(1);
    slam_pose_t a = {1, 2, yaw};
    slam_pose_t b = {1 + .04f*cosf(yaw), 2 + .04f*sinf(yaw), yaw};
    assert(slam_graph_add(&a, &a, &scans[0]) == 0);
    assert(slam_graph_add(&b, &b, &scans[1]) == 1);
    assert(slam_peer_scan_ref(0, 1, 0, 1, &a, &scans[0]));
    slam_report_t report;
    assert(slam_optimize(poses, &report) == 2);
    assert(report.solved && report.sequential_accepted == 1 && report.peer_accepted == 1);
    const constraint *edges;
    const uint8_t *kinds;
    assert(slam_last_constraints(&edges, &kinds) == 2);
    for (int i=0; i<2; i++) memcpy(z[i], edges[i].z, sizeof z[i]);
}

int main(void) {
    assert(slam_graph_init());
    slam_set_icp_method(SLAM_ICP_POINT_TO_LINE);
    scan_set_columns(8);
    for (int k=0; k<2; k++) {
        scans[k].projected = 1;
        for (int f=0; f<5; f++) for (int j=0; j<64; j++) {
            int t = (j%32)*41 - 630 + 3*f;
            int d = 1004 + ((j*7 + f*3 + k*5)%13);
            scan_xy_t *p = &scans[k].frames[f].xy[j/8][j%8];
            p->x = (j<32 ? t : d) - 40*k;
            p->y = j<32 ? d : t;
        }
    }
    float base[2][3], rotated[2][3];
    run(0, base);
    run(.52f, rotated);
    for (int i=0; i<2; i++) for (int j=0; j<3; j++)
        assert(fabsf(base[i][j]-rotated[i][j]) < 1e-5f);
    return 0;
}
