#include <assert.h>
#include <math.h>
#include "motion_history.h"
#include "scan.h"
int main(void) {
    motion_history_t h = {0};
    motion_pose_t p;
    float a[4] = {1}, b[4] = {-1}, x[4] = {0}, y[4] = {2};
    motion_push(&h.attitude, 100, a);
    motion_push(&h.attitude, 150, b);
    motion_push(&h.position, 100, x);
    motion_push(&h.position, 150, y);
    assert(motion_lookup(&h, 125000, &p) && p.x == 1 && p.q[0] == 1);
    assert(!motion_lookup(&h, 160000, &p));
    int16_t d[64];
    uint8_t status[64] = {0};
    for (int i=0;i<64;i++) { d[i]=1000; if(i<16) status[i]=5; }
    scan_frame_t f={0};
    scan_project_sensor(&f,0,8,d,status,a,0,0,0);
    assert(f.xy[0][3].x == INT16_MIN);
    float q[4]={cosf(.174533f),0,sinf(.174533f),0};
    scan_project_sensor(&f,0,8,d,status,q,0,0,0);
    assert(f.xy[0][3].x > 1050 && f.xy[0][3].x < 1090);
    // A board two metres from the lens should stay flat across columns.
    for (int i = 0; i < 64; ++i) {
        d[i] = 2000;
        status[i] = 5;
    }
    for (int side = 4; side <= 8; side += 4) {
        scan_project_sensor(&f, 0, side, d, status, a, 0, 0, 0);
        for (int col = 0; col < side; ++col)
            assert(fabsf(f.xy[0][col].x - 2039.f) <= 2.f);
    }
    return 0;
}
