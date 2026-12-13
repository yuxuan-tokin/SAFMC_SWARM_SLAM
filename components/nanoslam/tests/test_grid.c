#include "occupancy.h"
#include "group_roster.h"
#include <assert.h>
#include <stdio.h>
static occupancy_t g;
static scan_t scan;
static uint8_t image[GRID_BYTES];
static int cell(int north) {
    int i=(320+north)*GRID_SIDE+320;
    return (image[i/4]>>(2*(i%4)))&3;
}
int main(void) {
    member_t roster[25]={0}, group[25];
    for (int i=0;i<25;++i) {
        roster[i].id=30-i;
        roster[i].group=i%3;
    }
    assert(select_group(roster,25,0,group)==9);
    assert(group[0].id==6 && group[8].id==30);
    assert(select_group(roster,25,1,group)==8);
    for (int i=0;i<8;++i) assert(group[i].group==1 && group[i].id==8+3*i);
    assert(select_group(roster,25,42,group)==0);
    scan.projected=1;
    for (int k=0;k<5;++k) {
        for (int d=0;d<8;++d) scan_invalidate_sensor(&scan.frames[k],d);
        scan.frames[k].xy[0][0]=(scan_xy_t){1010,0};
        scan.frames[k].xy[0][1]=(scan_xy_t){INT16_MAX,0};
    }
    slam_pose_t pose={.x=.01f,.y=.01f};
    occupancy_begin(&g,false);
    occupancy_add(&g,1,&pose,&scan,false);
    occupancy_add(&g,1,&pose,&scan,false);
    occupancy_pack(&g,image);
    assert(cell(20)==2 && cell(10)==0 && cell(21)==0);
    assert(g.score[320*640+320]==-8);
    occupancy_begin(&g,true);
    for(int k=1;k<=4;++k) occupancy_add(&g,k,&pose,&scan,true);
    occupancy_pack(&g,image);
    assert(cell(10)==1 && cell(20)==2 && cell(25)==0);
    pose.x=2.01f;
    occupancy_begin(&g,false);
    occupancy_add(&g,1,&pose,&scan,false);
    occupancy_pack(&g,image);
    assert(cell(20)==0 && cell(60)==2);
    puts("grid tests passed");
}
