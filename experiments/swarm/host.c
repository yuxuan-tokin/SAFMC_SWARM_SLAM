// Host bindings for the same C scan, graph, peer and occupancy routines as the ESP.
#include "slam.h"
#include "occupancy.h"
#include "motion_history.h"
#include <math.h>
#include <string.h>
#include <assert.h>

typedef struct { slam_pose_t pose; scan_t scan; } Record;
static Record records[3][GRAPH_MAX_POSES];
static occupancy_t grid;
static int self;
static float result[GRAPH_MAX_POSES][3];
static slam_pose_t correction;
static motion_history_t history;
static scan_t scan;
static motion_pose_t origin;

int initialize(int id) {
    self = id;
    memset(records,0,sizeof(records));
    float angles[8];
    for (int s=0; s<8; ++s) angles[s]=(1-s)*M_PI/4;
    scan_set_geometry(angles,.037);
    scan_set_columns(8);
    slam_set_icp_method(SLAM_ICP_POINT_TO_LINE);
    if (!slam_graph_init()) return 0;
    slam_graph_reset();
    slam_peer_reset(id);
    correction=(slam_pose_t){0};
    return sizeof(Record);
}

void project(int k, int f, int s, int us, int snapshot_us, int16_t *depth, uint8_t *status,
             int *ms, float samples[][6]) {
    if (!s && !f) {
        memset(&scan,0,sizeof(scan));
        scan.projected=1;
        scan.pose=k;
    }
    memset(&history,0,sizeof(history));
    for (int j=0;j<4;j++) {
        motion_push(&history.position,ms[j],samples[j]);
        motion_push(&history.attitude,ms[j],samples[j]+2);
    }
    scan_frame_t *frame=&scan.frames[f];
    motion_pose_t current,measured;
    assert(motion_lookup(&history,snapshot_us,&current));
    if (!f && !s) origin=current;
    frame->dx=current.x-origin.x;
    frame->dy=current.y-origin.y;
    scan_invalidate_sensor(frame,s);
    if (motion_lookup(&history,us,&measured))
        scan_project_sensor(frame,s,8,depth,status,measured.q,0,
                            measured.x-current.x,measured.y-current.y);
}

int add_node(int k) {
    float c=cosf(correction.yaw), s=sinf(correction.yaw);
    slam_pose_t raw={origin.x,origin.y,0};
    slam_pose_t pose={correction.x+c*raw.x-s*raw.y,
                      correction.y+s*raw.x+c*raw.y,correction.yaw};
    records[self][k]=(Record){pose,scan};
    return slam_graph_add(&pose,&raw,&scan);
}

int solve(int count,int final,int *stats) {
    slam_report_t report={0};
    size_t n=slam_optimize(result,&report);
    Record *last=&records[self][count-1];
    if (!report.solved || n!=count) return 0;
    float *end=result[count-1];
    if (!final && hypotf(end[0]-last->pose.x,end[1]-last->pose.y)>.5f) return 0;
    slam_commit_poses(result,n);
    for (int j=0;j<count;j++) slam_graph_get_pose(j,&records[self][j].pose);
    correction.yaw=end[2];
    float c=cosf(end[2]),s=sinf(end[2]);
    correction.x=end[0]-c*origin.x+s*origin.y;
    correction.y=end[1]-s*origin.x-c*origin.y;
    stats[0]=report.peer_accepted;
    stats[1]=report.loop_accepted;
    return 1;
}

void export_node(int k,Record *out) { *out=records[self][k]; }

int receive(int owner,int k,int rev,Record *r,int update) {
    records[owner][k]=*r;
    if (owner>self) return 1;
    if (update) return slam_peer_pose(owner,1,k,rev,&r->pose);
    return slam_peer_scan(owner,1,k,rev,&r->pose,&r->scan);
}

void render(int count,int shared,unsigned char *out) {
    for (int pass=0;pass<2;pass++) {
        occupancy_begin(&grid,pass);
        for (int id=0;id<3;id++) {
            if (!shared && id!=self) continue;
            for (int k=0;k<count;k++) {
                Record *r=&records[id][k];
                occupancy_add(&grid,1+id*GRAPH_MAX_POSES+k,&r->pose,&r->scan,pass);
            }
        }
    }
    occupancy_pack(&grid,out);
}
typedef struct {double x,y,z;} vec;
static vec rotate(vec v,double r,double p){
    double y=cos(r)*v.y-sin(r)*v.z,z=sin(r)*v.y+cos(r)*v.z;
    return (vec){cos(p)*v.x+sin(p)*z,y,-sin(p)*v.x+cos(p)*z};
}


static double box_ray(vec o,vec v,const double *wall,double limit){
    double position[]={o.x,o.y,o.z}, direction[]={v.x,v.y,v.z};
    double lower[]={wall[0],wall[2],-wall[4]}, upper[]={wall[1],wall[3],0};
    double enter=0,leave=limit;
    for(int j=0;j<3;j++){
        if(fabs(direction[j])<1e-9){
            if(position[j]<lower[j] || position[j]>upper[j])return limit;
            continue;
        }
        double a=(lower[j]-position[j])/direction[j], b=(upper[j]-position[j])/direction[j];
        enter=fmax(enter,fmin(a,b));leave=fmin(leave,fmax(a,b));
    }
    return leave>=enter?enter:limit;
}
static double cylinder_ray(vec o,vec v,double n,double e,double radius,double height,double limit){
    double x=o.x-n,y=o.y-e,a=v.x*v.x+v.y*v.y,b=x*v.x+y*v.y;
    double disc=b*b-a*(x*x+y*y-radius*radius);
    if(a>1e-10 && disc>=0){
        double t=(-b-sqrt(disc))/a,z=o.z+t*v.z;
        if(t>=0 && t<limit && z>=-height && z<=0)limit=t;
    }
    if(v.z>0 && o.z<-height){
        double t=(-height-o.z)/v.z;
        if(t<limit && pow(x+t*v.x,2)+pow(y+t*v.y,2)<=radius*radius)limit=t;
    }
    return limit;
}

static double range(vec o,vec v,double walls[][5],int nw,double pillars[][2],int np){

    double t=4;
    for(int i=0;i<nw;i++)t=box_ray(o,v,walls[i],t);
    for(int i=0;i<np;i++){
        t=cylinder_ray(o,v,pillars[i][0],pillars[i][1],.15,2,t);
        t=cylinder_ray(o,v,pillars[i][0],pillars[i][1],.25,.15,t);
    }
    if(v.z>0 && -o.z/v.z<t){t=-o.z/v.z;}
    return t;

}
void cast(double *state,int sensor,double walls[][5],int nw,double pillars[][2],int np,
          double *noise,int16_t *depth,uint8_t *status) {
    double yaw=(1-sensor)*M_PI/4, radius=sensor%2?.039:.0335;
    double roll=state[2],pitch=state[3];
    vec o=rotate((vec){radius*cos(yaw),radius*sin(yaw),-.028},roll,pitch);
    o.x+=state[0];
    o.y+=state[1];
    o.z-=1;
    for (int j=0;j<64;j++) {
        double a=(3.5-j%8)*M_PI/32,b=(3.5-j/8)*M_PI/32;
        vec v=rotate((vec){cos(yaw+a)*cos(b),sin(yaw+a)*cos(b),sin(b)},roll,pitch);
        double t=range(o,v,walls,nw,pillars,np);
        depth[j]=lround(1000*t*cos(a)*cos(b)+noise[j]);
        status[j]=t>=4?255:5;
    }
}
