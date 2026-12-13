#include "occupancy.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static int index_of(int x, int y) {
    return (unsigned)x < GRID_SIDE && (unsigned)y < GRID_SIDE ? y*GRID_SIDE+x : -1;
}

void occupancy_begin(occupancy_t *g, bool second) {
    memset(g->walls, 0, sizeof g->walls);
    if (second) {
        for (int i=0; i<GRID_SIZE; ++i) {
            if (g->score[i] <= 0) continue;
            for (int dy=-1; dy<=1; ++dy)
                for (int dx=-1; dx<=1; ++dx) {
                    int j=index_of(i%GRID_SIDE+dx,i/GRID_SIDE+dy);
                    if (j>=0) g->walls[j/8] |= 1u<<(j%8);
                }
        }
    }
    memset(g->stamp, 0, sizeof g->stamp);
    memset(g->score, 0, sizeof g->score);
}

/* All hit endpoints are processed before any free evidence for this scan. */
static void vote(occupancy_t *g, int i, unsigned key, int change) {
    if (i<0 || g->stamp[i]==key) return;
    g->stamp[i]=key;
    int v=g->score[i]+change;
    g->score[i]=v>100 ? 100 : v < -100 ? -100 : v;
}

static void ray(occupancy_t *g, unsigned key, int x, int y, int u, int v, bool clear) {
    int dx=abs(u-x), dy=-abs(v-y), sx=x<u?1:-1, sy=y<v?1:-1;
    int err=dx+dy, previous=-1;
    for (;;) {
        int i=index_of(x,y);
        if (clear && i>=0 && (g->walls[i/8] & (1u<<(i%8)))) return;
        vote(g,previous,key,-8);
        if (x==u && y==v) {
            if (clear) vote(g,i,key,-8);
            return;
        }
        previous=i;
        int twice=2*err;
        if (twice>=dy) {err+=dy; x+=sx;}
        if (twice<=dx) {err+=dx; y+=sy;}
    }
}

void occupancy_add(occupancy_t *g, unsigned key, const slam_pose_t *p, const scan_t *scan, bool second) {
    if (!scan->projected || !key || key>UINT16_MAX) return;
    float c=cosf(p->yaw), s=sinf(p->yaw);
    for (int pass=0; pass<2; ++pass) {
        for (int k=0; k<SCAN_NUM_FRAMES; ++k) {
            const scan_frame_t *f=&scan->frames[k];
            float n=(p->x+c*f->dx-s*f->dy-GRID_MIN_N)*100/GRID_CM;
            float e=(p->y+s*f->dx+c*f->dy-GRID_MIN_E)*100/GRID_CM;
            float a=cosf(p->yaw+f->dyaw)/(10*GRID_CM), b=sinf(p->yaw+f->dyaw)/(10*GRID_CM);
            if (!(fabsf(n)<GRID_SIDE+100 && fabsf(e)<GRID_SIDE+100 && isfinite(a) && isfinite(b))) continue;
            for (int d=0; d<SCAN_NUM_DIRS; ++d) {
                float ox=f->origins[d][0], oy=f->origins[d][1];
                for (int j=0; j<SCAN_NUM_COLS; ++j) {
                    scan_xy_t q=f->xy[d][j];
                    bool clear=q.x==INT16_MAX;
                    if (q.x==INT16_MIN || (clear && (!second || !pass))) continue;
                    float x=q.x, y=q.y;
                    if (clear) {
                        x=ox+SCAN_MAX_VALID_MM*cosf(q.y*.001f);
                        y=oy+SCAN_MAX_VALID_MM*sinf(q.y*.001f);
                    }
                    if (fabsf(x)>2800 || fabsf(y)>2800) continue;
                    int u=floorf(e+b*x+a*y), v=floorf(n+a*x-b*y);
                    if (!pass) vote(g,index_of(u,v),key,17);
                    else ray(g,key,floorf(e+b*ox+a*oy),floorf(n+a*ox-b*oy),u,v,clear);
                }
            }
        }
    }
}

void occupancy_pack(const occupancy_t *g, uint8_t *image) {
    memset(image,0,GRID_BYTES);
    for (int i=0;i<GRID_SIZE;++i) {
        /* logistic(0.65) inverse = .619; inverse(.196) = -1.411 */
        unsigned value=g->score[i]>=13 ? 2 : g->score[i]<=-29 ? 1 : 0;
        image[i/4] |= value << (2*(i%4));
    }
}

