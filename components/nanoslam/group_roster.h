#pragma once
#include "slam_graph.h"
typedef struct { int id; const char *ip; slam_pose_t start; int group; } member_t;

/* Input IDs/IPs have already been validated. Token order is independent
 * of the order in which operators entered the roster. */
static inline int select_group(const member_t *roster,int n,int group,member_t *out) {
    int count=0;
    for (int i=0;i<n;++i) {
        if (roster[i].group!=group) continue;
        int j=count++;
        while (j && out[j-1].id>roster[i].id) {
            out[j]=out[j-1];
            --j;
        }
        out[j]=roster[i];
    }
    return count;
}
