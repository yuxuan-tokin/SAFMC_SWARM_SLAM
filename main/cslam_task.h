#pragma once
#include "slam_graph.h"

#define CSLAM_TASK_STACK 6144
#define CSLAM_TASK_PRIORITY 1
#define CSLAM_TASK_CORE 0

uint8_t cslam_group(void);
bool cslam_start_pose(uint8_t id, slam_pose_t *out);
void cslam_task(void *arg);

bool cslam_is_first(void);
