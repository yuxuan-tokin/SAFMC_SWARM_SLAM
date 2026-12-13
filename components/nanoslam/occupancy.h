#pragma once
#include "slam_graph.h"
/* 32 m square in group NED coordinates. Row zero is south. */
#define GRID_SIDE 640
#define GRID_CM 5
#define GRID_MIN_N (-16)
#define GRID_MIN_E (-16)
#define GRID_SIZE (GRID_SIDE * GRID_SIDE)
#define GRID_BYTES (GRID_SIZE / 4)
typedef struct {
    int8_t score[GRID_SIZE]; /* units of 0.05 log odds */
    uint16_t stamp[GRID_SIZE];
    uint8_t walls[GRID_SIZE / 8];
} occupancy_t;
void occupancy_begin(occupancy_t *g, bool second);
void occupancy_add(occupancy_t *g, unsigned key, const slam_pose_t *p, const scan_t *scan, bool second);
void occupancy_pack(const occupancy_t *g, uint8_t *image);
