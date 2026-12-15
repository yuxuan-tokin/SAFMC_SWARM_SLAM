#pragma once
#include "occupancy.h"
void grid_start(uint8_t group);
void grid_reset(void);
void grid_forget(uint8_t id);
bool grid_store(uint8_t id, uint16_t index, const slam_pose_t *pose, const scan_t *scan, const scan_t **stored);
void grid_correct(void);
/* North/east indexed 2-bit cells, four per byte, low bits first. */
bool grid_read(uint8_t image[GRID_BYTES]);
