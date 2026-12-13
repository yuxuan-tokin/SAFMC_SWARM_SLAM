#pragma once
#include "clock_sync.h"
typedef struct { float q[4], x, y; } motion_pose_t;
typedef struct { uint32_t ms; float v[4]; } motion_sample_t;
typedef struct { motion_sample_t samples[32]; unsigned count, next; } motion_track_t;
typedef struct { motion_track_t attitude, position; } motion_history_t;
void motion_push(motion_track_t *track, uint32_t ms, const float v[4]);
bool motion_lookup(const motion_history_t *h, int64_t px4_us, motion_pose_t *out);
int64_t motion_measurement_us(uint64_t negative, uint64_t ready, uint32_t period,
                              uint32_t integration, bool changed, clock_sync_status_t sync);
