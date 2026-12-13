/*
 * Copyright (C) 2023 ETH Zurich
 * All rights reserved.
 *
 * This software may be modified and distributed under the terms
 * of the GPL-3.0 license.  See components/nanoslam/README.md.
 *
 * Adapted from ETH-PBL/NanoSLAM via Duncan Lau's ESP32-S3 port
 * (SLAM-SAFMC combine_2). Modified for the UREX nus_flight_app.
 */

#include "scan.h"

#include <math.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef M_PI_4
#define M_PI_4 (M_PI / 4.0)
#endif

static float s_sensor_yaw[SCAN_NUM_DIRS];
static float s_sensor_offset_m = 0.025f;
static bool s_geometry_set = false;
static int s_cols = SCAN_NUM_COLS;

void scan_set_columns(int columns) {
    s_cols = (columns == 4) ? 4 : SCAN_NUM_COLS;
}

int scan_get_columns(void) { return s_cols; }

void scan_set_geometry(const float sensor_yaw_rad[SCAN_NUM_DIRS], float sensor_offset_m) {
    for (int k = 0; k < SCAN_NUM_DIRS; k++) {
        s_sensor_yaw[k] = sensor_yaw_rad[k];
    }
    s_sensor_offset_m = sensor_offset_m;
    s_geometry_set = true;
}

static float sensor_yaw(int dir) {
    if (s_geometry_set) return s_sensor_yaw[dir];
    /* Duncan's layout: sensors counter-clockwise, sensor 0 at the nose. */
    return -(float)dir * (2.0f * (float)M_PI / SCAN_NUM_DIRS);
}

void scan_extract_points(const scan_t *scan, float x, float y, float yaw,
                         icp_points_t *points) {
    const float step = -((float)M_PI_4) / (float)s_cols;

    points->num = 0;

    for (int frame = 0; frame < SCAN_NUM_FRAMES; frame++) {

        float frame_x = x + scan->frames[frame].dx;
        float frame_y = y + scan->frames[frame].dy;
        float frame_yaw = yaw + scan->frames[frame].dyaw;

        if (scan->projected == 1) {
            const scan_frame_t *f = &scan->frames[frame];
            frame_x = x + cosf(yaw)*f->dx - sinf(yaw)*f->dy;
            frame_y = y + sinf(yaw)*f->dx + cosf(yaw)*f->dy;
            float c = cosf(frame_yaw)*.001f, s = sinf(frame_yaw)*.001f;
            for (int d = 0; d < SCAN_NUM_DIRS; ++d)
                for (int j = 0; j < s_cols; ++j) {
                    scan_xy_t p = f->xy[d][j];
                    if (p.x == INT16_MIN || p.x == INT16_MAX) continue;
                    points->items[points->num++] = (icp_point_t){
                        .x = frame_x + c*p.x - s*p.y, .y = frame_y + s*p.x + c*p.y};
                }
            continue;
        }
        for (int dir = 0; dir < SCAN_NUM_DIRS; dir++) {

            /* NED yaw is clockwise-positive */
            float dir_yaw = frame_yaw + sensor_yaw(dir);

            /* Column 0 is the most clockwise column (+19.7 deg for 8x8,
             * +16.9 deg for 4x4) */
            float angle = -(float)(s_cols / 2) * step + step / 2.0f;
            for (int col = 0; col < s_cols; angle += step, col++) {

                int16_t measurement = scan->frames[frame].dists[dir][col];
                if (measurement < SCAN_MIN_VALID_MM || measurement > SCAN_MAX_VALID_MM)
                    continue;

                /* Radial ToF beam projection */
                float range = (float)measurement / 1000.0f;
                float dist_x = range * cosf(angle) + s_sensor_offset_m;
                float dist_y = range * sinf(angle);

                icp_point_t p = {
                    .x = frame_x + dist_x * cosf(dir_yaw) - dist_y * sinf(dir_yaw),
                    .y = frame_y + dist_x * sinf(dir_yaw) + dist_y * cosf(dir_yaw),
                };
                points->items[points->num++] = p;
            }
        }
    }
}

static int compare_int16(const void *a, const void *b) {
    return (*(const int16_t *)a - *(const int16_t *)b);
}

int scan_reduce_frame(const int16_t distance_mm[SCAN_ZONES],
                      const uint8_t target_status[SCAN_ZONES],
                      int side,
                      int16_t measurements[SCAN_NUM_COLS]) {
    if (side != 4) side = 8;
    int rejected = 0;
    scan_invalidate_dists(measurements);
    for (int col = 0; col < side; col++) {
        int16_t rows[4];
        uint8_t num_rows = 0, num_beyond = 0;
        /* Centre rows (~+-11 deg about horizontal): rows 2-5 of 8x8 as in the
         * ETH original, rows 1-2 of 4x4. The outer rows hit the floor/ceiling
         * at cruise altitude and produced rings of fake obstacles. */
        for (int row = side / 4; row < 3 * side / 4; row++) {
            int idx = row * side + col;
            uint8_t status = target_status[idx];
            int16_t dist = distance_mm[idx];
            /* Status 5 = valid, 9 = valid with weak signal. */
            if ((status == 5 || status == 9) && dist >= SCAN_MIN_VALID_MM &&
                dist <= SCAN_MAX_VALID_MM) {
                rows[num_rows++] = dist;
            } else if (status == 255 ||
                       ((status == 5 || status == 9) && dist > SCAN_MAX_VALID_MM)) {
                /* 255 = no target detected */
                num_beyond++;
            }
        }

        if (num_rows == 0) {
            /* Nothing within range in enough rows: free space for the map,
             * ignored by ICP (below SCAN_MIN_VALID_MM) */
            measurements[col] = (num_beyond >= SCAN_MIN_ROWS) ? SCAN_NO_TARGET : -1;
            continue;
        }

        qsort(rows, num_rows, sizeof(int16_t), compare_int16);
        if (num_rows < SCAN_MIN_ROWS ||
            rows[num_rows - 1] - rows[0] > SCAN_MAX_ROW_SPREAD_MM) {
            measurements[col] = -1;
            rejected++;
            continue;
        }
        if (num_rows & 1) {
            measurements[col] = rows[num_rows >> 1];
        } else {
            measurements[col] =
                (int16_t)((rows[num_rows >> 1] + rows[(num_rows >> 1) - 1]) >> 1);
        }
    }
    return rejected;
}

void scan_invalidate_dists(int16_t dists[SCAN_NUM_COLS]) {
    for (int j = 0; j < SCAN_NUM_COLS; j++) {
        dists[j] = -1;
    }
}

int scan_count_valid(const scan_t *scan) {
    int n = 0;
    for (int i = 0; i < SCAN_NUM_FRAMES; i++)
        for (int dir = 0; dir < SCAN_NUM_DIRS; dir++)
            for (int col = 0; col < SCAN_NUM_COLS; col++)
                if (scan->projected == 1) {
                    int16_t x = scan->frames[i].xy[dir][col].x;
                    if (col < s_cols && x != INT16_MIN && x != INT16_MAX) ++n;
                } else if (scan->frames[i].dists[dir][col] >= 0) n++;
    return n;
}

/* Native VL53L5CX raster, assuming the inverted optical image: row zero
 * looks down, column zero clockwise. Nominal 45 deg square field of view.
 * These angular defaults still need checking against the physical mount. */
void scan_invalidate_sensor(scan_frame_t *frame, int dir) {
    frame->origins[dir][0] = frame->origins[dir][1] = 0;
    for (int c = 0; c < SCAN_NUM_COLS; ++c)
        frame->xy[dir][c] = (scan_xy_t){INT16_MIN, 0};
}

typedef struct { float x, y, z; } vec3_t;

static vec3_t rotate(const float q[4], vec3_t v) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float a = 2*(y*v.z-z*v.y), b = 2*(z*v.x-x*v.z), c = 2*(x*v.y-y*v.x);
    return (vec3_t){v.x+w*a+y*c-z*b, v.y+w*b+z*a-x*c, v.z+w*c+x*b-y*a};
}

int scan_project_sensor(scan_frame_t *frame, int dir, int side,
                        const int16_t *dist, const uint8_t *status,
                        const float q[4], float frame_yaw, float tx, float ty) {
    scan_invalidate_sensor(frame, dir);
    if ((side != 4 && side != 8) || !isfinite(frame_yaw)) return SCAN_NUM_COLS;
    float norm = 0;
    for (int j = 0; j < 4; ++j) norm += q[j]*q[j];
    if (!isfinite(norm) || fabsf(norm-1) > .001f) return side;
    float cs = cosf(frame_yaw), sn = sinf(frame_yaw);
    float yaw = sensor_yaw(dir), cy = cosf(yaw), sy = sinf(yaw);
    /* Measured cardinal / diagonal rings and height above the PX4. */
    float radius = fabsf(cy*sy) < .25f ? 39.f : 33.5f;
    vec3_t lens = rotate(q, (vec3_t){radius*cy, radius*sy, -28.f});
    float ox = 1000*tx + cs*lens.x + sn*lens.y;
    float oy = 1000*ty - sn*lens.x + cs*lens.y;
    if (!(fabsf(ox) <= 127 && fabsf(oy) <= 127)) return side;
    frame->origins[dir][0] = (int8_t)lrintf(ox);
    frame->origins[dir][1] = (int8_t)lrintf(oy);
    float co[8], si[8];
    for (int i = 0; i < side; ++i) {
        float a = (.5f*side - .5f - i) * (float)M_PI_4 / side;
        co[i] = cosf(a);
        si[i] = sinf(a);
    }
    int rejected = 0;
    for (int col = 0; col < side; ++col) {
        float bx = cy*co[col] - sy*si[col], by = sy*co[col] + cy*si[col];
        int16_t ranges[8];
        float hx = 0, hy = 0, cx = 0, cy_clear = 0;
        int hits = 0, clear = 0;
        bool obstructed = false;
        for (int row = 0; row < side; ++row) {
            int i = row*side + col;
            vec3_t v = rotate(q, (vec3_t){bx*co[row], by*co[row], si[row]});
            if (fabsf(v.z) > .173648178f) continue; /* sin(10 degrees) */
            float x = cs*v.x + sn*v.y, y = -sn*v.x + cs*v.y;
            bool good = status[i] == 5 || status[i] == 9;
            // Native axial depth equals ray length times the zone's forward component.
            int ray_mm = good ? (int)lrintf(dist[i] / (co[col] * co[row])) : 0;
            if (good && ray_mm >= SCAN_MIN_VALID_MM && ray_mm <= SCAN_MAX_VALID_MM) {
                ranges[hits++] = (int16_t)ray_mm;
                hx += x;
                hy += y;
            } else if (status[i] == 255 || (good && ray_mm > SCAN_MAX_VALID_MM)) {
                ++clear;
                cx += x;
                cy_clear += y;
            } else {
                obstructed = true;
            }
        }
        if (!hits && !obstructed && clear >= SCAN_MIN_ROWS) {
            frame->xy[dir][col] = (scan_xy_t){INT16_MAX, (int16_t)lrintf(1000*atan2f(cy_clear,cx))};
            continue;
        }
        if (hits < SCAN_MIN_ROWS) { ++rejected; continue; }
        qsort(ranges, hits, sizeof(*ranges), compare_int16);
        if (ranges[hits-1] - ranges[0] > SCAN_MAX_ROW_SPREAD_MM) { ++rejected; continue; }
        float median = .5f*(ranges[hits/2] + ranges[(hits-1)/2]);
        frame->xy[dir][col] = (scan_xy_t){
            (int16_t)lrintf(ox + median*hx/hits), (int16_t)lrintf(oy + median*hy/hits)};
    }
    return rejected;
}
