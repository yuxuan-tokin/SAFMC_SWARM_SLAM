#pragma once
/* Same roster on all drones. ID (0..30), reserved IPv4, start
 * {north m, east m, clockwise yaw radians}, group (0..255).
 * Replace the sentinel below. Example with two independent groups:
#define CSLAM_ROSTER \
    { 0, "192.168.10.21", {0.f, 0.f, 0.f}, 1 }, \
    { 1, "192.168.10.22", {0.f, 1.f, 0.f}, 1 }, \
    { 2, "192.168.10.23", {0.f, 2.f, 0.f}, 1 }, \
    { 3, "192.168.10.24", {0.f, 3.f, 0.f}, 2 }, \
    { 4, "192.168.10.25", {0.f, 4.f, 0.f}, 2 }, \
    { 5, "192.168.10.26", {0.f, 5.f, 0.f}, 2 }
 * Groups can have unequal sizes and nonconsecutive IDs. The lowest
 * ID in each group must be online for token recovery.
 */
#define CSLAM_ROSTER \
    { 0, "", {0.f, 0.f, 0.f}, 0 }

/* By default only the lowest ID per group streams the preview. Uncomment
 * to override with specific IDs, or use 0 for no laptop traffic. */
// #define GRID_VIEWER_MASK ((1u<<0) | (1u<<3))
