#include "motion_history.h"
#include <math.h>
#include <string.h>

void motion_push(motion_track_t *track, uint32_t ms, const float v[4]) {
    if (track->count) {
        int32_t dt = (int32_t)(ms - track->samples[(track->next + 31) % 32].ms);
        if (dt < -1000 || dt > 1000) track->count = 0;
        else if (dt <= 0) return;
    }
    motion_sample_t *s = &track->samples[track->next];
    s->ms = ms;
    memcpy(s->v, v, sizeof s->v);
    track->next = (track->next + 1) % 32;
    if (track->count < 32) ++track->count;
}

/* Signed differences handle MAVLink boot-ms wrap. Never extrapolate. */
static bool interpolate(const motion_track_t *track, int64_t us, float *out, bool quat) {
    const motion_sample_t *b = NULL;
    for (unsigned i = 0; i < track->count; ++i) {
        const motion_sample_t *a = &track->samples[(track->next + 31 - i) % 32];
        int64_t age = (int64_t)(int32_t)((uint32_t)(us / 1000) - a->ms) * 1000 + us % 1000;
        if (age < 0) { b = a; continue; }
        if (!age) b = a;
        if (!b || b->ms - a->ms > 110) return false;
        float t = age ? (float)age / (1000.f * (b->ms - a->ms)) : 0.f;
        float dot = 0, norm = 0;
        if (quat) for (int j = 0; j < 4; ++j) dot += a->v[j] * b->v[j];
        for (int j = 0; j < (quat ? 4 : 2); ++j) {
            out[j] = (1-t)*a->v[j] + (dot < 0 ? -t : t)*b->v[j];
            if (!isfinite(out[j])) return false;
            norm += out[j]*out[j];
        }
        if (quat) {
            if (norm < 0.5f || norm > 1.5f) return false;
            float scale = 1.f / sqrtf(norm);
            for (int j = 0; j < 4; ++j) out[j] *= scale;
        }
        return true;
    }
    return false;
}

bool motion_lookup(const motion_history_t *h, int64_t us, motion_pose_t *out) {
    float xy[2];
    if (us <= 0 || !interpolate(&h->attitude, us, out->q, true) ||
        !interpolate(&h->position, us, xy, false)) return false;
    out->x = xy[0];
    out->y = xy[1];
    return true;
}

int64_t motion_measurement_us(uint64_t negative, uint64_t ready, uint32_t period,
                              uint32_t integration, bool changed, clock_sync_status_t sync) {
    /* Bound readiness by the last negative poll or one ranging period.
     * Estimate mid-exposure. The ULD provides no optical timestamp. */
    if (!sync.locked || changed || !period || integration > period ||
        negative > ready || ready < period) return 0;
    uint64_t span = ready - negative;
    if (span > period) span = period;
    int64_t t = (int64_t)ready - (int64_t)(span + integration)/2 + sync.offset_us;
    return t > 0 ? t : 0;
}
