#include "config.h"
#include <assert.h>
#include <math.h>
#include "fusion.h"
#include "radio.h"

int main(void)
{
    fusion_t s;
    fusion_reset(&s);
    imu_sample_t a = {.az = 1};
    const float dt = 1.0f / IMU_SAMPLE_HZ;
    fusion_update(&s, &a, dt);
    assert(fabsf(s.beta - .16f) < 1e-5f);
    a.az = .825f;
    fusion_update(&s, &a, dt);
    assert(fabsf(s.beta - .085f) < 1e-5f);
    a.az = 2;
    fusion_update(&s, &a, dt);
    assert(fabsf(s.beta - .01f) < 1e-5f);
    a.az = 1;
    for (int i = 0; i < IMU_SAMPLE_HZ / 10; i++) fusion_update(&s, &a, dt);
    assert(fabsf(s.beta - (.16f - .15f / expf(1))) < 1e-5f);
    a.az = 0;
    a.gx = 90;
    for (int i = 0; i < IMU_SAMPLE_HZ; i++) fusion_update(&s, &a, i ? dt : .2f);
    assert(fabsf(s.q0 - sqrtf(.5f)) < 1e-5f);
    assert(fabsf(s.q1 - sqrtf(.5f)) < 1e-5f);
    assert(fabsf(s.q0*s.q0 + s.q1*s.q1 + s.q2*s.q2 + s.q3*s.q3 - 1) < 1e-5f);
}
