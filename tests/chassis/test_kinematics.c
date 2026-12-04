#include "control/chassis_kinematics.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void expect(float v, float omega, float left, float right, bool saturated)
{
    chassis_wheel_targets_t targets;
    chassis_kinematics(v, omega, &targets);
    assert(fabsf(targets.left_rpm - left) < 0.05f);
    assert(fabsf(targets.right_rpm - right) < 0.05f);
    assert(targets.saturated == saturated);
}

int main(void)
{
    /* 轮径 65 mm，轮距 230 mm，轮速范围 ±235 RPM。 */
    expect(0.0f, 0.0f, 0.0f, 0.0f, false);
    expect(200.0f, 0.0f, 58.76f, 58.76f, false);
    expect(0.0f, 1.0f, -33.79f, 33.79f, false);
    expect(200.0f, 1.0f, 24.98f, 92.55f, false);
    expect(0.0f, -1.0f, 33.79f, -33.79f, false);
    expect(0.0f, 10.0f, -235.0f, 235.0f, true);
    expect(1000.0f, 0.0f, 235.0f, 235.0f, true);

    puts("PASS: chassis kinematics and saturation");
    return 0;
}
