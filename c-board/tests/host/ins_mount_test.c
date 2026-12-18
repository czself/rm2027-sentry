#include "ins_task.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(expr) do {                                                      \
    if (!(expr)) {                                                            \
        fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr);            \
        exit(EXIT_FAILURE);                                                   \
    }                                                                         \
} while (0)

static const float identity[3][3] = {
    {1, 0, 0}, {0, 1, 0}, {0, 0, 1},
};

/* Probe each column. The first acceleration is corrected at startup, then
 * subsequent samples use the same cached rotation for both sensors. */
static void CheckRotation(const float expected[3][3])
{
    IMU_Param_t param;
    INS_InitMountParams(&param);
    CHECK(param.flag != 0U);
    for (unsigned col = 0; col < 3; ++col) {
        float accel[3] = {0};
        float gyro[3] = {0};
        unsigned next = (col + 1U) % 3U;

        CHECK(param.scale[col] == 1.0f);
        accel[col] = 1.0f;
        gyro[next] = -2.0f;
        INS_ApplyMountCorrection(&param, gyro, accel);
        CHECK(param.flag == 0U);
        for (unsigned row = 0; row < 3; ++row) {
            CHECK(fabsf(accel[row] - expected[row][col]) < 1e-6f);
            CHECK(fabsf(gyro[row] + 2.0f * expected[row][next]) < 2e-6f);
        }
    }
}

static void TestAxes(void)
{
    const float yaw[3][3] = {
        {0, 1, 0}, {-1, 0, 0}, {0, 0, 1},
    };
    const float pitch[3][3] = {
        {1, 0, 0}, {0, 0, -1}, {0, 1, 0},
    };
    const float roll[3][3] = {
        {0, 0, 1}, {0, 1, 0}, {-1, 0, 0},
    };

    CheckRotation(identity);
    INS_SetMountAnglesDeg(90, 0, 0);
    CheckRotation(yaw);
    INS_SetMountAnglesDeg(0, 90, 0);
    CheckRotation(pitch);
    INS_SetMountAnglesDeg(0, 0, 90);
    CheckRotation(roll);
}

static void TestCombinedAndInvalid(void)
{
    /* Rotate the basis vectors +60 deg about Y, -30 about X, then -45 about Z. */
    const float combined[3][3] = {
        { 0.04736717f,  0.61237244f,  0.78914913f},
        {-0.65973961f,  0.61237244f, -0.43559574f},
        {-0.75000000f, -0.50000000f,  0.43301270f},
    };
    INS_SetMountAnglesDeg(45, -30, 60);
    CheckRotation(combined);
    INS_SetMountAnglesDeg(NAN, 2, 3);
    CheckRotation(combined);
    INS_SetMountAnglesDeg(1, INFINITY, 3);
    CheckRotation(combined);
    INS_SetMountAnglesDeg(1, 2, -INFINITY);
    CheckRotation(combined);

    /* Reinitialization must refresh even below the runtime cache threshold. */
    INS_SetMountAnglesDeg(0, 0, 0);
    CheckRotation(identity);
    const float small_yaw[3][3] = {
        {1, 0.00000872665f, 0}, {-0.00000872665f, 1, 0}, {0, 0, 1},
    };
    INS_SetMountAnglesDeg(0.0005f, 0, 0);
    CheckRotation(small_yaw);
    INS_SetMountAnglesDeg(0, 0, 0);
    CheckRotation(identity);
}

int main(void)
{
    TestAxes();
    TestCombinedAndInvalid();
    return 0;
}
