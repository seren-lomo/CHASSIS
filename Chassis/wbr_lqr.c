#include "wbr_lqr.h"
//#include "wbr_lqr_table_1ms.h"
#include <math.h>
#include "wbr_lqr_poly_1ms.h"
/* Find the interval and interpolation ratio. */
//static int FindInterval(const float *grid, int n,
//                        float value, float *ratio)
//{
//    int i;

//    if (value <= grid[0]) {
//        *ratio = 0.0f;
//        return 0;
//    }

//    if (value >= grid[n - 1]) {
//        *ratio = 1.0f;
//        return n - 2;
//    }

//    for (i = 0; i < n - 1; i++) {
//        if (value <= grid[i + 1]) {
//            *ratio = (value - grid[i])
//                   / (grid[i + 1] - grid[i]);
//            return i;
//        }
//    }

//    *ratio = 0.0f;
//    return 0;
//}

int WbrLqrStep(float Ll, float Lr, const float x_error[10],
               float K[4][10], float u[4],
               float common_leg_wheel_scale, float body_wheel_scale,
               float leg_pitch_rate_damping)
{
    int row, col;
    float value, limit;

    for (row = 0; row < 4; row++)
        u[row] = 0.0f;

    if (!isfinite(Ll) || !isfinite(Lr))//¼ì²é  ÎÞÇî´ó£¨!isfinite()
        return 0;

    for (col = 0; col < 10; col++) {
        if (!isfinite(x_error[col]))
            return 0;
    }

    /*
     * Reject lengths outside the gain table for this firmware interface.
     * MATLAB lookup clamps to the boundary instead.
     */
    if (Ll < wbr_lqr_left_grid[0] ||
        Ll > wbr_lqr_left_grid[WBR_LQR_NL - 1] ||
        Lr < wbr_lqr_right_grid[0] ||
        Lr > wbr_lqr_right_grid[WBR_LQR_NR - 1])
        return 0;
		
const float basis[6] = {1.0f, Ll, Ll * Ll, Lr, Lr * Lr, Ll * Lr};

for (row = 0; row < 4; ++row) {
    for (col = 0; col < 10; ++col) {
        float gain = 0.0f;
        for (int term = 0; term < 6; ++term) {
            gain += wbr_lqr_poly[row][col][term] * basis[term];
        }
        K[row][col] = gain;
    }
}


const float common_leg_gain =
    0.25f * (K[0][4] + K[0][6] + K[1][4] + K[1][6]);
const float common_leg_delta =
    (common_leg_wheel_scale - 1.0f) * common_leg_gain;

for (row = 0; row < 2; row++) {
    K[row][4] += common_leg_delta;  // ×óÍÈ½Ç
    K[row][6] += common_leg_delta;  // ÓÒÍÈ½Ç
    K[row][8] *= body_wheel_scale; // ³µÉí¸©Ñö½Ç
    K[row][9] *= body_wheel_scale; // ³µÉí¸©Ñö½ÇËÙ¶È
}

/* Tp = -Tb, so this adds -damping * pitch_rate_error to each leg. */
K[2][9] -= leg_pitch_rate_damping;
K[3][9] -= leg_pitch_rate_damping;

for (row = 0; row < 4; row++) {
    value = 0.0f;
    for (col = 0; col < 10; col++) {
        value -= K[row][col] * x_error[col];
    }

    limit = wbr_lqr_torque_limit[row];
    if (value > limit)
        value = limit;
    else if (value < -limit)
        value = -limit;

    u[row] = value;
}

    return 1;
}

