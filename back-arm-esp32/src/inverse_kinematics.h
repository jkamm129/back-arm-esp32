#pragma once

#define ARM_LENGTH_1 50
#define ARM_LENGTH_2 50

#define SIM_MAX_X 100
#define SIM_MAX_Y 100
#define SIM_MIN_X -100
#define SIM_MIN_Y 0
#define SERVO_MAX_ANGLE (3.14159 / 2)

struct point_t {
    float x;
    float y;
};

bool solve_ik(
    double* angle1,
    double* angle2,
    bool solvePosAngle2,
    double length1,
    double length2,
    point_t target
);
