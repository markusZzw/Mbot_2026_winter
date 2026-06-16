#include "mbot_odometry.h"
#include <math.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

void mbot_calculate_odometry(float vx, float vy, float wz, float dt, float* x, float* y, float* theta) {
    // Update pose
    float scale = 90.0f / 84.0f;
    *x += vx * dt * cos(*theta) - vy * dt * sin(*theta);
    *y += vx * dt * sin(*theta) + vy * dt * cos(*theta);
    *theta += wz * dt*scale;

    // Normalize theta to [-pi, pi]
    while (*theta > PI) *theta -= 2.0 * PI;
    while (*theta <= -PI) *theta += 2.0 * PI;
}

// File: mbot_firmware_ros-main-src/src/mbot_odometry.c

void mbot_calculate_gyrodometry(float vx, float vy, float wz, float dt, float gyro_z, float* x, float* y, float* theta) {
    // 1. Calculate turn amount during this 'dt' using the gyro reading
    float scale = 90.0f / 82.7f;
    float delta_theta = gyro_z * dt* scale;
    
    // 2. Find the "average" heading during this movement for smoother integration
    float avg_theta = *theta + (delta_theta / 2.0f);
    
    // 3. Update position using the average heading and wheel velocities
    *x += vx * dt * cos(avg_theta) - vy * dt * sin(avg_theta);
    *y += vx * dt * sin(avg_theta) + vy * dt * cos(avg_theta);

    // 4. Update the final orientation
    *theta += delta_theta;

    // 5. Normalize theta to stay within [-pi, pi]
    while (*theta > PI) *theta -= 2.0 * PI;
    while (*theta <= -PI) *theta += 2.0 * PI;
}