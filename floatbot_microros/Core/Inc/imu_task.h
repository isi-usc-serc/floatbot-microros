#ifndef INC_IMU_TASK_H_
#define INC_IMU_TASK_H_

#include <stdint.h>

#include "FreeRTOS.h"
#include "queue.h"

typedef struct
{
    uint32_t stamp_ms; // time stamp of measurement (milliseconds)

    double qw, qx, qy, qz; // orientation quaternion measurment from onboard sensor fusion
    double gx, gy, gz; // angular velocity measurement (rad/s)
    double ax, ay, az; // acceleration measurement including gravity (m/s^2)
} ImuData;

extern QueueHandle_t imu_queue;

void imu_task_init(void);
void imu_task_read(void);

#endif
