#include "imu_task.h"

#include <stdbool.h>

#include "main.h"
#include "task.h"

extern I2C_HandleTypeDef hi2c1;

QueueHandle_t imu_queue = NULL;

// HAL expects the 7-bit I2C address shifted to the left once
#define BNO055_ADDRESS (0x28U << 1)
#define BNO055_TIMEOUT_MS 20U

static bool ReadRegisters(uint8_t reg, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Read(
        &hi2c1,
        BNO055_ADDRESS,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        length,
        BNO055_TIMEOUT_MS
    ) == HAL_OK;
}

static bool WriteRegister(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(
        &hi2c1,
        BNO055_ADDRESS,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1,
        BNO055_TIMEOUT_MS
    ) == HAL_OK;
}

static int16_t DecodeInt16(const uint8_t *bytes)
{
    uint16_t value = (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);

    // explicit signed conversion, including negative register values
    int32_t signed_value = value;
    if (signed_value >= 32768) {
        signed_value -= 65536;
    }

    return (int16_t)signed_value;
}

static bool Bno055Init(void)
{
    uint8_t chip_id;

    if(!WriteRegister(0x07, 0x00)) { // select register page 0
        return false;
    }

    if (!ReadRegisters(0x00, &chip_id, 1) || chip_id != 0xA0) { // check device identity
        return false;
    }

    if (!WriteRegister(0x3D, 0x00)) { // enter configuration mode
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(25));

    if (!WriteRegister(0x3E, 0x00)) { // Set normal power mode
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    if (!WriteRegister(0x3B, 0x06)) { // Sets angle units to radians
        return false;
    }

    if (!WriteRegister(0x3D, 0x0C)) { // enter NDOF fusion mode
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(25));

    return true;
}

static bool Bno055Read(ImuData *data)
{
    // Registers 0x08 through 0x27:
    // acceleration, magnetometer, gyro, euler angles, quaternion
    uint8_t raw[32];

    uint32_t start_ms = HAL_GetTick();

    if (!ReadRegisters(0x08, raw, sizeof(raw))) {
        return false;
    }

    // approximate measurement time using the middle of the I2C transfer
    data->stamp_ms = start_ms + (uint32_t)(HAL_GetTick() - start_ms) / 2U;

    // acceleration: 100 LSB per m/s^2
    data->ax = DecodeInt16(&raw[0]) / 100.0;
    data->ay = DecodeInt16(&raw[2]) / 100.0;
    data->az = DecodeInt16(&raw[4]) / 100.0;

    // gyroscope: 900 LSB per rad/s
    data->gx = DecodeInt16(&raw[12]) / 900.0;
    data->gy = DecodeInt16(&raw[14]) / 900.0;
    data->gz = DecodeInt16(&raw[16]) / 900.0;

    // quaternion: 16384 LSB per
    data->qw = DecodeInt16(&raw[24]) / 16384.0;
    data->qx = DecodeInt16(&raw[26]) / 16384.0;
    data->qy = DecodeInt16(&raw[28]) / 16384.0;
    data->qz = DecodeInt16(&raw[30]) / 16384.0;

    // Reject invalid orientation during startup or sensor faults
    double norm_squared = 
        data->qw * data->qw +
        data->qx * data->qx +
        data->qy * data->qy +
        data->qz * data->qz;
    if (!(norm_squared > .5 && norm_squared < 1.5)) {
        return false;
    }

    return true;     
}

void imu_task_init(void)
{
    // Allow the sensor to finish powering up
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    // retry initialization until the sensor responds
    while (!Bno055Init()) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void imu_task_read(void)
{
    ImuData data;

    if (Bno055Read(&data)) {
        // replace any unread data with the latest data
        xQueueOverwrite(imu_queue, &data);
    }
}
