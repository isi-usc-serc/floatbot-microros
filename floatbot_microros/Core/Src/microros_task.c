#include "microros_task.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rcutils/allocator.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
#include <rosidl_runtime_c/string_functions.h>

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "imu_task.h"

// Robot name definition
# define ROBOT_NAME "floatbot"
# define ROBOT_NAMESPACE "/" ROBOT_NAME
# define IMU_FRAME_ID ROBOT_NAME "/imu_link"

// UART port definition
extern UART_HandleTypeDef huart1;

// Custom transport definitions
struct uxrCustomTransport;
bool cubemx_transport_open(struct uxrCustomTransport *transport);
bool cubemx_transport_close(struct uxrCustomTransport *transport);
size_t cubemx_transport_write(
    struct uxrCustomTransport *transport,
    const uint8_t *buf,
    size_t len,
    uint8_t *err);
size_t cubemx_transport_read(
    struct uxrCustomTransport *transport,
    uint8_t *buf,
    size_t len,
    int timeout,
    uint8_t *err);

// Microros allocator definitions
void *microros_allocate(size_t size, void *state);
void microros_deallocate(void *pointer, void *state);
void *microros_reallocate(
    void *pointer,
    size_t size,
    void *state);
void *microros_zero_allocate(
    size_t number_of_elements,
    size_t size_of_element,
    void *state);

// Microros node definitions
static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rcl_publisher_t publisher;
static sensor_msgs__msg__Imu msg;
static uint32_t last_sync_ms;

static void PublisherError(void)
{
    // TO DO: implement error reporting/recovery
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#define CHECK_RCL(call)             \
    do {                            \
        if ((call) != RCL_RET_OK) { \
            PublisherError();       \
        }                           \
    } while (0)

void microros_task_init()
{
    // configure the uart as a framed byte-stream transport
    rmw_ret_t transport_result = rmw_uros_set_custom_transport(
        true,
        (void *)&huart1,
        cubemx_transport_open,
        cubemx_transport_close,
        cubemx_transport_write,
        cubemx_transport_read
    );

    if (transport_result != RMW_RET_OK) {
        PublisherError();
    }

    // configure microros to use the supplied FreeRTOS allocators
    rcl_allocator_t freertos_allocator = rcutils_get_zero_initialized_allocator();
    freertos_allocator.allocate = microros_allocate;
    freertos_allocator.deallocate = microros_deallocate;
    freertos_allocator.reallocate = microros_reallocate;
    freertos_allocator.zero_allocate = microros_zero_allocate;

    if (!rcutils_set_default_allocator(&freertos_allocator)) {
        PublisherError();
    }

    // wait for the micro-ROS agent to make contact
    while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    allocator = rcl_get_default_allocator();
    node = rcl_get_zero_initialized_node();
    publisher = rcl_get_zero_initialized_publisher();

    CHECK_RCL(rclc_support_init(
        &support, 
        0, 
        NULL, 
        &allocator
    ));
    CHECK_RCL(rclc_node_init_default(
        &node,
        "stm32_imu",
        ROBOT_NAMESPACE,
        &support
    ));
    CHECK_RCL(rclc_publisher_init_best_effort(
        &publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "/imu/data"
    ));

    if (!sensor_msgs__msg__Imu__init(&msg)) {
        PublisherError();
    }

    if (!rosidl_runtime_c__String__assign(&msg.header.frame_id, IMU_FRAME_ID)) {
        PublisherError();
    }

    // syncronize timestamps with the agent
    while ( rmw_uros_sync_session(1000) != RMW_RET_OK) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    last_sync_ms = HAL_GetTick();
}
  
void microros_task_run()
{
    // refresh clock synchronization periodically
    if ((uint32_t)(HAL_GetTick() - last_sync_ms) >= 10000U) {
        (void)rmw_uros_sync_session(100);
        last_sync_ms = HAL_GetTick();
    }

    ImuData data;

    // wait for data to arrive in queue
    if (xQueueReceive(
        imu_queue,
        &data,
        pdMS_TO_TICKS(100)
    ) != pdPASS) {
        return;
    }

    // approximate measurement time in ROS epoch nanoseconds
    int64_t now_ns = rmw_uros_epoch_nanos();

    uint32_t age_ms = (uint32_t)(HAL_GetTick() - data.stamp_ms);
    
    if (age_ms > 200U) {
        return;
    }

    int64_t stamp_ns = now_ns - (int64_t)age_ms * 1000000LL;

    if (stamp_ns <= 0) {
        return;
    }

    // assembled IMU message
    msg.header.stamp.sec = (int32_t)(stamp_ns / 1000000000LL);
    msg.header.stamp.nanosec = (uint32_t)(stamp_ns % 1000000000LL);

    msg.orientation.w = data.qw;
    msg.orientation.x = data.qx;
    msg.orientation.y = data.qy;
    msg.orientation.z = data.qz;

    msg.angular_velocity.x = data.gx;
    msg.angular_velocity.y = data.gy;
    msg.angular_velocity.z = data.gz;

    msg.linear_acceleration.x = data.ax;
    msg.linear_acceleration.y = data.ay;
    msg.linear_acceleration.z = data.az;

    rcl_ret_t result = rcl_publish(&publisher, &msg, NULL);

    if (result != RCL_RET_OK) {
        rcl_reset_error();
        // TO DO: add failure reporting or reconnect handling here
    }
}
