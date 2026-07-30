#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <time.h>
#include <arpa/inet.h>
#include <sys/socket.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#define RAD_TO_DEG 57.29577951f

typedef struct {
    float accel_x, accel_y, accel_z;
    float gyro_x,  gyro_y,  gyro_z;
    uint32_t timestamp_ms;
} IMUData_t;

typedef struct {
    float m1, m2, m3, m4;
    float estimated_pitch;
    float estimated_roll;
    float target_pitch;
    float target_roll;
    double max_jitter_us; // High precision timing metrics
} SystemState_t;

QueueHandle_t xSensorQueue = NULL;
SemaphoreHandle_t xMotorMutex = NULL;
SystemState_t g_system_state = {0};

void vTaskIMUReadout(void *pvParameters);
void vTaskAttitudePID(void *pvParameters);
void vTaskTelemetry(void *pvParameters);

int main(void) {
    printf("==================================================\n");
    printf("  FreeRTOS Flight Controller - Phase 5 (Jitter)  \n");
    printf("==================================================\n\n");

    xSensorQueue = xQueueCreate(1, sizeof(IMUData_t));
    xMotorMutex = xSemaphoreCreateMutex();

    if (xSensorQueue == NULL || xMotorMutex == NULL) {
        printf("ERROR: Failed to allocate FreeRTOS IPC handles!\n");
        return 1;
    }

    g_system_state.target_pitch = 0.0f;
    g_system_state.target_roll  = 0.0f;
    g_system_state.max_jitter_us = 0.0;

    xTaskCreate(vTaskIMUReadout, "IMU_500Hz",  2048, NULL, 4, NULL);
    xTaskCreate(vTaskAttitudePID, "PID_100Hz",  2048, NULL, 3, NULL);
    xTaskCreate(vTaskTelemetry,   "Telem_10Hz", 2048, NULL, 1, NULL);

    vTaskStartScheduler();
    return 0;
}

void vTaskIMUReadout(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(2);
    IMUData_t imu_packet;
    float t = 0.0f;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        t += 0.002f;

        float simulated_true_pitch = 12.0f * sinf(2.0f * 3.14159f * 0.5f * t);

        imu_packet.accel_x = 9.81f * sinf(simulated_true_pitch / RAD_TO_DEG);
        imu_packet.accel_y = 0.0f;
        imu_packet.accel_z = 9.81f * cosf(simulated_true_pitch / RAD_TO_DEG);

        imu_packet.gyro_x  = 0.0f;
        imu_packet.gyro_y  = 12.0f * (2.0f * 3.14159f * 0.5f) * cosf(2.0f * 3.14159f * 0.5f * t);
        imu_packet.gyro_z  = 0.0f;

        imu_packet.timestamp_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        xQueueOverwrite(xSensorQueue, &imu_packet);
    }
}

void vTaskAttitudePID(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10);
    const float dt = 0.010f;

    IMUData_t imu;
    float pitch_est = 0.0f, roll_est = 0.0f;

    const float Kp = 2.5f, Ki = 0.05f, Kd = 0.8f;
    float pitch_integral = 0.0f, pitch_prev_error = 0.0f;

    struct timespec last_time, current_time;
    clock_gettime(CLOCK_MONOTONIC, &last_time);

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // Calculate Execution Jitter
        clock_gettime(CLOCK_MONOTONIC, &current_time);
        double elapsed_us = (current_time.tv_sec - last_time.tv_sec) * 1e6 +
        (current_time.tv_nsec - last_time.tv_nsec) / 1e3;
        last_time = current_time;

        double jitter_us = fabs(elapsed_us - 10000.0); // Deviation from ideal 10,000us (10ms)

        if (xQueueReceive(xSensorQueue, &imu, 0) == pdTRUE) {
            float accel_pitch = atan2f(-imu.accel_x, sqrtf(imu.accel_y * imu.accel_y + imu.accel_z * imu.accel_z)) * RAD_TO_DEG;
            float accel_roll  = atan2f(imu.accel_y, imu.accel_z) * RAD_TO_DEG;

            pitch_est = 0.98f * (pitch_est + imu.gyro_y * dt) + 0.02f * accel_pitch;
            roll_est  = 0.98f * (roll_est  + imu.gyro_x * dt) + 0.02f * accel_roll;

            float error = g_system_state.target_pitch - pitch_est;
            pitch_integral += error * dt;
            float derivative = (error - pitch_prev_error) / dt;
            pitch_prev_error = error;

            float pid_output = (Kp * error) + (Ki * pitch_integral) + (Kd * derivative);

            if (xSemaphoreTake(xMotorMutex, portMAX_DELAY) == pdTRUE) {
                g_system_state.estimated_pitch = pitch_est;
                g_system_state.estimated_roll  = roll_est;

                g_system_state.m1 = 50.0f + pid_output;
                g_system_state.m2 = 50.0f - pid_output;
                g_system_state.m3 = 50.0f;
                g_system_state.m4 = 50.0f;

                if (jitter_us > g_system_state.max_jitter_us) {
                    g_system_state.max_jitter_us = jitter_us;
                }

                xSemaphoreGive(xMotorMutex);
            }
        }
    }
}

void vTaskTelemetry(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(100);

    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in servaddr;
    memset(&servaddr, 0, sizeof(servaddr));
    servaddr.sin_family = AF_INET;
    servaddr.sin_port = htons(5555);
    servaddr.sin_addr.s_addr = inet_addr("127.0.0.1");

    char json_buffer[256];

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        if (xSemaphoreTake(xMotorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            uint32_t current_time = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

            snprintf(json_buffer, sizeof(json_buffer),
                     "{\"time_ms\":%u,\"pitch\":%.2f,\"m1\":%.1f,\"m2\":%.1f,\"jitter\":%.1f}",
                     current_time, g_system_state.estimated_pitch,
                     g_system_state.m1, g_system_state.m2, g_system_state.max_jitter_us);

            xSemaphoreGive(xMotorMutex);

            sendto(sockfd, json_buffer, strlen(json_buffer), 0,
                   (const struct sockaddr *)&servaddr, sizeof(servaddr));

            printf("[UDP Tx] %s\n", json_buffer);
        }
    }
}
