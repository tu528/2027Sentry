#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "label.h"

void PARAMETER::Init()
{
	pitch_U_min = 0, pitch_D_max = 8, pitch_D_min = 0, pitch_U_max = 8, initial_pitch_U = 1, initial_yaw_U = 4900,
	initial_pitch_D = 1;imu_pitch_max = 18, imu_pitch_min = 16, initial_yaw_D = 1 ;
	ace_speed = 1000, max_speed = 500, rota_speed = 3000, stretch_pitch_U = 2, stretch_pitch_D = 2;
	pitch_speed = 2, yaw_speed = 2;
}




/*
定义任务句柄
*/
TaskHandle_t StartTask_Handler;
TaskHandle_t LedTask_Handler;
TaskHandle_t DecodeTask_Handler;
TaskHandle_t ControlTask_Handler;
TaskHandle_t MotorTask_Handler;
TaskHandle_t CanTxTask_Handler;

