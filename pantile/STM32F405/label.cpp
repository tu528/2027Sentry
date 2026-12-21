#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "label.h"

void PARAMETER::Init()
{
	pitch_U_min = 0.f, 
	pitch_D_max = 8.f, 
	pitch_D_min = 0.f, 
	pitch_U_max = 8.f, 

	initial_pitch_U = -1.2f,
	initial_yaw_U = 4900,
	initial_pitch_D = 0.f;
	initial_yaw_D = 0.f;

	imu_pitch_max = 18.f,
	imu_pitch_min = 16.f, 
	ace_speed = 1000, max_speed = 500, rota_speed = 3000,
	
	stretch_pitch_U = 0.f,
	stretch_pitch_D = -2.12f;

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

