#pragma once
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/*
头文件中不要进行全局变量定义，可进行宏定义
全局变量用extern声明，避免头文件多次引用multiple defined
*/

#define CAN1_MOTOR_NUM CHASSIS_MOTOR_NUM
#define CAN2_MOTOR_NUM 0

#define CHASSIS_MOTOR_NUM 4

constexpr float CHASSIS_MOTOR_MAX_RPM = 3000.f;
constexpr bool CHASSIS_USE_BOARD_COMMAND = true;

struct CONFIG
{
    float center_to_wheel_m = 0.284925f;
    float wheel_radius_m = 0.075f;
    float wheel_ratio = 16.f;
    int8_t wheel_sign[CHASSIS_MOTOR_NUM] = {1, 1, 1, 1}; // FL, RL, RR, FR
    float max_linear_mps = 2.5f;
    float max_yaw_radps = 6.f;
    float max_wheel_mps = 1.8f;
};

constexpr CONFIG config{};
constexpr float CHASSIS_MPS_PER_RPM = 6.28318530718f * config.wheel_radius_m /
                                      (60.f * config.wheel_ratio);

#define PANTILE_MOTOR_NUM 0
#define SHOOTER_MOTOR_NUM 0
#define SUPPLY_MOTOR_NUM 0

#define RcQueueHandle Uart2QueueHandler
#define ImuQueueHandle Uart5QueueHandler
#define JudgementQueueHandle Uart3QueueHandler

#define degreeToMechanical(a) ((a)*8192.f/360.f)
#define mechanicalToDegree(a) ((a)*360.f/8192.f)

#ifndef PI
#define PI 3.1415926
#endif // !PI


class PARAMETER
{
public:

	float pitch_max{}, imu_pitch_max{}, pitch_min{}, imu_pitch_min{}, orgin_pitch{}, initial_pitch{}, initial_yaw{};
	int32_t ace_speed{}, max_speed{}, rota_speed{};
	int32_t pitch_speed{}, yaw_speed{};

	void Init();


};


//任务优先级
#define START_TASK_PRIO		1
//任务堆栈大小	
#define START_STK_SIZE 		128  
//任务句柄
extern TaskHandle_t StartTask_Handler;
//任务函数

#define LED_TASK_PRIO		1
#define LED_STK_SIZE 		128  
extern TaskHandle_t LedTask_Handler;

#define DECODE_TASK_PRIO		3
#define DECODE_STK_SIZE 		128  
extern TaskHandle_t DecodeTask_Handler;

#define RC_TASK_PRIO		3	
#define RC_STK_SIZE 		256  
extern TaskHandle_t RcTask_Handler;

#define CONTROL_TASK_PRIO		2
#define CONTROL_STK_SIZE 		128  
extern TaskHandle_t ControlTask_Handler;

#define MOTOR_TASK_PRIO		2
#define MOTOR_STK_SIZE 		256  
extern TaskHandle_t MotorTask_Handler;

#define CANTX_TASK_PRIO		2
#define CANTX_STK_SIZE 		256 
extern TaskHandle_t CanTxTask_Handler;

extern PARAMETER para;