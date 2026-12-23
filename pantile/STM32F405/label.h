#pragma once
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/*
头文件中不要进行全局变量定义，可进行宏定义
全局变量用extern声明，避免头文件多次引用multiple defined
*/

#define CAN1_MOTOR_NUM 4
#define CAN2_MOTOR_NUM 0

#define CHASSIS_MOTOR_NUM 4
#define PANTILE_MOTOR_NUM 2
#define SHOOTER_MOTOR_NUM 2
#define SUPPLY_MOTOR_NUM 1

#define RcQueueHandle Uart2QueueHandler
#define ImuQueueHandle Uart5QueueHandler
#define JudgementQueueHandle Uart3QueueHandler

#define degreeToMechanical(a) ((a)*8192.f/360.f)
#define mechanicalToDegree(a) ((a)*360.f/8192.f)

// ===== 拨弹轮机械参数 =====
struct CONFIG
{
	int8_t friction_direction[2] = { -1, 1 }; // 两个摩擦轮方向：[0]=ID1、[1]=ID2；镜像安装时一正一反
	int8_t feeder_direction = 1;       // 拨弹方向，反向时改为 -1
	int8_t feeder_stick_sign = 1;      // 右摇杆左右拨弹方向，反了改为 -1
	int8_t feeder_slots = 9;           // 拨弹轮槽数
	float feeder_back_deg = 20.0f;     // 堵转回退角度（输出轴）
	float feeder_gear_ratio = 36.0f;   // M2006 减速比
};

constexpr CONFIG config{};
// 编码器反馈的是电机转子角度（8192/圈）；输出轴转 1 圈 = 转子转 feeder_gear_ratio 圈
constexpr float FEEDER_STEP_DEGREES = 360.0f / config.feeder_slots;
constexpr float FEEDER_STEP_COUNTS = config.feeder_direction * FEEDER_STEP_DEGREES * 8192.0f / 360.0f * config.feeder_gear_ratio;
constexpr float FEEDER_BACK_COUNTS = config.feeder_direction * config.feeder_back_deg * 8192.0f / 360.0f * config.feeder_gear_ratio;
#ifndef PI
#define PI 3.1415926
#endif // !PI


class PARAMETER
{
public:

	float pitch_D_max{},pitch_U_max{}, imu_pitch_max{},pitch_U_min{},pitch_D_min{}, imu_pitch_min{},
		orgin_pitch{}, initial_pitch_U{}, initial_yaw_U{}, initial_yaw_D{}, initial_pitch_D, stretch_pitch_U, stretch_pitch_D;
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
#define LED_STK_SIZE 		256  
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