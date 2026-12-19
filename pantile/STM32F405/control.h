#pragma once
#include <vector>
#include <cmath>
#include "stm32f4xx.h"
#include "motor.h"
#include "imu.h"

class CONTROL final
{
public:
	uint8_t init_DM = 0;
	Motor* chassis_motor[CHASSIS_MOTOR_NUM]{};
	Motor* pantile_motor[PANTILE_MOTOR_NUM]{};
	Motor* shooter_motor[SHOOTER_MOTOR_NUM]{};
	Motor* supply_motor[SUPPLY_MOTOR_NUM]{};
	
	enum MODE { TEST,UNFOLD ,FOLD, AUTOAIM, RESET, ROTATION, SPINNING, FOLLOW, FOLLOWSPIN, FIRE, SEPARATE } mode;
	struct CHASSIS
	{
		PID chassis_reset{};
		float speed_x{}, speed_y{}, speed_z{};
		float speedx{}, speedy{}, speedz{};
		void Keep_Direction();
		void Update();
		float Ramp(float setval, float curval, uint32_t RampSlope);
	};

	struct PANTILE
	{
		enum PID_MODE { POS = 0, SPEED = 1 };
		float mark_pitch{}, mark_yaw_U{}, mark_yaw_D{};
		float keep_angle{};
		float pos_error{};
		float speed_error{};
		PID pantile_PID = {0.04f,0.f,0.f};
		PID yaw_PID[2] = { { 10.f, 0.f, 1.5f },{ 10.f, 0.f ,1.5f } };
		const float sensitivity = 2.5f;
		void Control_Pantile(int32_t ch_yaw, int32_t ch_pitch);
		void Keep_Pantile(float angleKeep, IMU frameOfReference);
		bool aim = false;
		void Update();
	};

	struct SHOOTER
	{
		enum STATE { IDLE, SPINUP, FEEDING, REVERSE, STOP_FEEDER, STOP_FRICTION, FAULT };

		float now_bullet_speed = 0.f;

		bool auto_shoot = false;
		bool openRub = false, supply_bullet = false;
		bool fraction = false;
		bool fullheat_shoot = false;
		bool heat_ulimit = false;
		int16_t shoot_speed = 6000;

		// 触发来源：CONTROL::FIRE 或 auto_shoot
		// IDLE -> SPINUP -> FEEDING -> STOP_FEEDER -> STOP_FRICTION -> IDLE
		STATE state = IDLE;
		TickType_t timer = 0;
		uint8_t retry = 0; // 拨弹堵转后的回退重试次数
		void Update();
	};

	CHASSIS chassis;
	PANTILE pantile;
	SHOOTER shooter;
	
	static int16_t Setrange(const int16_t original, const int16_t range);
	float GetDelta(float delta);
	void Init(std::vector<Motor*> motor);
	void init_dm();
private:

};

extern CONTROL ctrl;