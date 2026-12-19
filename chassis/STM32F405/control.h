#pragma once
#include <vector>
#include <cmath>
#include "stm32f4xx.h"
#include "motor.h"
#include "imu.h"

class CONTROL final
{
public:
	uint8_t init_DM = 0;//不知道干嘛的，先放着
	Motor* chassis_motor[CHASSIS_MOTOR_NUM]{};
	
	enum MODE { TEST, RC, AUTOAIM, RESET, ROTATION, FOLLOW, FOLLOWSPIN, SEPARATE, FIRE, STOP } mode = RESET;
	struct CHASSIS
	{
		PID chassis_reset{};
		float speedx{}, speedy{}, speedz{}; // m/s、m/s、rad/s底盘坐标系
        float speed_x{}, speed_y{}, speed_z{}; // m/s、m/s、rad/s云台坐标系
        void EstimateVelocity(float& vx, float& vy, float& wz) const;
		void Update();
		float Ramp(float setval, float curval, uint32_t RampSlope);
	};
	struct PANTILE
	{
		enum TYPE { YAW };
		enum PID_MODE { POS = 0, SPEED = 1 };
		float  mark_yaw{};
		float keep_angle{};
		float pos_error{};
		float speed_error{};
		PID pantile_PID = { 0.04f,0.f,0.f };
		PID yaw_PID[2] = { { 10.f, 0.f, 1.5f }, { 10.f, 0.f ,1.5f } };
		const float sensitivity = 2.5f;
		void Keep_Pantile(float angleKeep, IMU frameOfReference);
	};
	CHASSIS chassis;
	PANTILE pantile;
	static int16_t Setrange(const int16_t original, const int16_t range);
	void Control_Pantile(int32_t ch_yaw, int32_t ch_pitch);
	float GetDelta(float delta);
	void Init(std::vector<Motor*> motor);
	
private:

};

extern CONTROL ctrl;
