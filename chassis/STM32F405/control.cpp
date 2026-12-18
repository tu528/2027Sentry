#include "control.h"
#include "tim.h"
#include "judgement.h"
#include "HTmotor.h"
#include "board_protocol.h"
#include "board.h"
#include "pid.h"
#include "motor.h"


#define MAX_SPEED 3000.0f	/* wheel rpm (M3508 no-load ~482) */
float clamp_speed(float target)
{
	if (target > MAX_SPEED) return MAX_SPEED;
	if (target < -MAX_SPEED) return -MAX_SPEED;
	return target;
}

void CONTROL::Init(std::vector<Motor*> motor)
{
	int num1{}, num2{}, num3{}, num4{};
	for (int i = 0; i < motor.size(); i++)
	{
		switch (motor[i]->function)
		{
		case(function_type::chassis):
			if (num1 < CHASSIS_MOTOR_NUM)
			{
				chassis_motor[num1++] = motor[i];
			}
			break;
	
		default:
			break;
		}
	}
	ctrl.pantile.mark_yaw = para.initial_yaw;//上电后的初始角度
	DMmotor[0].targetPos = ctrl.pantile.mark_yaw;
}


void CONTROL::Control_Pantile(int32_t ch_yaw, int32_t ch_pitch)
{
	ch_yaw *= (1.f);//方向相反修改这里正负
	float adjangle = this->pantile.sensitivity * 3.0f;
	ctrl.pantile.mark_yaw -= (float)(adjangle * ch_yaw) / (2.0f * PI / 8192.0f);
	if (ctrl.mode = FOLLOWSPIN)
	{
		ctrl.pantile.keep_angle -= (float)(adjangle * ch_yaw) / (2.0f * PI / 8192.0f);
	}
}
void CONTROL::PANTILE::Keep_Pantile(float angleKeep, IMU frameOfReference)
{
	float delta = 0, adjust = sensitivity;
	delta = ctrl.GetDelta(angleKeep - frameOfReference.GetAngleYaw());
	if (delta <= -PI) delta += 2*PI;
	else if (delta >= PI) delta -= 2*PI;
	if (abs(delta) >= 0.001f) mark_yaw += pantile_PID[PANTILE::YAW].Delta(delta);
	
}//小陀螺实现函数可能要换个写法

void CONTROL::PANTILE::Update()
{

	if (mark_yaw > PI ) mark_yaw -= 2*PI;
	if (mark_yaw < -PI) mark_yaw += 2*PI;

	if (ctrl.mode == RESET)
	{
		DMmotor[0].targetPos = DMmotor[0].GetPosition();
		DMmotor[0].tiffSpeed = 0;;
	}
	else if (ctrl.mode == FOLLOW)
	{
		DMmotor[0].targetPos = mark_yaw;
		DMmotor[0].tiffSpeed = 0;
	}
	else if (ctrl.mode == FOLLOWSPIN)
	{
		//ω底盘 = 四轮自转分量平均电机RPM ×(2π / 60) × 轮半径 / (减速比 ×(半轴距 + 半轮距))
		DMmotor[0].tiffSpeed = (can1_motor[0].curspeed + can1_motor[1].curspeed +
			can1_motor[2].curspeed + can1_motor[3].curspeed) / 4.0f *(2 * PI / 60) 
			* WHEEL_RADIUS / (GEAR_RATIO * (AXLE_DISTANCE + WHEEL_DISTANCE));
		ctrl.pantile.Keep_Pantile(keep_angle, imu_pantile);
		DMmotor[0].targetPos = mark_yaw;
	}
	pos_error = ctrl.GetDelta(DMmotor[0].targetPos - DMmotor[0].GetPosition()); //最短路径：把角度误差归一化到 [-PI, PI]
	DMmotor[0].targetSpeed = yaw_PID[PANTILE::POS].Position(pos_error, 10000.f);
	speed_error = DMmotor[0].tiffSpeed + DMmotor[0].targetSpeed - DMmotor[0].GetSpeed();
	DMmotor[0].setTorque = yaw_PID[PANTILE::SPEED].Position(speed_error, 10000.f);

}


void CONTROL::CHASSIS::Keep_Direction()
{
	float rad = DMmotor[0].GetPosition() - para.initial_yaw ;
	if (rad > PI) rad -= 2*PI;
	if (rad < -PI) rad += 2*PI;
	speedx = (int32_t)(ctrl.chassis.speed_x * cosf(rad) - ctrl.chassis.speed_y * sinf(rad));
	speedy = (int32_t)(ctrl.chassis.speed_x * sinf(rad) + ctrl.chassis.speed_y * cosf(rad));
}

void CONTROL::CHASSIS::Update()
{
	if (ctrl.mode == RESET)
	{
		can1_motor[0].setspeed = 0;
		can1_motor[1].setspeed = 0;
		can1_motor[2].setspeed = 0;
		can1_motor[3].setspeed = 0;
	}
	else if (ctrl.mode == FOLLOW)
	{
		Keep_Direction();
	}
	else if (ctrl.mode == FOLLOWSPIN)
	{
		Keep_Direction();
		speedz = speed_z;
	}
	uint32_t ramp_slope;
	{
		ramp_slope = (fabsf(speedz) > (fabsf(speedx) + fabsf(speedy)))
			? 190 * 5
			: 150 * 5;
	}
	float target2 = -clamp_speed(-speedx * 0.707f - speedy * 0.707f + speedz);
	float target3 = -clamp_speed(-speedx * 0.707f + speedy * 0.707f + speedz);
	float target0 = -clamp_speed(speedx * 0.707f + speedy * 0.707f + speedz);
	float target1 = -clamp_speed(speedx * 0.707f - speedy * 0.707f + speedz);

	can1_motor[0].setspeed = (int32_t)Ramp(target0, can1_motor[0].setspeed, ramp_slope);
	can1_motor[1].setspeed = (int32_t)Ramp(target1, can1_motor[1].setspeed, ramp_slope);
	can1_motor[2].setspeed = (int32_t)Ramp(target2, can1_motor[2].setspeed, ramp_slope);
	can1_motor[3].setspeed = (int32_t)Ramp(target3, can1_motor[3].setspeed, ramp_slope);
}



float CONTROL::CHASSIS::Ramp(float setval, float curval, uint32_t RampSlope)
{

	if ((setval - curval) >= 0)
	{
		curval += RampSlope;
		curval = std::min(curval, setval);
	}
	else
	{
		curval -= RampSlope;
		curval = std::max(curval, setval);
	}

	return curval;
}

float CONTROL::GetDelta(float delta)
{
	if (delta <= -PI)
	{
		delta += 2 * PI;
	}

	if (delta > PI)
	{
		delta -= 2 * PI;
	}
	return delta;
}

int16_t CONTROL::Setrange(const int16_t original, const int16_t range)
{
	return fmaxf(fminf(range, original), -range);
}

