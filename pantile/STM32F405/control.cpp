#include "control.h"
#include "tim.h"
#include "judgement.h"
#include "HTmotor.h"
#include "board.h"

#define YAW_D 0
#define PITCH_U 1
#define PITCH_D 2
#define MAX_SPEED 3000.0f
#define max_yaw 1000.0f//四个限位
#define min_yaw -1000.0f
#define max_pitch 0.5f
#define min_pitch -0.4f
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
		case(function_type::pantile):
			pantile_motor[num2++] = motor[i];
			break;
		case(function_type::shooter):
			shooter_motor[num3++] = motor[i];
			break;
		case(function_type::supply):

			supply_motor[num4++] = motor[i];
		default:
			break;
		}
	}
	DMmotor[YAW_D].targetPos = para.initial_yaw_D;
	DMmotor[PITCH_U].setPos = para.initial_pitch_U;
	DMmotor[PITCH_U].setSpeed = 1.0f;
	DMmotor[PITCH_D].setSpeed = 1.0f;
	DMmotor[PITCH_D].setPos = para.initial_pitch_D;
	can1_motor[3].setangle = para.initial_yaw_U;
	pantile.mark_pitch = para.initial_pitch_U;
	pantile.mark_yaw_U = para.initial_yaw_U;
	pantile.mark_yaw_D = para.initial_yaw_D;
}


void CONTROL::PANTILE::Control_Pantile(int32_t ch_yaw, int32_t ch_pitch)
{
	ch_pitch *= (-1.f);
	ch_yaw *= (1.f);//方向相反修改这里正负
	const float yaw_adjangle = 0.00002f;
	const float pitch_adjangle = 0.00002f; // 每周期 pitch 增量，按手感调大调小
	ctrl.pantile.mark_yaw_D -= (float)(yaw_adjangle * ch_yaw);
	ctrl.pantile.mark_pitch -= (float)(pitch_adjangle * ch_pitch);
}

void CONTROL::PANTILE::Keep_Pantile(float angleKeep, IMU frameOfReference)
{
	float delta = 0, adjust = sensitivity;
	delta = ctrl.GetDelta(angleKeep - frameOfReference.GetAngleYaw());
	if (delta <= -PI) delta += 2 * PI;
	else if (delta >= PI) delta -= 2 * PI;
	if (abs(delta) >= 0.001f) mark_yaw_D += pantile_PID.Delta(delta);
}
void CONTROL::CHASSIS::Keep_Direction()
{
	const float yaw = DMmotor[YAW_D].GetPosition() - para.initial_yaw_D;
	const float c = cosf(yaw);
	const float s = sinf(yaw);
	const float vx = speed_x;
	const float vy = speed_y;
	speedx = vx * c - vy * s;
	speedy = vx * s + vy * c;
}

void CONTROL::CHASSIS::Update()
{
	if (ctrl.mode == RESET|| ctrl.mode == FOLD|| ctrl.mode == UNFOLD)
	{
		ctrl.chassis.speedx = 0.f;
		ctrl.chassis.speedy = 0.f;
		ctrl.chassis.speedz = 0.f;
	}
	else if (ctrl.mode == FOLLOW)
	{ 
		Keep_Direction();
		ctrl.chassis.speedz = ctrl.chassis.speed_z;
	}
	else if (ctrl.mode == FOLLOWSPIN)
	{
		Keep_Direction();
		ctrl.chassis.speedz = ctrl.chassis.speed_z;
	}
	
}

void CONTROL::PANTILE::Update()
{
	DMmotor[YAW_D].tiffSpeed = 0.f;
	if (mark_yaw_D > PI) mark_yaw_D -= 2 * PI;
	if (mark_yaw_D < -PI) mark_yaw_D += 2 * PI;
	if (ctrl.pantile.mark_pitch >= max_pitch)  ctrl.pantile.mark_pitch = max_pitch;//picth上下限幅
	if (ctrl.pantile.mark_pitch <= min_pitch) ctrl.pantile.mark_pitch = min_pitch;
	if (can1_motor[3].setangle >= max_yaw) can1_motor[3].setangle = max_yaw;//小yaw限幅
	if (can1_motor[3].setangle <= min_yaw) can1_motor[3].setangle = min_yaw;

	if (ctrl.mode == RESET)
	{
		/*DMmotor[PITCH_U].setPos = para.stretch_pitch_U;
		DMmotor[PITCH_D].setPos = para.stretch_pitch_D;*/
		DMmotor[YAW_D].targetPos = DMmotor[YAW_D].GetPosition();
	}
	else if (ctrl.mode == FOLD)
	{
		DMmotor[PITCH_U].setPos = para.stretch_pitch_U;
		DMmotor[PITCH_D].setSpeed = 0.6f;
		if (sqrtf(DMmotor[PITCH_U].pos - para.stretch_pitch_U) < 0.1)
		{
			DMmotor[PITCH_D].setPos = para.initial_pitch_D;
			DMmotor[PITCH_U].setPos = para.initial_pitch_U;
		}
		DMmotor[YAW_D].targetPos = DMmotor[YAW_D].GetPosition();
	}
	else if (ctrl.mode == UNFOLD)
	{
		DMmotor[PITCH_U].setPos = para.stretch_pitch_U;
		DMmotor[PITCH_D].setPos = para.stretch_pitch_D;
		DMmotor[YAW_D].targetPos = DMmotor[YAW_D].GetPosition();
	}
	else if (ctrl.mode == FOLLOW)
	{
		DMmotor[PITCH_U].setPos = mark_pitch;
		DMmotor[YAW_D].targetPos = mark_yaw_D;
	}
	else if (ctrl.mode == FOLLOWSPIN)
	{
		if (sqrtf(DMmotor[PITCH_D].pos - para.stretch_pitch_D) < 0.1)
		{
			DMmotor[PITCH_U].setPos = mark_pitch;
		}
		if (board.IsOnline() && board.State.rsv == BOARD_STATE_PHYSICAL_SPEED)
			DMmotor[YAW_D].tiffSpeed = -BoardDecodeSpeed(board.State.wz);
		/*Keep_Pantile(keep_angle, imu_pantile);*/
		DMmotor[YAW_D].targetPos = mark_yaw_D;


	}
	pos_error = ctrl.GetDelta(DMmotor[YAW_D].targetPos - DMmotor[YAW_D].GetPosition()); //最短路径：把角度误差归一化到 [-PI, PI]
	DMmotor[YAW_D].targetSpeed = yaw_PID[PANTILE::POS].Position(pos_error, 10000.f);
	speed_error = DMmotor[YAW_D].tiffSpeed + DMmotor[YAW_D].targetSpeed - DMmotor[YAW_D].GetSpeed();
	DMmotor[YAW_D].setTorque = yaw_PID[PANTILE::SPEED].Position(speed_error, 10000.f);



}

void CONTROL::SHOOTER::Update()
{
	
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

