#include "control.h"
#include "tim.h"
#include "judgement.h"
#include "HTmotor.h"
#include "board_protocol.h"
#include "board.h"
#include "pid.h"
#include "motor.h"


namespace
{
constexpr float INV_SQRT_2 = 0.70710678118f;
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
	if (ctrl.mode == FOLLOWSPIN)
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
        float vx, vy, wz;
        ctrl.chassis.EstimateVelocity(vx, vy, wz);
        DMmotor[0].tiffSpeed = wz;
		ctrl.pantile.Keep_Pantile(keep_angle, imu_pantile);
		DMmotor[0].targetPos = mark_yaw;
	}
	pos_error = ctrl.GetDelta(DMmotor[0].targetPos - DMmotor[0].GetPosition()); //最短路径：把角度误差归一化到 [-PI, PI]
	DMmotor[0].targetSpeed = yaw_PID[PANTILE::POS].Position(pos_error, 10000.f);
	speed_error = DMmotor[0].tiffSpeed + DMmotor[0].targetSpeed - DMmotor[0].GetSpeed();
	DMmotor[0].setTorque = yaw_PID[PANTILE::SPEED].Position(speed_error, 10000.f);

}


void CONTROL::CHASSIS::Update()
{
    if (ctrl.mode != FOLLOW && ctrl.mode != FOLLOWSPIN)
    {
        for (auto& wheel : can1_motor)
            wheel.setspeed = 0;
        return;
    }

    // 把云台参考系下的平移指令转到底盘坐标系。
    const float yawOffset = ctrl.GetDelta(DMmotor[0].GetPosition() - para.initial_yaw);
    const float c = cosf(yawOffset);
    const float s = sinf(yawOffset);
    const float speedx = speed_x * c - speed_y * s;
    const float speedy = speed_x * s + speed_y * c;
    const float speedz = ctrl.mode == FOLLOWSPIN ? speed_z : 0.f;

    const float linear = hypotf(speedx, speedy);
    const float linearScale = linear > config.max_linear_mps ? config.max_linear_mps / linear : 1.f;
    const float vx = speedx * linearScale * INV_SQRT_2;
    const float vy = speedy * linearScale * INV_SQRT_2;
    const float yaw = fmaxf(-config.max_yaw_radps, fminf(config.max_yaw_radps, speedz));
    const float rotation = yaw * config.center_to_wheel_m;
    const float wheel_speed_mps[CHASSIS_MOTOR_NUM] = {
         vx + vy + rotation, // 左前
         vx - vy + rotation, // 左后
        -vx - vy + rotation, // 右后
        -vx + vy + rotation  // 右前
    };

    const float wheelLimit = fminf(config.max_wheel_mps,
                                 CHASSIS_MOTOR_MAX_RPM * CHASSIS_MPS_PER_RPM);
    float scale = 1.f;
    for (float speed : wheel_speed_mps)
    {
        if (fabsf(speed) > wheelLimit)
            scale = fminf(scale, wheelLimit / fabsf(speed));
    }
    const uint32_t rampSlope = fabsf(rotation) > fabsf(vx) + fabsf(vy) ? 190U * 5U : 150U * 5U;
    for (unsigned i = 0; i < CHASSIS_MOTOR_NUM; ++i)
    {
        const float rpm = config.wheel_sign[i] * wheel_speed_mps[i] * scale / CHASSIS_MPS_PER_RPM;
        can1_motor[i].setspeed = static_cast<int32_t>(Ramp(rpm, can1_motor[i].setspeed, rampSlope));
    }
}

void CONTROL::CHASSIS::EstimateVelocity(float& vx, float& vy, float& wz) const
{
    float wheel_speed_mps[CHASSIS_MOTOR_NUM];
    for (unsigned i = 0; i < CHASSIS_MOTOR_NUM; ++i)
        wheel_speed_mps[i] = can1_motor[i].curspeed * config.wheel_sign[i] * CHASSIS_MPS_PER_RPM;

    vx = (wheel_speed_mps[0] + wheel_speed_mps[1] - wheel_speed_mps[2] - wheel_speed_mps[3])
         * (0.5f * INV_SQRT_2);
    vy = (wheel_speed_mps[0] - wheel_speed_mps[1] - wheel_speed_mps[2] + wheel_speed_mps[3])
         * (0.5f * INV_SQRT_2);
    wz = (wheel_speed_mps[0] + wheel_speed_mps[1] + wheel_speed_mps[2] + wheel_speed_mps[3])
         / (4.f * config.center_to_wheel_m);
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

