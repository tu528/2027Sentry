#include "motor.h"
#include "gpio.h"
#include "HTmotor.h"
#include "imu.h"
#define DEG_TO_RAD 0.017453292f  // π / 180
Motor::Motor(const motor_type type, const motor_mode mode, const function_type function, const uint32_t id, PID _speed, PID _position, PID _speed2)
	: ID(id)
	, type(type)
	, mode(mode)
{
	getmax(type);
	memcpy(&pid[speed], &_speed, sizeof(PID));
	memcpy(&pid[position], &_position, sizeof(PID));
	memcpy(&pid[speed2], &_speed2, sizeof(PID));
	this->function = function;
}


Motor::Motor(const motor_type type, const motor_mode mode, const function_type function, const uint32_t id, PID _speed, PID _position)
	: ID(id)
	, type(type)
	, mode(mode)
{
	getmax(type);
	memcpy(&pid[speed], &_speed, sizeof(PID));
	memcpy(&pid[position], &_position, sizeof(PID));
	this->function = function;
}

Motor::Motor(const motor_type type, const motor_mode mode, const function_type function, const uint32_t id, PID _speed)
	: ID(id)
	, type(type)
	, mode(mode)
{
	getmax(type);
	memcpy(&pid[speed], &_speed, sizeof(PID));
	this->function = function;
}

void Motor::StatusIdentifier(int32_t torque_current)
{
	if (torque_current == old_torque_current)
		disconnectCount++;
	else
		disconnectCount = 0;

	if (disconnectCount >= disconnectMax)
	{
		disconnectCount = disconnectMax;
		if (old_torque_current == 0)
			m_status = UNCONNECTED;
		else
			m_status = DISCONNECTED;
	}
	else
		m_status = FINE;

	old_torque_current = torque_current;
}
uint8_t Motor::getStatus()const
{
	return (uint8_t)m_status;
}
void Motor::Ontimer(uint8_t idata[][8], uint8_t* odata)//idate: receive;odate: trainsmit;RC
{
	uint32_t trainsmit_or_receive_ID = this->ID - ID1;

	//----------------------------------------------------------------
	/*if (this->type == M6020)
	{
		trainsmit_or_receive_ID += 4;
	}*/
	//----------------------------------------------------------------
	this->torque_current = getword(idata[trainsmit_or_receive_ID][4], idata[trainsmit_or_receive_ID][5]);
	this->StatusIdentifier(this->torque_current);
	this->angle[now] = getword(idata[trainsmit_or_receive_ID][0], idata[trainsmit_or_receive_ID][1]);
	this->temperature = idata[trainsmit_or_receive_ID][6];
	//Get currrent speed

	motor_status = 0;
	const bool over_temperature = temperature > 70;
	if (over_temperature) {
		setspeed = 0;
	}

	if (type == EC60)
	{
		curspeed = static_cast<float>(getdeltaa(angle[now] - angle[pre])) / T / 8192.f * 60.f;
	}
	else {
		curspeed = getword(idata[trainsmit_or_receive_ID][2], idata[trainsmit_or_receive_ID][3]);
	}
	//----------------------------------------------------------------
	/*if (this->type == M6020)
	{
		trainsmit_or_receive_ID -= 4;
	}*/
	//----------------------------------------------------------------
	recorded_the_Laps();

	if (!over_temperature && enabled)
	{
		if (mode == ACE)
		{
			const TickType_t now = xTaskGetTickCount();
			if (ace_state == ACE_IDLE)
			{
				setangle = static_cast<float>(sum_angle) + FEEDER_STEP_COUNTS;
				pid[position].Clear();
				pid[speed].Clear();
				ace_timer = now;
				ace_jam_timer = 0;
				ace_retry = 0;
				ace_state = ACE_FORWARD;
			}

			if (ace_state == ACE_FORWARD)
			{
				if (fabsf(setangle - static_cast<float>(sum_angle)) <= 400.0f) // 到位容差
				{
					ace_retry = 0;
					setangle += FEEDER_STEP_COUNTS; // 前进到下一个弹位
					ace_timer = now;
					ace_jam_timer = 0;
				}
				else
				{
					// 大电流且转速上不去持续 80ms 提前判堵；单步超过 350ms 也判堵
					const int32_t abs_current = torque_current < 0 ? -torque_current : torque_current;
					const int32_t abs_speed = curspeed < 0 ? -curspeed : curspeed;
					if (abs_current >= 3800 && abs_speed < 150)
					{
						if (ace_jam_timer == 0)
							ace_jam_timer = now;
					}
					else
					{
						ace_jam_timer = 0;
					}

					if ((ace_jam_timer != 0 && now - ace_jam_timer >= pdMS_TO_TICKS(80)) ||
						now - ace_timer >= pdMS_TO_TICKS(350))
					{
						if (ace_retry >= 3)
						{
							ace_state = ACE_FAULT;
						}
						else
						{
							++ace_retry;
							setangle = static_cast<float>(sum_angle) - FEEDER_BACK_COUNTS;
							pid[position].Clear();
							pid[speed].Clear();
							ace_timer = now;
							ace_jam_timer = 0;
							ace_state = ACE_REVERSE;
						}
					}
				}
			}
			else if (ace_state == ACE_REVERSE)
			{
				if (fabsf(setangle - static_cast<float>(sum_angle)) <= 400.0f) // 回退到位
				{
					ace_state = ACE_COOLDOWN;
					ace_timer = now;
					ace_jam_timer = 0;
					pid[position].Clear();
					pid[speed].Clear();
				}
				else if (now - ace_timer >= pdMS_TO_TICKS(300))
				{
					ace_state = ACE_FAULT;
				}
			}
			else if (ace_state == ACE_COOLDOWN)
			{
				if (now - ace_timer >= pdMS_TO_TICKS(80)) // 回退后停 80ms 再试
				{
					setangle = static_cast<float>(sum_angle) + FEEDER_STEP_COUNTS;
					ace_timer = now;
					ace_jam_timer = 0;
					pid[position].Clear();
					pid[speed].Clear();
					ace_state = ACE_FORWARD;
				}
			}

			if (ace_state == ACE_FORWARD || ace_state == ACE_REVERSE)
			{
				const float position_error = setangle - static_cast<float>(sum_angle);
				const float position_speed = pid[position].Position(position_error, 10000.f);
				const float limit = static_cast<float>(maxspeed);
				setspeed = static_cast<int32_t>(fmaxf(-limit, fminf(limit, position_speed)));
				current = pid[speed].Position(static_cast<float>(setspeed - curspeed), 10000.f);
				if (ace_state == ACE_REVERSE)
					current = setrange(current, 8000); // 反向退弹电流限
				else
					current = setrange(current, 5500); // 前向电流限，避免硬挤弹
				setcurrent = current;
			}
			else
			{
				current = 0;
				setspeed = 0;
				setcurrent = 0;
			}
		}
		else if (mode == POS)
		{
			setspeed = pid[position].Position(getdeltaa((int16_t)(setangle - angle[0])), 10000.f); // 最短路径
			current = pid[speed].Position(setspeed - curspeed, 10000.f);
			setcurrent = current;
		}
		else if (mode == SPD)
		{
			// 转速给定限幅
			setspeed = setrange(setspeed, maxspeed);
			current = pid[speed].Position(static_cast<float>(setspeed - curspeed), 10000.f);
			setcurrent = current;
		}
	}
	else
	{
		current = 0;
		if (mode == ACE)
		{
			ace_state = ACE_IDLE;
			ace_retry = 0;
			ace_jam_timer = 0;
			setspeed = 0;
		}
	}

	// 超转速保护：反馈转速超过电机上限 20% 时切断输出
	const int32_t abs_speed = curspeed < 0 ? -curspeed : curspeed;
	if (abs_speed > static_cast<int32_t>(maxspeed) + maxspeed / 5)
		current = 0;

	GetDistanceFromMechanicalAngle();
	angle[pre] = angle[now];
	current = setrange(current, maxcurrent);
	odata[trainsmit_or_receive_ID * 2] = (current & 0xff00) >> 8;//高八位
	odata[trainsmit_or_receive_ID * 2 + 1] = current & 0x00ff;
}
void Motor::recorded_the_Laps() {
	int16_t delta = angle[now] - angle[pre];
	// 处理回绕：顺时针
	if (delta > 8192 / 2)
		delta -= 8192;
	// 处理回绕：逆时针
	else if (delta < -8192 / 2)
		delta += 8192;

	sum_angle+= delta;
//	round_count = total_count / encoder_resolution;
}

uint8_t initial_cnt=0;
void Motor::GetDistanceFromMechanicalAngle() {
	if (initial_cnt<5)
	initial_cnt++;
	distance=(6.2831853f/ 8192.0f)*sum_angle * (WHEEL_RADIUS_MM / GEAR_RATIO)-initial_x;  // 单位：mm

	if(initial_cnt<3)
	initial_x = distance;
}

void Motor::getmax(const type_t type)
{
	adjspeed = 3000;
	switch (type)
	{
	case M3508:
		maxcurrent = 16384;
		maxspeed = 7000; // 摩擦轮转速上限，按实际机构修改
		break;
	case M3510:
		maxcurrent = 13000;
		maxspeed = 9000;
		break;
	case M2310:
		maxcurrent = 13000;
		maxspeed = 9000;
		adjspeed = 1000;
		break;
	case EC60:
		maxcurrent = 5000;
		maxspeed = 300;
		break;
	case M6623:
		maxcurrent = 5000;
		maxspeed = 300;
		break;
	case M6020:
		maxcurrent = 30000;
		maxspeed = 200;
		adjspeed = 80;
		break;
	case M2006:
		maxcurrent = 10000;
		adjspeed = 1000;
		maxspeed = 3000;
		break;
	default:;
	}
}

int16_t Motor::getdeltaa(int16_t diff)
{
	if (diff <= -4096)
		diff += 8192;
	else if (diff > 4096)
		diff -= 8192;
	return diff;
}

int16_t Motor::getword(const uint8_t high, const uint8_t low)
{
	const int16_t word = high;
	return (word << 8) + low;
}

int32_t Motor::setrange(const int32_t original, const int32_t range)
{
	return std::max(std::min(range, original), -range);
}

