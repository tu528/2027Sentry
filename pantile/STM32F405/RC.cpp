#include "label.h"
#include "RC.h"
#include "control.h"
#include "task.h"
#include <cstring>

namespace {
constexpr float CHASSIS_MAX_LINEAR_MPS = 2.5f;
constexpr float CHASSIS_MAX_YAW_RADPS = 6.f;
constexpr TickType_t RC_TIMEOUT_TICKS = pdMS_TO_TICKS(100);
}

void RC::Init(UART* huart, USART_TypeDef* Instance, const uint32_t BaudRate)
{
	huart->Init(Instance, BaudRate).DMARxInit(nullptr);
	m_uart = huart;
	queueHandler = &huart->UartQueueHandler;
}

void RC::OnRC()
{
	taskENTER_CRITICAL();
	const auto previousMode = ctrl.mode;
	if (Online())
		RC_CheckState();
	else
		ctrl.mode = CONTROL::RESET;

	const bool spinning = ctrl.mode == CONTROL::FOLLOWSPIN;
	if ((spinning && previousMode != CONTROL::FOLLOWSPIN) || (!spinning && Shift_mode()))
		ctrl.pantile.keep_angle = imu_pantile.GetAngleYaw();

	RC_Control();
	taskEXIT_CRITICAL();
}

void RC::OnPC()
{
	;
}

void RC::Update()
{
	OnRC();
	OnPC();
}

void RC::RC_CheckState() {

	switch (RC_STATE(rc.s[0], rc.s[1]))
	{
	case RC_STATE(UP, UP):
		ctrl.mode = CONTROL::UNFOLD;
		break;

	case RC_STATE(UP, MID):
		ctrl.mode = CONTROL::ROTATION;
		break;

	case RC_STATE(UP, DOWN):
		ctrl.mode = CONTROL::FOLLOWSPIN;
		break;

	case RC_STATE(MID, UP):
		ctrl.mode = CONTROL::FOLLOW;
		break;

	case RC_STATE(MID, MID):
		ctrl.mode = CONTROL::RESET;
		break;

	case RC_STATE(DOWN, UP):
		ctrl.mode = CONTROL::FIRE;
		break;

	case RC_STATE(DOWN, MID):
		ctrl.mode = CONTROL::FIRE;
		break;

	case RC_STATE(DOWN, DOWN):
		ctrl.mode = CONTROL::FOLD;
		break;

	default:
		break;
	}
}

bool RC::Online() const
{
	return received && xTaskGetTickCount() - last_frame_tick <= RC_TIMEOUT_TICKS;
}

void RC::RC_Control()
{
	const auto physicalSpeed = [](int32_t channel, float limit) {
		if (channel > -30 && channel < 30)
			return 0.f;
		const int32_t bounded = channel > 660 ? 660 : (channel < -660 ? -660 : channel);
		return bounded * limit / 660.f;
	};

	ctrl.chassis.speed_x = 0.f;
	ctrl.chassis.speed_y = 0.f;
	ctrl.chassis.speed_z = 0.f;

	switch (ctrl.mode)
	{
	case CONTROL::FOLLOW:
		ctrl.chassis.speed_x = physicalSpeed(rc.ch[1], CHASSIS_MAX_LINEAR_MPS);
		ctrl.chassis.speed_y = physicalSpeed(-rc.ch[0], CHASSIS_MAX_LINEAR_MPS);
		ctrl.pantile.Control_Pantile(rc.ch[2], rc.ch[3]);
		break;

	case CONTROL::FOLLOWSPIN:
		ctrl.chassis.speed_z = physicalSpeed(rc.ch[2], CHASSIS_MAX_YAW_RADPS);
		ctrl.chassis.speed_x = physicalSpeed(rc.ch[1], CHASSIS_MAX_LINEAR_MPS);
		ctrl.chassis.speed_y = physicalSpeed(-rc.ch[0], CHASSIS_MAX_LINEAR_MPS);
		ctrl.pantile.Control_Pantile(physicalSpeed(rc.ch[2], para.yaw_speed), 0);
		break;

	case CONTROL::FIRE:
		if (abs(rc.ch[2]) > 30 || abs(rc.ch[3]) > 30) {
			ctrl.pantile.Control_Pantile(rc.ch[2], rc.ch[3]);
		}
		break;

	case CONTROL::RESET:
		can1_motor[0].setspeed = 0;
		can1_motor[1].setspeed = 0;
		can1_motor[2].setspeed = 0;
		can1_motor[3].setspeed = 0;
		break;

	default:
		break;
	}
}

void RC::Decode()
{
	if (!queueHandler || !*queueHandler || xQueueReceive(*queueHandler, m_frame, 0) != pdTRUE)
		return;

	TickType_t arrival;
	std::memcpy(&arrival, m_frame + UART_MAX_LEN - sizeof(arrival), sizeof(arrival));
	const int16_t ch0 = ((m_frame[0] | m_frame[1] << 8) & 0x07FF) - 1024;
	const int16_t ch1 = ((m_frame[1] >> 3 | m_frame[2] << 5) & 0x07FF) - 1024;
	const int16_t ch2 = ((m_frame[2] >> 6 | m_frame[3] << 2 | m_frame[4] << 10) & 0x07FF) - 1024;
	const int16_t ch3 = ((m_frame[4] >> 1 | m_frame[5] << 7) & 0x07FF) - 1024;
	const uint8_t s0 = (m_frame[5] >> 6) & 3U;
	const uint8_t s1 = (m_frame[5] >> 4) & 3U;
	if (!s0 || !s1 || abs(ch0) > 700 || abs(ch1) > 700 || abs(ch2) > 700 || abs(ch3) > 700 ||
		xTaskGetTickCount() - arrival > RC_TIMEOUT_TICKS)
		return;

	taskENTER_CRITICAL();
	rc.ch[0] = abs(ch0) <= 8 ? 0 : ch0;
	rc.ch[1] = abs(ch1) <= 8 ? 0 : ch1;
	rc.ch[2] = abs(ch2) <= 8 ? 0 : ch2;
	rc.ch[3] = abs(ch3) <= 8 ? 0 : ch3;
	pre_rc.s[0] = rc.s[0];
	pre_rc.s[1] = rc.s[1];
	rc.s[0] = s0;
	rc.s[1] = s1;
	pc.x = m_frame[6] | (m_frame[7] << 8);
	pc.y = m_frame[8] | (m_frame[9] << 8);
	pc.z = m_frame[10] | (m_frame[11] << 8);
	pc.press_l = m_frame[12];
	pc.press_r = m_frame[13];
	pc.key_h = m_frame[15];
	pc.key_l = m_frame[14];
	last_frame_tick = arrival;
	received = true;
	taskEXIT_CRITICAL();
}

bool RC::Shift_mode()
{
	if (rc.s[0] != pre_rc.s[0] || rc.s[1] != pre_rc.s[1])
	{
		return true;
	}
	return false;
}