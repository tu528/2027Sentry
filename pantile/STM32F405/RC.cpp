#include "label.h"
#include "RC.h"
#include "control.h"
#include <cstring>

void RC::Init(UART* huart, USART_TypeDef* Instance, const uint32_t BaudRate)
{
	huart->Init(Instance, BaudRate).DMARxInit(nullptr);
	m_uart = huart;
	queueHandler = &huart->UartQueueHandler;
}

void RC::OnRC()
{
    taskENTER_CRITICAL();
    if (Online())
        RC_CheckState();
    else
        ctrl.mode = CONTROL::RESET;
    RC_Control();
    taskEXIT_CRITICAL();

	if (Shift_mode())
	{

	}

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
		ctrl.mode = CONTROL::TEST;
		break;

	case RC_STATE(UP, MID):
		ctrl.mode = CONTROL::ROTATION;
		break;

	case RC_STATE(UP, DOWN):
		ctrl.mode = CONTROL::SPINNING;
		break;

	case RC_STATE(MID, UP):
		ctrl.mode = CONTROL::FOLLOW;
		break;

	case RC_STATE(MID, MID):
		ctrl.mode = CONTROL::RESET;
		break;

	case RC_STATE(MID, DOWN):
		ctrl.mode = CONTROL::SEPARATE;
		break;

	case RC_STATE(DOWN, UP):
		ctrl.mode = CONTROL::FIRE;
		break;

	case RC_STATE(DOWN, MID):
		ctrl.mode = CONTROL::FIRE;
		break;

	case RC_STATE(DOWN, DOWN):
		ctrl.mode = CONTROL::STOP;
		break;

	default:
		break;
	}
}

bool RC::Online() const
{
    return received && HAL_GetTick() - last_frame_ms <= 100U;
}

void RC::RC_Control()
{
    const bool follow = ctrl.mode == CONTROL::FOLLOW;
    const bool spin = ctrl.mode == CONTROL::SPINNING;
    const auto physicalSpeed = [](int16_t channel, float limit) {
        if (abs(channel) < 30)
            return 0.f;
        const int32_t bounded = channel > 660 ? 660 : (channel < -660 ? -660 : channel);
        return bounded * limit / 660.f;
    };
    ctrl.chassis.speedx = follow ? physicalSpeed(rc.ch[1], CHASSIS_MAX_LINEAR_MPS) : 0.f;
    ctrl.chassis.speedy = follow ? physicalSpeed(-rc.ch[0], CHASSIS_MAX_LINEAR_MPS) : 0.f;
    ctrl.chassis.speedz = spin ? physicalSpeed(rc.ch[2], CHASSIS_MAX_YAW_RADPS) : 0.f;
}

void RC::Decode()
{
    if (!queueHandler || !*queueHandler || xQueueReceive(*queueHandler, m_frame, 0) != pdTRUE)
        return;

    uint32_t arrival;
    memcpy(&arrival, m_frame + UART_MAX_LEN - sizeof(arrival), sizeof(arrival));
    const int16_t ch0 = ((m_frame[0] | m_frame[1] << 8) & 0x07FF) - 1024;
    const int16_t ch1 = ((m_frame[1] >> 3 | m_frame[2] << 5) & 0x07FF) - 1024;
    const int16_t ch2 = ((m_frame[2] >> 6 | m_frame[3] << 2 | m_frame[4] << 10) & 0x07FF) - 1024;
    const int16_t ch3 = ((m_frame[4] >> 1 | m_frame[5] << 7) & 0x07FF) - 1024;
    const uint8_t s0 = (m_frame[5] >> 6) & 3U;
    const uint8_t s1 = (m_frame[5] >> 4) & 3U;
    if (!s0 || !s1 || abs(ch0) > 700 || abs(ch1) > 700 || abs(ch2) > 700 || abs(ch3) > 700 ||
        HAL_GetTick() - arrival > 100U)
        return;

    taskENTER_CRITICAL();
    pre_rc.s[0] = rc.s[0];
    pre_rc.s[1] = rc.s[1];
    rc.ch[0] = abs(ch0) <= 8 ? 0 : ch0;
    rc.ch[1] = abs(ch1) <= 8 ? 0 : ch1;
    rc.ch[2] = abs(ch2) <= 8 ? 0 : ch2;
    rc.ch[3] = abs(ch3) <= 8 ? 0 : ch3;
    rc.s[0] = s0;
    rc.s[1] = s1;
    pc.x = m_frame[6] | (m_frame[7] << 8);
    pc.y = m_frame[8] | (m_frame[9] << 8);
    pc.z = m_frame[10] | (m_frame[11] << 8);
    pc.press_l = m_frame[12];
    pc.press_r = m_frame[13];
    pc.key_l = m_frame[14];
    pc.key_h = m_frame[15];
    last_frame_ms = arrival;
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