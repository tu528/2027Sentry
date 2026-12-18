/**
 * @file    board_protocol.cpp
 * @brief   板间协议的纯逻辑实现：帧打包
 *
 * 这里刻意不依赖 CAN / FreeRTOS / HAL，只做纯函数，可以单独编译和测试。
 * 帧结构体、ID、时序常量仍然留在 board_protocol.h。
 */
#include "board_protocol.h"
#include <cmath>

int16_t BoardEncodeSpeed(float value)
{
    if (!std::isfinite(value))
        return 0;
    const float milli = value * 1000.f;
    return static_cast<int16_t>(lroundf(fmaxf(-32768.f, fminf(32767.f, milli))));
}

/* ------------------------------------------------------------------ */
/* 打包：应用变量 -> 帧字段                                            */
/* 这里就是"哪些量要走板间总线"的唯一定义处，改字段只改这两条函数。    */
/* ------------------------------------------------------------------ */

void BoardPackState(ChassisToGimbal& out, int16_t vx, int16_t vy, int16_t wz, uint8_t status)
{
    out.vx     = vx;
    out.vy     = vy;
    out.wz     = wz;
    out.status = status;
    out.rsv    = BOARD_STATE_PHYSICAL_SPEED;
}

void BoardPackCtrl(GimbalToChassis& out, int16_t vx, int16_t vy, int16_t wz,
                   int8_t yawDeg, uint8_t mode, uint8_t flags)
{
    out.vx      = vx;
    out.vy      = vy;
    out.wz      = wz;
    out.yaw_deg = yawDeg;
    out.mode    = (uint8_t)(mode  & 0x3U);  /* 只有 2 位，显式截断 */
    out.flags   = (uint8_t)(flags & 0x3U);
}
