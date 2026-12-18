/**
 * @file    board.cpp
 * @brief   板间 CAN 链路实现（底盘 <-> 云台）
 * 并发模型
 *   - OnCanRx()     跑在 CAN1/CAN2 RX0 中断里（优先级 6）
 *   - SendControl() 跑在周期任务里
 *   - Tick1ms()     跑在 1 ms 任务里
 *   - Get*()        跑在任务里，在短临界区内拷贝影子帧
 *   临界区会屏蔽优先级数值 >= configMAX_SYSCALL_INTERRUPT_PRIORITY 的中断。
 *   请保证 CAN 的 RX0 中断优先级（当前 6）不低于该阈值，否则中断可能在
 *   任务拷贝影子帧的过程中写入，导致读到半新半旧的数据。
 *   默认 FreeRTOSConfig 里该阈值是 5，优先级 6 会被屏蔽，拷贝是安全的。
 */
#include "board.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "motor.h"
#include "control.h"

/* ------------------------------------------------------------------ */
/* 帧序号工具：0~15 循环，只在本文件使用                               */
/* ------------------------------------------------------------------ */


/* 当前待发序号：只取低 4 位，不推进。发送成功后才调 BoardSeqAdvance() */
static uint8_t BoardSeqCurrent(uint8_t next)
{
    return (uint8_t)(next & 0x0FU);
}

/* 序号推进到下一帧：只有真正发出去的那一帧才允许消耗序号 */
static uint8_t BoardSeqAdvance(uint8_t next)
{
    return (uint8_t)((next + 1U) & 0x0FU);
}

//实收序号相对期望序号的差值：0 连续，1~6 丢了几个，7~15 重复或乱序
static uint8_t BoardSeqGap(uint8_t expected, uint8_t got) 
{
    return (uint8_t)((got - expected) & 0x0FU);
}

//这一帧是不是旧帧（重复或乱序）
static bool BoardSeqIsStale(uint8_t lastSeq, uint8_t seq)
{
    if (lastSeq == 0xFFU)
    {
        return false;   /* 上电第一帧，还没有参考值 */
    }
    return BoardSeqGap((uint8_t)((lastSeq + 1U) & 0x0FU), seq) >= 7U;
}

void BoardComm::Reset()
{
    bus_        = nullptr;
    txId_       = 0;
    rxId_       = 0;
    nodeId_     = BOARD_NODE_GIMBAL;
    txSeq_      = 0;
    trans_div   = 0;
    txRetry_    = false;
    lastSeq_    = 0xFF;
    state_      = LINK_INIT;
    recoverCnt_ = 0;
    timeoutCnt_ = 0;
    lastRxTick_ = xTaskGetTickCount();
    freshCtrl_  = false;
    freshState_ = false;
    lost_       = 0;
    rxCount_    = 0;
    txErrors_   = 0;
    staleCnt_   = 0;
    memset(&shadowCtrl_, 0, sizeof(shadowCtrl_));
    memset(&Ctrl, 0, sizeof(Ctrl));
    memset(&State, 0, sizeof(State));
}

void BoardComm::Init(CAN* bus, uint32_t txId, uint32_t rxId, uint8_t nodeId)//初始化双板通信
{
    Reset();
    bus_    = bus;
    txId_   = txId;
    rxId_   = rxId;
    nodeId_ = nodeId;
}

void BoardComm::OnCanRx(const CAN& source, uint32_t stdId, const uint8_t* data)
{
    if (&source != bus_ || stdId != rxId_ || !data)
        return;
    GimbalToChassis packet;
    memcpy(&packet, data, sizeof(packet));
    if (!(packet.flags & BOARD_CTRL_PHYSICAL_SPEED))
        return;

    ++rxCount_;
    if (BoardSeqIsStale(lastSeq_, packet.seq))
    {
        ++staleCnt_;
        return;
    }
    CheckSeq(packet.seq);
    shadowCtrl_ = packet;
    freshCtrl_ = true;
    lastRxTick_ = xTaskGetTickCountFromISR();
    OnValidFrame();
}

void BoardComm::CheckSeq(uint8_t seq)//统计丢帧数
{
    /* 第一帧没有参考值，直接记录 */
    if (lastSeq_ == 0xFF)
    {
        lastSeq_ = seq;
        return;
    }
    /* 按期待值算差值：0 = 连续，1~6 = 中间丢了几个，7~15 = 重复或乱序 */
    uint8_t expect = (uint8_t)((lastSeq_ + 1U) & 0x0FU);
    uint8_t delta  = BoardSeqGap(expect, seq);
    /* 只统计已经接收的帧的丢帧数 */
    if (delta != 0U && delta < 7U)
    {
        lost_ += delta;
    }
    lastSeq_ = seq;
}

void BoardComm::OnValidFrame()//根据收到的帧更新链路状态
{
    switch (state_)
    {
    case LINK_INIT:
        /* 连续若干帧才认为对端真的在线，避免上电毛刺 */
        if (++recoverCnt_ >= BOARD_ONLINE_FRAMES)
        {
            state_      = LINK_ONLINE;
            recoverCnt_ = 0;
        }
        break;
    case LINK_OFFLINE:
        /* 第一帧回来进入恢复态，计数从 1 开始 */
        state_      = LINK_RECOVER;
        recoverCnt_ = 1;
        break;
    case LINK_RECOVER:
        if (++recoverCnt_ >= BOARD_RECOVER_FRAMES)//满足10帧判定为恢复在线
        {
            state_      = LINK_ONLINE;
            recoverCnt_ = 0;
        }
        break;
    default: 
        state_      = LINK_ONLINE;
        recoverCnt_ = 0;
        break;
    }
}

void BoardComm::Tick1ms()
{
    /* 用 1 kHz 系统节拍算"距上一帧多少毫秒"，不再依赖本函数被调用的周期。
       32 位无符号相减天然处理回绕（1 kHz 下约 49 天一圈）。 */
    taskENTER_CRITICAL();
    const uint32_t now     = xTaskGetTickCount();
    const uint32_t silence = now - lastRxTick_;

    /* 仅供调试观察：饱和到 0xFFFF，避免溢出后看起来像"刚收到帧" */
    timeoutCnt_ = (silence > 0xFFFFU) ? (uint16_t)0xFFFFU : (uint16_t)silence;

    /* 先告警：还没到离线阈值，但数据已经不可信 */
    if (state_ == LINK_ONLINE && silence > BOARD_WARN_MS)
    {
        state_ = LINK_WARN;
    }
    /* 再离线：超过阈值就进入安全态，对外输出清零 */
    if (state_ != LINK_OFFLINE &&
        silence > BOARD_OFFLINE_MS)
    {
        state_ = LINK_OFFLINE;
        EnterSafe();
        lastSeq_ = 0xFFU;
        recoverCnt_ = 0;
    }
    taskEXIT_CRITICAL();
}

void BoardComm::EnterSafe()
{
    /* 绝不能继续复用上一帧指令：同时清影子帧和"有新数据"标志，
       调用方拿到的是 0 速度和 false */
    memset(&shadowCtrl_, 0, sizeof(shadowCtrl_));
    memset(&Ctrl, 0, sizeof(Ctrl));
    freshCtrl_  = false;
    freshState_ = false;
}

/* ------------------------------------------------------------------ */
/* 访问接口                                                           */
/* ------------------------------------------------------------------ */

bool BoardComm::GetControl(GimbalToChassis& out)//将数据从影子帧拷贝到输出参数
{
    if (!freshCtrl_)
    {
        return false;
    }
    taskENTER_CRITICAL();
    out = shadowCtrl_;
    freshCtrl_  = false;
    taskEXIT_CRITICAL();
    return true;
}

bool BoardComm::IsOnline() const//判断链路是否在线
{
    return state_ == LINK_ONLINE;
}

void BoardComm::Update_ReceiveData()
{
    if (!CHASSIS_USE_BOARD_COMMAND)
        return;

    if (IsOnline() && (Ctrl.mode == BOARD_MODE_FOLLOW || Ctrl.mode == BOARD_MODE_FOLLOW_SPIN))
    {
        ctrl.mode = Ctrl.mode == BOARD_MODE_FOLLOW ? CONTROL::FOLLOW : CONTROL::FOLLOWSPIN;
        ctrl.chassis.speed_x = BoardDecodeSpeed(Ctrl.vx);
        ctrl.chassis.speed_y = BoardDecodeSpeed(Ctrl.vy);
        ctrl.chassis.speed_z = BoardDecodeSpeed(Ctrl.wz);
    }
    else
    {
        ctrl.mode = CONTROL::RESET;
        ctrl.chassis.speed_x = ctrl.chassis.speed_y = ctrl.chassis.speed_z = 0.f;
    }
}

void BoardComm::Board_Receive(void)// 每 5 ms 调一次：把影子帧拷贝到本地缓存
{
    Tick1ms();
	GetControl(Ctrl); /* 有新指令就拷进 board.Ctrl */
    Update_ReceiveData();
}

void BoardComm::Update_TransmitData()
{
    float vx, vy, wz;
    ctrl.chassis.EstimateVelocity(vx, vy, wz);
    const uint8_t status = (IsOnline() ? BOARD_ST_ONLINE : 0U)
                         | (ctrl.mode == CONTROL::RESET ? BOARD_ST_DISABLED : 0U);
    BoardPackState(State, BoardEncodeSpeed(vx), BoardEncodeSpeed(vy), BoardEncodeSpeed(wz), status);
}

void BoardComm::SendState(ChassisToGimbal msg)//底盘->云台发送
{
    if (bus_ == nullptr)
    {
        return;
    }
    /* 先把"当前待发序号"填进帧，发送成功之后才推进 txSeq_。
       失败（邮箱满 / HAL_BUSY / 总线异常）时序号原地不动，下一次用同一个
       序号重发：这样接收端看到的序号差只反映真实丢帧，不会被"发失败的尝试"
       虚增，也就不容易跨过 BoardSeqIsStale() 的 接收窗口。 */
    msg.seq = BoardSeqCurrent(txSeq_);
    if (bus_->Transmit(txId_, (const uint8_t*)&msg, (uint8_t)sizeof(msg)) != HAL_OK)
    {
        txErrors_++;
        txRetry_ = true;    /* 下一毫秒用同一序号重发 */
        return;
    }
    txSeq_   = BoardSeqAdvance(txSeq_);
    txRetry_ = false;
}

/* 每 1 ms 调一次，内部每 3 次发一帧：采集本板状态 -> 打包 -> 发送（发送侧） */
void BoardComm::Board_Transmit(void)
{
    /* 1 kHz 任务 / 3 = 333 Hz 发送；
       上一帧没发出去（txRetry_）就不等分频点，下一个 1 ms 用同一序号重发 */
    if (!txRetry_ && ++trans_div < 3U)
    {
        return;
    }
    trans_div = 0;
    Update_TransmitData();
    SendState(State);
}