/**
 * @file    board_protocol.h
 * @brief   底盘板 <-> 云台板 板间 CAN 链路协议定义
 *
 * 链路规格（与队伍约定）：
 *   - 标准帧（11 位 ID），1 Mbps，DLC = 8
 *   - 两条独立帧：0x120 云台 -> 底盘，0x121 底盘 -> 云台
 *   - 每条帧 3 ms 一发（333 Hz），由 1 ms 发送任务三分频得到
 *   - 序号在第 8 字节的低 4 位，循环 0~15：
 *     只用于统计丢帧和识别重复帧，不参与控制。
 *     发送端只有"真正发出去"的帧才推进序号，发送失败就用同一序号重发，
 *     因此接收端看到的序号跳变一定对应链路上真实丢掉的帧数。
 *   - 不加应用层 CRC：CAN 自带 CRC15 + ACK，8 字节短帧只需要
 *     "序号 + 超时" 就能发现丢帧和过期
 *
 * ID 规划
 *   注意：0x100 ~ 0x10F 已被 HTmotor.cpp 里的达妙 DM 电机占用
 *   （使能/控制帧 = 0x100 + motorID），所以板间基址取 0x120，不是 0x100。
 */
#ifndef BOARD_PROTOCOL_H
#define BOARD_PROTOCOL_H

#include <stdint.h>

#define BOARD_ID_BASE           0x120U
#define ID_G2C_CTRL             (BOARD_ID_BASE + 0x0U)  /* 云台 -> 底盘 */
#define ID_C2G_STATE            (BOARD_ID_BASE + 0x1U)  /* 底盘 -> 云台 */

/* 本链路预留给板间通信的 ID 范围：0x120 ~ 0x12F */
#define BOARD_ID_FIRST          BOARD_ID_BASE
#define BOARD_ID_LAST           (BOARD_ID_BASE + 0x0FU)

/* 时间参数
 *   BOARD_PERIOD_MS ：对端发帧周期，单位毫秒（3 ms = 333 Hz）
 *
 *   下面两个阈值的单位就是毫秒：BoardComm::Tick1ms() 用 xTaskGetTickCount()
 *   的差值算"距上一帧多少毫秒"，跟任务周期无关，改任务频率不用改这两个数。
 *
 *   取值（按 3 ms/帧）：告警 ≈ 17 帧周期(50 ms)，离线 ≈ 50 帧周期(150 ms)。
 *   比最初的 30/100 多留了一半余量，用来吸收 5 ms 取数粒度、偶发 burst
 *   丢帧和总线瞬时拥塞；断链后最多只用到 150 ms 的过期指令。
 *
 *   !!! 必须与底盘板 board_protocol.h 保持一致 !!!
 *   两边阈值不同会导致"同一条链路、两块板判定时刻不一致"。
 *
 *   历史备注：曾经因为发送端邮箱被"无应答的电机帧"占死、帧率掉到 ~15 Hz，
 *   临时放宽到 150/300；发送端修好后已恢复为 50/150。以后若再看到帧率骤降
 *   （rxCount_ 一秒远低于 333），先查发送端邮箱，不要靠放宽阈值来掩盖。
 */
#define BOARD_PERIOD_MS         3U      /* 设计帧周期（ms）             */
#define BOARD_WARN_MS           50U     /* 无帧 -> 警告   (50 ms ≈17帧)  */
#define BOARD_OFFLINE_MS        150U    /* 无帧 -> 离线   (150 ms ≈50帧) */
#define BOARD_ONLINE_FRAMES     3U      /* 初始化 -> 在线    */
#define BOARD_RECOVER_FRAMES    10U     /* 恢复 -> 在线      */

/* 节点编号，仅用于日志 */
#define BOARD_NODE_CHASSIS      0U
#define BOARD_NODE_GIMBAL       1U

/* 底盘状态位 */
#define BOARD_ST_POWER_LIMIT    0x01U
#define BOARD_ST_SUPERCAP_OK    0x02U
#define BOARD_ST_DISABLED       0x04U
#define BOARD_ST_ONLINE         0x08U

// Speed-unit revision. Old RPM frames leave these fields at zero.
constexpr uint8_t BOARD_CTRL_PHYSICAL_SPEED = 0x01U;
constexpr uint8_t BOARD_STATE_PHYSICAL_SPEED = 1U;
constexpr uint8_t BOARD_MODE_STOP = 0U;
constexpr uint8_t BOARD_MODE_FOLLOW = 1U;
constexpr uint8_t BOARD_MODE_FOLLOW_SPIN = 2U;

#pragma pack(push, 1)

//云台 -> 底盘：运动指令 + 云台反馈
typedef struct
{
    int16_t vx;         /* linear velocity X, mm/s */
    int16_t vy;         /* linear velocity Y, mm/s */
    int16_t wz;         /* angular velocity Z, mrad/s */
    int8_t  yaw_deg;    /* 云台相对角，-180 ~ 180 度 */
    uint8_t seq  : 4;   /* 序号 0~15，溢出回绕 */
    uint8_t mode : 2;   /* 应用层模式 */
    uint8_t flags: 2;   /* bit 0: physical speed units */
} GimbalToChassis;

//底盘 -> 云台：实际运动量 + 底盘状态
typedef struct
{
    int16_t vx;         /* linear velocity X, mm/s */
    int16_t vy;         /* linear velocity Y, mm/s */
    int16_t wz;         /* angular velocity Z, mrad/s */
    uint8_t status;     /* BOARD_ST_* 状态位 */
    uint8_t seq : 4;    /* 序号 0~15 */
    uint8_t rsv : 4;    /* speed-unit revision */
} ChassisToGimbal;

#pragma pack(pop)

// 控制层用 m/s、rad/s，协议帧用 mm/s、mrad/s。
int16_t BoardEncodeSpeed(float value);
inline float BoardDecodeSpeed(int16_t value) { return value * 0.001f; }

/* 编译期保险：结构体长度一旦变化就报错，避免悄悄破坏对端解析 */
static_assert(sizeof(GimbalToChassis) == 8, "GimbalToChassis 必须正好 8 字节");
static_assert(sizeof(ChassisToGimbal) == 8, "ChassisToGimbal 必须正好 8 字节");

/* ------------------------------------------------------------------ */
/* 打包：把要上总线的变量填进帧（应用量与帧字段的唯一对应处）          */
/* 两块板共用同一份实现，所以只收数值参数，不读任何全局量。            */
/* ------------------------------------------------------------------ */

/**
 * @brief 底盘 -> 云台：填一帧状态
 * @note  seq 由 BoardComm::SendState() 填写，这里不碰
 */
void BoardPackState(ChassisToGimbal& out, int16_t vx, int16_t vy, int16_t wz, uint8_t status);

/**
 * @brief 云台 -> 底盘：填一帧指令
 * @param yawDeg 云台相对角，-180 ~ 180 度
 * @param mode   应用层模式，只有 2 位
 * @param flags  应用层标志，只有 2 位
 * @note  seq 由 BoardComm::SendControl() 填写，这里不碰
 */
void BoardPackCtrl(GimbalToChassis& out, int16_t vx, int16_t vy, int16_t wz,
                   int8_t yawDeg, uint8_t mode, uint8_t flags);

#endif /* BOARD_PROTOCOL_H */
