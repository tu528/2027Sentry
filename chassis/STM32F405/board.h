/**
 * @file    board.h
 * @brief   板间 CAN 链路（底盘 <-> 云台），500 Hz，两帧各 8 字节
 * 设计要点
 *   - 全局唯一实例 board：CAN 接收回调是 C 函数、没有 this 指针，中断里要能直接拿到它
 *   - 每块板只收一个 ID：本板监听对端那一帧，收发各一个 ID
 *   - Tick1ms() 由 Board_Receive()（DecodeTask，5 ms）调用；内部用系统节拍算毫秒差值，
 *     不再依赖调用周期，也不需要每毫秒自增计数器
 *   - Get*() 在临界区里拷贝影子帧，保证不会读到半新半旧的数据
 */
#ifndef BOARD_COMM_H
#define BOARD_COMM_H
#include "can.h"
#include "board_protocol.h"
#include "control.h"

struct BoardComm
{
    typedef enum
    {
        LINK_INIT = 0,   /* 上电，还没收到足够帧          */
        LINK_ONLINE,     /* 帧正常，数据有效              */
        LINK_WARN,       /* 超过 BOARD_WARN_MS 没收到帧   */
        LINK_OFFLINE,    /* 超过 BOARD_OFFLINE_MS，输出清零 */
        LINK_RECOVER     /* 帧回来了，等稳定计数          */
    } LinkState;
    /**
     * @brief 绑定 CAN 总线以及本板的收发 ID
     * @param bus    取 &can1 或 &can2
     * @param txId   本板发送的 ID（ID_G2C_CTRL 或 ID_C2G_STATE）
     * @param rxId   本板监听的 ID（对端那一帧的 ID）
     * @param nodeId BOARD_NODE_*，仅用于日志
     */
    void Init(CAN* bus, uint32_t txId, uint32_t rxId, uint8_t nodeId = BOARD_NODE_GIMBAL);
    void SendState(ChassisToGimbal msg);     /* 底盘板用 */
    void OnCanRx(const CAN& source, uint32_t stdId, const uint8_t* data);//中断接接受
    bool GetControl(GimbalToChassis& out);/* 取最近收到的帧，没有新帧返回 false */
    void Tick1ms();
    bool IsOnline() const;
    void Reset();
    void OnValidFrame();
    void CheckSeq(uint8_t seq);
    void EnterSafe();
	void Update_TransmitData();
    void Update_ReceiveData();

    uint8_t trans_div = 0;                  /* 发送分频计数：1 kHz 任务 / 3 = 333 Hz */
    bool    txRetry_  = false;              /* 上次发送失败：下一毫秒用同一序号重发 */
    CAN*     bus_    = nullptr;             /* 绑定的 CAN 总线（&can1 或 &can2），Init 时设定 */
    uint32_t txId_   = 0;                   /* 本板发送用的标准帧 ID */
    uint32_t rxId_   = 0;                   /* 本板监听的对端帧 ID */
    uint8_t  nodeId_ = BOARD_NODE_GIMBAL;   /* 节点编号，仅用于日志 */
    uint8_t  txSeq_  = 0;                   /* 下一个要发出去的帧序号，0~15 循环 */
    GimbalToChassis shadowCtrl_ = {};   /* 中断写：最近一帧"云台->底盘"指令      */
    GimbalToChassis Ctrl        = {};   /* 用户层读：GetControl() 拷过来的副本     */
	ChassisToGimbal State = {};         /* 用户层写：SendState() 拷过来的副本，用于发送 */

    volatile bool       freshCtrl_  = false;      /* 影子帧里有还没被取走的新指令 */
    volatile bool       freshState_ = false;      /* 影子帧里有还没被取走的新状态 */
    volatile LinkState  state_      = LINK_INIT;  /* 链路状态机的当前状态 */
    volatile uint8_t    lastSeq_    = 0xFF;       /* 上一帧的序号；0xFF 表示还没收到过帧 */
    volatile uint8_t    recoverCnt_ = 0;          /* INIT / RECOVER 阶段的连续帧计数 */
    volatile uint32_t   lastRxTick_ = 0;          /* 上一有效帧到达时的系统节拍（1 kHz = 毫秒） */
    volatile uint16_t   timeoutCnt_ = 0;          /* 距上一帧的毫秒数，仅供调试观察（饱和到 0xFFFF） */
    volatile uint32_t   lost_       = 0;          /* 对端发了但本板没收到的帧数（按序号差累加） */
    volatile uint32_t   rxCount_    = 0;          /* 收到的 ID 匹配帧总数（含旧帧） */
    volatile uint32_t   txErrors_   = 0;          /* 发送失败次数（HAL_CAN_Transmit 没返回 HAL_OK） */
    volatile uint32_t   staleCnt_   = 0;          /* 其中序号没前进的旧帧（重复/乱序）数 */

    /* 接收侧：每 1 ms 调一次，链路计时 + 把新帧取到缓存 */
    void Board_Receive(void);
    /* 发送侧：每 1 ms 调一次，内部每 3 次发一帧 */
    void Board_Transmit(void);

};
extern BoardComm board;
/*
 * ── board.h / board.cpp 的函数分组（按数据流，从底层到入口）──────────
 *
 *   工具       BoardSeqCurrent / BoardSeqAdvance / BoardSeqGap / BoardSeqIsStale
 *              帧序号运算，仅 board.cpp 内部可见
 *
 *   初始化     Reset / Init
 *              清空状态、绑定总线与收发 ID
 *
 *   接收       OnCanRx → CheckSeq → OnValidFrame
 *              中断上下文：写入影子帧、统计丢帧、推进链路状态机
 *
 *   安全       Tick1ms / EnterSafe
 *              超时计数；超过离线阈值时清空影子帧并停车
 *
 *   取数       GetControl / IsOnline
 *              任务上下文，在临界区内把影子帧拷给调用方
 *
 *   接收任务   Update_ReceiveData → Board_Receive
 *              DecodeTask 5 ms 调一次：计时 → 取数 → 喂给控制层
 *
 *   发送任务   Update_TransmitData → SendState → Board_Transmit
 *              CanTransimtTask 1 ms 调一次，内部 1/3 分频：采集 → 打包 → 发送
 *              只有发送成功才推进 txSeq_；失败则保留序号，下一毫秒原序号重发
 *
 *   调用链：
 *     CAN2_RX0 中断        → OnCanRx
 *     DecodeTask 5 ms      → Board_Receive  → Tick1ms / GetControl / Update_ReceiveData
 *     CanTransimtTask 1 ms → Board_Transmit → Update_TransmitData / SendState
 */
#endif /* BOARD_COMM_H */
