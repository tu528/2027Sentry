#include "can.h"
#include "board.h"
#include "label.h"
#include "string.h"

/* ---- 达妙电机 Master ID 分配 ----------------------------------------
 * 底盘板：1 台电机，Master ID = 1
 * 云台板：YAW / PITCH 两台共用 Master ID = 2，靠反馈帧 D[0] 低 4 位区分
 * 注意：电机 ID 必须唯一（决定控制帧 0x100+ID），Master ID 允许重复
 */
#define DM_MASTER_CHASSIS   1U
#define DM_MASTER_GIMBAL    2U
#define DM_GIMBAL_ID_MIN    2U
#define DM_GIMBAL_ID_MAX    3U

/*
* @brief		CAN 外设初始化
* @param		CAN 外设寄存器基址（CAN1 / CAN2）
*/
void CAN::Init(CAN_TypeDef* instance)
{
	hcan.Instance = instance;				// 绑定外设实例
	hcan.Init.Prescaler = 6;				// 预分频系数，与 BS1/BS2 共同决定波特率
	hcan.Init.Mode = CAN_MODE_NORMAL;		// 普通模式（非环回/静默）
	hcan.Init.SJW = CAN_SJW_1TQ;			// 重新同步跳变宽度 = 1 个时间片
	hcan.Init.BS1 = CAN_BS1_2TQ;			// 时间段 1 = 2 个时间片
	hcan.Init.BS2 = CAN_BS2_4TQ;			// 时间段 2 = 4 个时间片
	hcan.Init.TTCM = DISABLE;				// 关闭时间触发通信模式
	hcan.Init.ABOM = ENABLE;				// 使能自动离线恢复（bus-off 后自动重连）
	hcan.Init.AWUM = ENABLE;				// 使能自动唤醒（总线有活动时退出睡眠）
	hcan.Init.NART = DISABLE;				// 关闭自动重传（发送失败不自动重发）
	hcan.Init.RFLM = DISABLE;				// 关闭接收 FIFO 锁定（溢出时覆盖旧报文）
	hcan.Init.TXFP = DISABLE;				// 关闭发送优先级：ENABLE 按 ID 优先，DISABLE 按请求顺序
	HAL_CAN_Init(&hcan);					// 调用 HAL 初始化 CAN 外设

	InitFilter();
	HAL_CAN_Receive_IT(&hcan, CAN_FIFO0);	// 启动 CAN 接收中断（FIFO0）
}

/*
 * @brief      CAN 滤波器初始化
*/
void CAN::InitFilter()
{
	//can1 &can2 use same filter config
	CAN_FilterConfTypeDef		CAN_FilterConfigStructure;

	//can1 用 0~13 号滤波器组，can2 用 14~27 号，各自取第一组
	if (hcan.Instance == CAN1)
	{
		CAN_FilterConfigStructure.FilterNumber = 0;								// 选择滤波器组 0（CAN1）
	}
	else if (hcan.Instance == CAN2)
	{
		CAN_FilterConfigStructure.FilterNumber = 14;							// 选择滤波器组 14（CAN2）
	}
	CAN_FilterConfigStructure.FilterMode = CAN_FILTERMODE_IDMASK;				// 标识符屏蔽位模式
	CAN_FilterConfigStructure.FilterScale = CAN_FILTERSCALE_32BIT;				// 32 位滤波器
	CAN_FilterConfigStructure.FilterIdHigh = 0x0000;
	CAN_FilterConfigStructure.FilterIdLow = 0x0000;
	CAN_FilterConfigStructure.FilterMaskIdHigh = 0x0000;
	CAN_FilterConfigStructure.FilterMaskIdLow = 0x0000;							// 屏蔽位全 0 = 不比较，接收全部报文
	CAN_FilterConfigStructure.FilterFIFOAssignment = CAN_FilterFIFO0;			// 接收到的报文进入 FIFO0
	CAN_FilterConfigStructure.FilterActivation = ENABLE;						// 使能该滤波器
	CAN_FilterConfigStructure.BankNumber = 0;

	HAL_CAN_ConfigFilter(&hcan, &CAN_FilterConfigStructure);

	hcan.pTxMsg = &TxMessage;
	hcan.pRxMsg = &RxMessage;
}

/*
 * @brief       CAN 外设引脚与中断初始化（HAL 底层回调）
 * @param       *hcan    : CAN 句柄指针
*/
void HAL_CAN_MspInit(CAN_HandleTypeDef* hcan)
{
	GPIO_InitTypeDef GPIO_InitStruct;
	if (hcan->Instance == CAN1)
	{
		/* Peripheral clock enable */
		__HAL_RCC_CAN1_CLK_ENABLE();
		__HAL_RCC_GPIOA_CLK_ENABLE();
		/**CAN1 GPIO Configuration
		PD0     ------> CAN1_RX
		PD1     ------> CAN1_TX*/
		GPIO_InitStruct.Pin = GPIO_PIN_11 | GPIO_PIN_12;
		GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
		GPIO_InitStruct.Pull = GPIO_NOPULL;
		GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
		GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
		HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
		/* Peripheral interrupt init */
		HAL_NVIC_SetPriority(CAN1_TX_IRQn, 7, 0);
		HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
		HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 6, 0);
		HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
	}
	else if (hcan->Instance == CAN2)
	{
		/* Peripheral clock enable */
		__HAL_RCC_CAN2_CLK_ENABLE();
		__HAL_RCC_GPIOB_CLK_ENABLE();
		/**CAN1 GPIO Configuration
		PB12     ------> CAN2_RX
		PB13     ------> CAN2_TX*/
		GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_13;
		GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
		GPIO_InitStruct.Pull = GPIO_NOPULL;
		GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
		GPIO_InitStruct.Alternate = GPIO_AF9_CAN2;
		HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
		/* Peripheral interrupt init */
		HAL_NVIC_SetPriority(CAN2_TX_IRQn, 7, 0);
		HAL_NVIC_EnableIRQ(CAN2_TX_IRQn);
		HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 6, 0);
		HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
	}
}


/*
 * @brief       CAN 发送函数
 * @param       ID		:	CAN 报文标识符
 * @param		*pData	: 	待发送数据指针
 * @param		len		:	发送数据长度
*/
HAL_StatusTypeDef CAN::Transmit(const uint32_t ID, const uint8_t* const pData, const uint8_t len)
{
	hcan.pTxMsg->StdId = ID;					// 设置标识符
	hcan.pTxMsg->IDE = CAN_ID_STD;				// 标准帧（非扩展帧）
	hcan.pTxMsg->RTR = CAN_RTR_DATA;			// 数据帧（非远程帧）
	hcan.pTxMsg->DLC = len;						// 设置数据长度
	memcpy(hcan.pTxMsg->Data, pData, len);
	/* No free mailbox: drop this frame. HAL returns HAL_OK silently in that case,
	   and on a dead bus the mailboxes never free up. */
	if ((hcan.Instance->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U)
	{
		return HAL_TIMEOUT;
	}

    const HAL_StatusTypeDef status = HAL_CAN_Transmit(&hcan, 1);
    if (status != HAL_OK)
    {
        __HAL_CAN_CANCEL_TRANSMIT(&hcan, CAN_TXMAILBOX_0);
        __HAL_CAN_CANCEL_TRANSMIT(&hcan, CAN_TXMAILBOX_1);
        __HAL_CAN_CANCEL_TRANSMIT(&hcan, CAN_TXMAILBOX_2);
    }

	//ready = status != HAL_ERROR;// == HAL_OK;
	return status;
}

/*
 * @brief       CAN 接收完成回调（中断上下文）
 * @param       *hcan		:	CAN 句柄指针
*/
void HAL_CAN_RxCpltCallback(CAN_HandleTypeDef* hcan)
{
	const uint32_t id = hcan->pRxMsg->StdId;
	const uint8_t* d  = hcan->pRxMsg->Data;

	if (hcan->pRxMsg->DLC == 8U && hcan->pRxMsg->IDE == CAN_ID_STD &&
            hcan->pRxMsg->RTR == CAN_RTR_DATA)
	{
		CAN* bus = (hcan == &can1.hcan) ? &can1
		         : (hcan == &can2.hcan) ? &can2
		         : nullptr;

		if (bus != nullptr)
		{
			/* 兼容 Master ID=1（代码约定）和 Master ID=0（达妙出厂默认） */
			if (id == DM_MASTER_CHASSIS || id == 0U)
			{
				/* 底盘电机（ID 1）-> 第 0 行 */
				memcpy(bus->jointidata[0], d, sizeof(uint8_t) * 8);
			}
			else if (id == DM_MASTER_GIMBAL)
			{
				/* 云台 YAW(2)/PITCH(3) 共用 Master ID，按 D[0] 低 4 位分槽 */
				const uint8_t mid = d[0] & 0x0FU;
				if (mid >= DM_GIMBAL_ID_MIN && mid <= DM_GIMBAL_ID_MAX)
				{
					memcpy(bus->jointidata[mid - 1U], d, sizeof(uint8_t) * 8);
				}
			}
			else if (id >= 0x201U && id <= 0x20CU)
			{
				memcpy(bus->data[id - 0x201U], d, sizeof(uint8_t) * 8);
			}
			else if (id >= BOARD_ID_FIRST && id <= BOARD_ID_LAST)
			{
				/* 板间通信帧：只有 CAN2 上存在 */
				board.OnCanRx(*bus, id, d);
			}
		}
	}

	__HAL_CAN_ENABLE_IT(hcan, CAN_IT_FMP0);
}

extern "C" void CAN1_TX_IRQHandler()
{
	HAL_CAN_IRQHandler(&can1.hcan);
}
extern "C" void CAN1_RX0_IRQHandler()
{
	HAL_CAN_IRQHandler(&can1.hcan);
}
extern "C" void CAN2_TX_IRQHandler()
{
	HAL_CAN_IRQHandler(&can2.hcan);
}
extern "C" void CAN2_RX0_IRQHandler()
{
	HAL_CAN_IRQHandler(&can2.hcan);
}
