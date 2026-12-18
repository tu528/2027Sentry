#include "can.h"
#include "board.h"
#include "label.h"
#include "string.h"

/*
* @brief		CANͨ�ų�ʼ������
* @param		CANͨ������ַ
*/
void CAN::Init(CAN_TypeDef* instance)
{
	hcan.Instance = instance;				//can����ַ��ֵ
	hcan.Init.Prescaler = 6;				//��Ƶϵ��������һ��
	hcan.Init.Mode = CAN_MODE_NORMAL;		//��ͨģʽ
	hcan.Init.SJW = CAN_SJW_1TQ;			//ͬ����Ϊ1���ֽ�
	hcan.Init.BS1 = CAN_BS1_2TQ;			//��λ�����1Ϊ2���ֽ�
	hcan.Init.BS2 = CAN_BS2_4TQ;			//��λ�����2Ϊ4���ֽ�
	hcan.Init.TTCM = DISABLE;				//��ʱ�䴥��ͨ��ģʽ
	hcan.Init.ABOM = ENABLE;				//�����Զ����߹���
	hcan.Init.AWUM = ENABLE;				//�����Զ�����
	hcan.Init.NART = DISABLE;				//��ֹ�����Զ��ش���������ֻ��һ��
	hcan.Init.RFLM = DISABLE;				//��ֹ�����������
	hcan.Init.TXFP = DISABLE;				//�������ȼ���EANBLE:ID���� DISABLE:��������
	HAL_CAN_Init(&hcan);					//����HAL���ʼ������

	InitFilter();
	HAL_CAN_Receive_IT(&hcan, CAN_FIFO0);	//����CANͨ�Ž����ж�
}

/*
 * @brief      CAN��������ʼ��
*/
void CAN::InitFilter()
{
	//can1 &can2 use same filter config
	CAN_FilterConfTypeDef		CAN_FilterConfigStructure;

	//can1(0-13)��can2(14-27)�ֱ�õ�һ���filter
	if (hcan.Instance == CAN1)
	{
		CAN_FilterConfigStructure.FilterNumber = 0;								//ѡ�������0
	}
	else if (hcan.Instance == CAN2)
	{
		CAN_FilterConfigStructure.FilterNumber = 14;							//ѡ�������0
	}
	CAN_FilterConfigStructure.FilterMode = CAN_FILTERMODE_IDMASK;				//����ģʽ
	CAN_FilterConfigStructure.FilterScale = CAN_FILTERSCALE_32BIT;				//32λ��
	CAN_FilterConfigStructure.FilterIdHigh = 0x0000;
	CAN_FilterConfigStructure.FilterIdLow = 0x0000;
	CAN_FilterConfigStructure.FilterMaskIdHigh = 0x0000;
	CAN_FilterConfigStructure.FilterMaskIdLow = 0x0000;							//������������
	CAN_FilterConfigStructure.FilterFIFOAssignment = CAN_FilterFIFO0;			//������������FIFO0
	CAN_FilterConfigStructure.FilterActivation = ENABLE;						//���������
	CAN_FilterConfigStructure.BankNumber = 0;

	HAL_CAN_ConfigFilter(&hcan, &CAN_FilterConfigStructure);

	hcan.pTxMsg = &TxMessage;
	hcan.pRxMsg = &RxMessage;
}

/*
 * @brief       CAN��������
 * @param       *hcan    : CAN���ָ��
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
 * @brief       CANͨ�Ŵ��亯��
 * @param       ID		:	CAN����ID
 * @param		*pData	: 	������������
 * @param		len		:	�������ݳ���
*/
HAL_StatusTypeDef CAN::Transmit(const uint32_t ID, const uint8_t* const pData, const uint8_t len)
{
	hcan.pTxMsg->StdId = ID;					//���ñ�ʶ��
	hcan.pTxMsg->IDE = CAN_ID_STD;				//��׼֡(����չ)
	hcan.pTxMsg->RTR = CAN_RTR_DATA;			//����֡
	hcan.pTxMsg->DLC = len;						//���ó���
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
 * @brief       CANͨ�Ž��ջص�����
 * @param       *hcan		:	CAN���ָ��
*/
void HAL_CAN_RxCpltCallback(CAN_HandleTypeDef* hcan)
{
	const uint32_t id = hcan->pRxMsg->StdId;

	/* 1) board link frames: dispatch, never fall through to StdId-0x201 */
	if (id >= BOARD_ID_FIRST && id <= BOARD_ID_LAST)
	{
		if (hcan == &can2.hcan && hcan->pRxMsg->DLC == 8U && hcan->pRxMsg->IDE == CAN_ID_STD &&
            hcan->pRxMsg->RTR == CAN_RTR_DATA)
		{
			board.OnCanRx(can2, id, hcan->pRxMsg->Data);
		}
		__HAL_CAN_ENABLE_IT(hcan, CAN_IT_FMP0);
		return;
	}

	/* 2) DM motor feedback (master id 1) */
	if (hcan != &can1.hcan && id == 1U)
	{
		memcpy(can2.jointidata, hcan->pRxMsg->Data, sizeof(uint8_t) * 8);
		__HAL_CAN_ENABLE_IT(hcan, CAN_IT_FMP0);
		return;
	}

	/* 3) motor feedback with bounds check (0x201..0x20C) */
	if (id >= 0x201U && id <= 0x20CU)
	{
		if (hcan == &can1.hcan)
			memcpy(can1.data[id - 0x201U], hcan->pRxMsg->Data, sizeof(uint8_t) * 8);
		else
			memcpy(can2.data[id - 0x201U], hcan->pRxMsg->Data, sizeof(uint8_t) * 8);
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
