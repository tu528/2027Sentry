#pragma once
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.h
  * @brief   This file contains all the function prototypes for
  *          the can.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
  /* USER CODE END Header */
  /* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

	/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal_can.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"

class CAN
{
public:
	uint8_t can_number;
	void Init(CAN_TypeDef *instance);
	void InitFilter();
	HAL_StatusTypeDef Transmit(const uint32_t ID, const uint8_t* const pData, const uint8_t len = 8);
	uint8_t data[12][8];		// DJI 电机原始反馈缓冲，按 StdId-0x201 索引；12 是为 3508/6020 预留，防止 ID 越界踩到别的电机
	uint8_t joint_data[6][6];	// 关节数据预留区，当前工程未使用
	uint8_t temp_data[16];		// 电调发送缓冲：每台电机 2 字节，[0..7] 发 0x200，[8..15] 发 0x1FF
	uint8_t jointpdata[6][8]{};	// 达妙电机控制帧缓冲，每台 8 字节
	uint8_t jointidata[6][8];	// 达妙电机反馈帧缓冲，每台 8 字节，按 电机ID-1 索引
	CAN_HandleTypeDef hcan;
	BaseType_t pd_Rx = false, pd_Tx = false;

private:
	CanTxMsgTypeDef	TxMessage;	// CAN 发送报文结构体
	CanRxMsgTypeDef RxMessage;	// CAN 接收报文结构体
};

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */

extern CAN can1, can2;

