/*******************************************************************************
* @file      ：main_task.hpp
* @brief     :
* @history   :
*  Version     Date            Author          Note
*  V0.9.0      yyyy-mm-dd      <author>        1. <note>
*******************************************************************************
* @attention :
*******************************************************************************
*  Copyright (c) 2024 Hello World Team，Zhejiang University.
*  All Rights Reserved.
*******************************************************************************
*/
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CHASSIS2GIMBAL_HPP__
#define __CHASSIS2GIMBAL_HPP__

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "DT7.hpp"
#include "omni_wheel_calc.h"
#include "pid_controller.h"
#include "m3508_drv.hpp"

/* Exported macro ------------------------------------------------------------*/
#define RC_DEAD_ZONE        0.05f
#define CONTROL_PERIOD      10
#define MAX_CHASSIS_VX      1.0f
#define MAX_CHASSIS_VY      1.0f
#define MAX_CHASSIS_VW      1.5f
#define MAX_GIMBAl_VW       1.5f
#define MAX_MOTOR_CURRENT   15.0f
#define MIN_MOTOR_CURRENT   -15.0f
#define SPEED_TO_CURRENT_SCALE 2.5f

#define RC_LEFT_Y_CHANNEL   1
#define RC_LEFT_X_CHANNEL   0
#define RC_RIGHT_X_CHANNEL  3
#define RC_SW1_CHANNEL      4
#define RC_SW2_CHANNEL      5

#define YAW_ID 3
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
void CAN_Send_Yaw_Feedback(ChassisGimbalVel_CANData *chassis_gimbal_vel);
void CAN_Send_ChassisQuat();

#ifdef __cplusplus
}
#endif /* __cplusplus */
#endif 