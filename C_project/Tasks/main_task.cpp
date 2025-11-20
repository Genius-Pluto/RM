/**
*******************************************************************************
* @file      :main_task.cpp
* @brief     :主任务文件（集成M3508+C620电调+麦轮解算+PID控制）
* @history   :
*  Version     Date            Author          Note
*******************************************************************************
* @attention :
*******************************************************************************
*  Copyright (c) 2024 Hello World Team，Zhejiang University.
*  All Rights Reserved.
********************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "main_task.hpp"
#include "system_user.hpp"

#include "DT7.hpp"
#include "HW_can.hpp"
#include "dm4310_drv.hpp"
#include "m3508_drv.hpp"  // 适配C620电调的M3508驱动
#include "omni_wheel_calc.h"
#include "pid_controller.h"
#include "iwdg.h"
#include "math.h"
#include "can_protocol.h"
#include "imu_task.hpp"
#include "chassis2gimbal.hpp"
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
uint32_t tick = 0;
float pitch_target = 0.0f;
float yaw_rad;
// PID控制器（速度→电流闭环，输出为电流指令A）
extern PID_HandleTypeDef wheel1_pid;
extern PID_HandleTypeDef wheel2_pid;
extern PID_HandleTypeDef wheel3_pid;
extern PID_HandleTypeDef wheel4_pid;

extern PID_HandleTypeDef gimbal_yaw_pid;
extern PID_HandleTypeDef chassis_follow_pid;

extern M3508_Motor_t wheel1_motor ;
extern M3508_Motor_t wheel2_motor ;
extern M3508_Motor_t wheel3_motor ;
extern M3508_Motor_t wheel4_motor ;

// 底盘控制数据
Chassis_Ctrl_t chassis_ctrl = {
  .speed_input = {0.0f, 0.0f, 0.0f},
  .wheel_speed = {0.0f, 0.0f, 0.0f, 0.0f},
  .mode = MODE_SEPARATE,
  .enabled = 1
};
ChassisGimbalVel_CANData chassis_gimbal_vel {
    0, // 0.01rad/s → 实际值
    0,// 预留
    1 // 使能标志
};

/* External variables --------------------------------------------------------*/
extern CAN_RxHeaderTypeDef rx_header1, rx_header2;
extern float chassis_quat[4];
/* Private function prototypes -----------------------------------------------*/
void M3508_Motor_Init(void); 
void PID_Controller_Init(void);
void Chassis_Control_Loop(const Chassis_Ctrl_t *ctrl, float gimbal_yaw); // 底盘控制主循环
void Gimbal_Control_Loop(const Chassis_Ctrl_t *ctrl, const ChassisGimbalVel_CANData *chassis_gimbal_vel); //云台控制主循环
void Chassis_Map_Gimbal2Chassis(float *v_g, GimbalYaw_FeedbackData *Gimbal_Feedback_data, Chassis_Ctrl_t *ctrl);
extern void RC_Parse_Chassis_Cmd(const DT7 *rc, Chassis_Ctrl_t *ctrl, ChassisGimbalVel_CANData *chassis_gimbal_vel);
static const uint8_t kRxBufLen = kRcRxDataLen;
static uint8_t rx_buf[kRxBufLen];
DT7 *rc_ptr;

/**
 * @brief  机器人初始化（电机+PID）
 * @retval None
 */
void RobotInit(void) {
  rc_ptr = new DT7();
  M3508_Motor_Init();  
  PID_Controller_Init(); 
  ImuInit();
}

void M3508_Motor_Init(void) {
  m3508_motor_init(&wheel1_motor, 1);
  m3508_motor_init(&wheel2_motor, 2);
  m3508_motor_init(&wheel3_motor, 3);
  m3508_motor_init(&wheel4_motor, 4);
}

void PID_Controller_Init(void) {
  PID_Init(&wheel1_pid, PID_POSITION, 4.0f, 0.2f, 0.0f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel2_pid, PID_POSITION, 4.0f, 0.2f, 0.0f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel3_pid, PID_POSITION, 4.0f, 0.2f, 0.0f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel4_pid, PID_POSITION, 4.0f, 0.2f, 0.0f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&gimbal_yaw_pid, PID_POSITION, 1.0f, 0.2f, 0.0f, MAX_GIMBAL_VW, 0.0f, 2.0f);
  PID_Init(&chassis_follow_pid, PID_POSITION, 8.0f, 2.0f, 0.0f, MAX_CHASSIS_VW, -MAX_CHASSIS_VW, 1.0f);
}

/**
 * @brief  主初始化
 * @retval None
 */
void MainInit(void) {
  RobotInit();

  // 开启遥控器接收
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buf, kRxBufLen);

  // 开启定时器（10ms周期）
  HAL_TIM_Base_Start_IT(&htim6);
}

/**
 * @brief  主任务（10ms周期，底盘控制核心）
 * @retval None
 */
void MainTask(void) {
  tick++;
    ImuUpdate();
    CAN_Send_ChassisQuat();
    CAN_Send_Yaw_Feedback(&chassis_gimbal_vel);

    if (tick<=1000){
    m3508_send_multi_current_cmd(&hcan2, 0.0f, 0.0f, 0.0f, 0.0f);
    speed_ctrl(&hcan1, YAW_ID, 0);
    }else{
    ImuUpdate();
    Chassis_Control_Loop(&chassis_ctrl, &Gimbal_Feedback_data); // 底盘控制主循环
    Gimbal_Control_Loop(&chassis_ctrl, &chassis_gimbal_vel); // 云台控制主循环
    }
}

/**
 * @brief  定时器周期回调函数
 * @param  htim: 定时器句柄
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim == &htim6) {
    MainTask();
  }
}

/**
 * @brief  遥控器接收回调函数（刷新看门狗）
 * @param  huart: UART句柄
 * @param  Size: 接收数据长度
 * @retval None
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if (huart == &huart3) {
    if (Size == kRcRxDataLen) {
      HAL_IWDG_Refresh(&hiwdg);  // 刷新看门狗
      DT7_Decode(rc_ptr,rx_buf);    // 解析遥控器数据
      RC_Parse_Chassis_Cmd(rc_ptr, &chassis_ctrl, &chassis_gimbal_vel); // 解析遥控器指令
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buf, kRxBufLen);
  }
}

void Chassis_Control_Loop(const Chassis_Ctrl_t *ctrl, const GimbalYaw_FeedbackData *Gimbal_Feedback_data) {
    if (ctrl == NULL) return;
    Chassis_Speed_Input_t final_speed_input = ctrl->speed_input;

    switch (ctrl->mode) {
        case MODE_GYRO:
            final_speed_input.vw *= 1.5f;  // 小陀螺模式角速度放大
            break;
        
        case MODE_SEPARATE:
            // 分离模式
            break;
        
        case MODE_FOLLOW:
            // 跟随模式
            yaw_rad = int16_to_float(Gimbal_Feedback_data->yaw_g, YAW_SCALE_FACTOR);
            final_speed_input.vw = PID_Calc(&chassis_follow_pid, 0.0f, yaw_rad);
            break;
        
        default:
            final_speed_input = ctrl->speed_input;
            break;
    }

    Omni_Wheel_Speed_Calc(&final_speed_input, (Wheel_Speed_Output_t *)&ctrl->wheel_speed);

    float i1 = 0.0f, i2 = 0.0f, i3 = 0.0f, i4 = 0.0f; 

    if (ctrl->enabled) {
        i1 = PID_Calc(&wheel1_pid, ctrl->wheel_speed.wheel1_speed, wheel1_motor.speed);
        i2 = PID_Calc(&wheel2_pid, ctrl->wheel_speed.wheel2_speed, wheel2_motor.speed);
        i3 = PID_Calc(&wheel3_pid, ctrl->wheel_speed.wheel3_speed, wheel3_motor.speed);
        i4 = PID_Calc(&wheel4_pid, ctrl->wheel_speed.wheel4_speed, wheel4_motor.speed);

        m3508_send_multi_current_cmd(&hcan2, i1, i2, i3, i4);
    } else {
        m3508_send_multi_current_cmd(&hcan2, 0.0f, 0.0f, 0.0f, 0.0f);
        PID_Reset(&wheel1_pid);
        PID_Reset(&wheel2_pid);
        PID_Reset(&wheel3_pid);
        PID_Reset(&wheel4_pid);
        PID_Reset(&chassis_follow_pid); 
    }
}

void Gimbal_Control_Loop(const Chassis_Ctrl_t *ctrl, const ChassisGimbalVel_CANData *chassis_gimbal_vel) {
    float v1 = 0.0f;
    if (ctrl->enabled){
    float target_yaw_vel = int16_to_float(chassis_gimbal_vel->yaw_vel, VEL_SCALE_FACTOR);
    float feedback_yaw_vel = YAW_ctrl.para.vel;
    v1 = PID_Calc(&gimbal_yaw_pid, target_yaw_vel, feedback_yaw_vel);
    speed_ctrl(&hcan1, YAW_ID, v1);
    }else{
    speed_ctrl(&hcan1, YAW_ID, 0);
    }
}
