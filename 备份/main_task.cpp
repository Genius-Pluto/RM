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
/* Private macro -------------------------------------------------------------*/
// 控制参数（适配C620电调）
#define RC_DEAD_ZONE        0.05f   // 遥控器死区
#define CONTROL_PERIOD      10      // 控制周期 (ms)
#define MAX_CHASSIS_VX      1.0f    // 底盘最大前进速度 (m/s)
#define MAX_CHASSIS_VY      1.0f    // 底盘最大左右速度 (m/s)
#define MAX_CHASSIS_VW      1.5f    // 底盘最大旋转速度 (rad/s)
#define MAX_GIMBAL_VW       1.5f    // 云台最大旋转速度 (rad/s)
#define MAX_MOTOR_CURRENT   15.0f   // 电机最大电流 (A)，C620最大20A，留余量
#define MIN_MOTOR_CURRENT   -15.0f  // 电机最小电流 (A)

/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
uint32_t tick = 0;

// PID控制器（速度→电流闭环，输出为电流指令A）
PID_HandleTypeDef wheel1_pid;
PID_HandleTypeDef wheel2_pid;
PID_HandleTypeDef wheel3_pid;
PID_HandleTypeDef wheel4_pid;

PID_HandleTypeDef gimbal_yaw_pid;

PID_HandleTypeDef chassis_follow_pid;

// 底盘控制数据
Chassis_Ctrl_t chassis_ctrl = {
  .speed_input = {0.0f, 0.0f, 0.0f},
  .wheel_speed = {0.0f, 0.0f, 0.0f, 0.0f},
  .mode = MODE_SEPARATE,
  .enabled = 0
};
ChassisGimbalVel_CANData chassis_gimbal_vel {
    0, // 0.01rad/s → 实际值
    0,// 预留
    0 // 使能标志
};

/* External variables --------------------------------------------------------*/
extern CAN_RxHeaderTypeDef rx_header1, rx_header2;
extern uint8_t can1_rx_data[8], can2_rx_data[8];
extern float chassis_quat[4];

extern M3508_Motor_t wheel1_motor;  // 左前轮（ID=1，反馈ID=0x201）
extern M3508_Motor_t wheel2_motor;  // 右前轮（ID=2，反馈ID=0x202）
extern M3508_Motor_t wheel3_motor;  // 左后轮（ID=3，反馈ID=0x203）
extern M3508_Motor_t wheel4_motor;  // 右后轮（ID=4，反馈ID=0x204）
/* Private function prototypes -----------------------------------------------*/
void M3508_Motor_Init(void);                          // M3508电机初始化
void PID_Controller_Init(void);                       // PID控制器初始化（速度→电流）
void RC_Parse_Chassis_Cmd(const remote_control::DT7 *rc, Chassis_Ctrl_t *ctrl, ChassisGimbalVel_CANData *chassis_gimbal_vel); // 遥控器指令解析
void Chassis_Control_Loop(const Chassis_Ctrl_t *ctrl, float gimbal_yaw); // 底盘控制主循环
void Gimbal_Control_Loop(const Chassis_Ctrl_t *ctrl, const ChassisGimbalVel_CANData *chassis_gimbal_vel); //云台控制主循环
void CAN_Send_ChassisQuat();
void Chassis_Map_Gimbal2Chassis(float *v_g, GimbalYaw_FeedbackData *Gimbal_Feedback_data, Chassis_Ctrl_t *ctrl);

namespace remote_control = hello_world::devices::remote_control;
static const uint8_t kRxBufLen = remote_control::kRcRxDataLen;
static uint8_t rx_buf[kRxBufLen];
remote_control::DT7 *rc_ptr;

/**
 * @brief  机器人初始化（电机+PID）
 * @retval None
 */
void RobotInit(void) {
  rc_ptr = new remote_control::DT7();
  M3508_Motor_Init();  
  PID_Controller_Init(); 
  ImuInit();
}

/**
 * @brief  M3508电机初始化（适配C620电调ID）
 * @retval None
 */
void M3508_Motor_Init(void) {
  m3508_motor_init(&wheel1_motor, 1);
  m3508_motor_init(&wheel2_motor, 2);
  m3508_motor_init(&wheel3_motor, 3);
  m3508_motor_init(&wheel4_motor, 4);
}

/**
 * @brief  PID控制器初始化
 * @retval None
 */
void PID_Controller_Init(void) {
  // 位置式PID，输出限幅为电流范围（-15~15A）
  PID_Init(&wheel1_pid, PID_POSITION, 3.0f, 0.2f, 0.1f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel2_pid, PID_POSITION, 3.0f, 0.2f, 0.1f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel3_pid, PID_POSITION, 3.0f, 0.2f, 0.1f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel4_pid, PID_POSITION, 3.0f, 0.2f, 0.1f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&gimbal_yaw_pid, PID_POSITION, 3.0f, 0.2f, 0.1f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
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
  if (tick <= 1000){
  }else{
    chassis_ctrl.enabled = 1;
    chassis_gimbal_vel.enable = 1;
  }
  ImuUpdate();
  CAN_Send_ChassisQuat();
  Chassis_Control_Loop(&chassis_ctrl, &Gimbal_Feedback_data); // 底盘控制主循环
  Gimbal_Control_Loop(&chassis_ctrl, &chassis_gimbal_vel); // 云台控制主循环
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
    if (Size == remote_control::kRcRxDataLen) {
      HAL_IWDG_Refresh(&hiwdg);  // 刷新看门狗
      rc_ptr->decode(rx_buf);    // 解析遥控器数据
      RC_Parse_Chassis_Cmd(rc_ptr, &chassis_ctrl, &chassis_gimbal_vel); // 解析遥控器指令
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buf, kRxBufLen);
  }
}




/**
 * @brief   发送底盘→云台 四元数数据（CAN ID=0x203）
 * @param   hcan: CAN句柄
 * @note    四元数缩放因子：10000
 */
void CAN_Send_ChassisQuat() {
     uint8_t send_buf[8];
    // 遍历四元数 qw/qx/qy/qz（chassis_quat[0]~[3]）
    for (uint8_t i = 0; i < 4; i++) {
        // 使用工具函数：float→int16_t，缩放因子 10000，限幅 int16_t 范围
        int16_t data_16bit = float_to_int16(chassis_quat[i], QUAT_SCALE_FACTOR, INT16_MIN_VAL, INT16_MAX_VAL);
        // 拆分字节（大端模式，与接收端解析一致）
        send_buf[2 * i]     = (uint8_t)(data_16bit >> 8);  // 高8位
        send_buf[2 * i + 1] = (uint8_t)(data_16bit & 0xFF); // 低8位
    }
    CAN_Send_Msg(&hcan1, send_buf, CAN_ID_CHASSIS_QUAT, 8);
}

/**
 * @brief  遥控器指令解析
 * @param  rc: 遥控器 DT7 实例指针
 * @param  ctrl: 底盘控制参数输出
 * @retval None
 */
void RC_Parse_Chassis_Cmd(const remote_control::DT7 *rc, Chassis_Ctrl_t *ctrl, ChassisGimbalVel_CANData *chassis_gimbal_vel) {
  if (rc == NULL || ctrl == NULL) return;  
  
  float v[3];

  // 1. 解析 vx（纵向速度：左摇杆竖直轴）
  float rc_lv = rc->rc_lv();  
  if (fabs(rc_lv) < RC_DEAD_ZONE) {
    rc_lv = 0.0f;  // 死区处理
  }
  v[0] = rc_lv * MAX_CHASSIS_VX;

  // 2. 解析 vy（横向速度：左摇杆水平轴）
  float rc_lh = rc->rc_lh(); 
  if (fabs(rc_lh) < RC_DEAD_ZONE) {
    rc_lh = 0.0f;  // 死区处理
  }
  v[1] = rc_lh * MAX_CHASSIS_VY;
  
  // 3. 解析底盘 vw（此处预留，设置为0）
  float rc_rh = rc->rc_rh();  
  if (fabs(rc_rh) < RC_DEAD_ZONE) {
    rc_rh = 0.0f;  // 死区处理
  }
  v[2] = rc_rh * MAX_CHASSIS_VW;

  // 4. 解析云台 vw（角速度：右摇杆竖直轴）
  float rc_rv = rc->rc_rv();  
  if (fabs(rc_rv) < RC_DEAD_ZONE) {
    rc_rv = 0.0f;  // 死区处理
  }
  // 计算实际角速度（rad/s）
  float yaw_vel_rad = rc_rv * MAX_GIMBAL_VW;
  chassis_gimbal_vel->yaw_vel = float_to_int16(yaw_vel_rad, VEL_SCALE_FACTOR, INT16_MIN_VAL, INT16_MAX_VAL);

  // 5. 解析左拨杆（SW1）：使能/禁用底盘（上档=使能，下档=禁用，中间档=保持禁用）
  remote_control::SwitchState left_switch = rc->rc_l_switch();  // 获取左拨杆状态
  if (left_switch == remote_control::kSwitchStateUp) {
    ctrl->enabled = 1;  // 左拨杆上档：使能底盘
  } else if (left_switch == remote_control::kSwitchStateDown) {
    ctrl->enabled = 0;  // 左拨杆下档：禁用底盘
  }
  // 中间档保持原有禁用状态
  
  // 6. 解析右拨杆：三档位切换三种控制模式
  remote_control::SwitchState right_switch = rc->rc_r_switch();
  switch (right_switch) {
    case remote_control::kSwitchStateUp:    // 右拨杆上档 → 小陀螺模式
      ctrl->mode = MODE_GYRO;
      ctrl->speed_input.vw = rc_rh;  
      break;
    case remote_control::kSwitchStateMid:   // 右拨杆中间档 → 分离模式（默认模式）
      ctrl->mode = MODE_SEPARATE;
      break;
    case remote_control::kSwitchStateDown:  // 右拨杆下档 → 跟随模式
      ctrl->mode = MODE_FOLLOW;
      break;
    default:                // 异常状态 → 默认分离模式
      ctrl->mode = MODE_SEPARATE;
      break;
  }

  Chassis_Map_Gimbal2Chassis(v, &Gimbal_Feedback_data,ctrl); //将云台坐标系速度映射到底盘坐标系
}

/**
 * @brief  底盘速度映射：云台坐标系→底盘坐标系（基于偏航角yaw_g）
 * @param  target_vx_g: 云台坐标系下X轴目标速度（单位：m/s，向前为正）
 * @param  target_vy_g: 云台坐标系下Y轴目标速度（单位：m/s，向左为正）
 * @param  target_vw_g: 云台坐标系下旋转目标角速度（单位：rad/s，逆时针为正）
 * @param  yaw_g: 云台相对底盘偏航角（单位：rad，来自GimbalYaw_FeedbackData.yaw_g）
 * @param  chassis_vel: 输出底盘坐标系下的控制速度（vx_c, vy_c, vw_c）
 * @note   坐标系定义：
 *         - 云台坐标系（G系）：X轴=云台指向（枪口方向），Y轴=云台左侧，Z轴=竖直向上
 *         - 底盘坐标系（C系）：X轴=底盘前进方向，Y轴=底盘左侧，Z轴=竖直向上
 *         - 映射关系：G系相对C系绕Z轴旋转yaw_g角，使用2D旋转矩阵转换线速度
 */
void Chassis_Map_Gimbal2Chassis(float *v_g, GimbalYaw_FeedbackData *Gimbal_Feedback_data, Chassis_Ctrl_t *ctrl) {

    // 1. 计算旋转矩阵系数
    float yaw_rad = int16_to_float(Gimbal_Feedback_data->yaw_g, YAW_SCALE_FACTOR);
    float cos_yaw = cosf(yaw_rad);
    float sin_yaw = sinf(yaw_rad);

    // 2. 线速度映射
    ctrl->speed_input.vx = v_g[0] * cos_yaw - v_g[1] * sin_yaw;
    ctrl->speed_input.vy = v_g[0] * sin_yaw + v_g[1] * cos_yaw;

    // 3. 角速度映射
    // 若云台旋转与底盘旋转方向相反，可改为：chassis_vel->vw = target_vw_g - yaw_rate（需额外获取云台角速度）
    ctrl->speed_input.vw = v_g[2];
}

/**
 * @brief  底盘控制主循环
 * @param  ctrl: 底盘控制参数
 * @param  gimbal_yaw: 云台偏航角
 * @retval None
 */
void Chassis_Control_Loop(const Chassis_Ctrl_t *ctrl, const GimbalYaw_FeedbackData *Gimbal_Feedback_data) {
    if (ctrl == NULL) return;

    // 临时变量：存储最终用于解算的底盘速度
    Chassis_Speed_Input_t final_speed_input = ctrl->speed_input;

    // 模式适配
    switch (ctrl->mode) {
        case MODE_GYRO:
            // 小陀螺模式：强化角速度响应，保持原始速度指令
            final_speed_input.vw *= 1.5f;  // 小陀螺模式角速度放大
            break;
        
        case MODE_SEPARATE:
            // 分离模式：底盘与云台独立，直接使用原始速度指令
            break;
        
        case MODE_FOLLOW:
            // 跟随模式：底盘角速度跟随云台偏航角（通过PID闭环修正偏差）
            // 云台目标偏航角设为0
            float yaw_rad = int16_to_float(Gimbal_Feedback_data->yaw_g, YAW_SCALE_FACTOR);
            final_speed_input.vw = PID_Calc(&chassis_follow_pid, 0.0f, yaw_rad);
            break;
        
        default:
            final_speed_input = ctrl->speed_input;
            break;
    }

    // 麦轮速度解算（最终速度指令→各轮目标速度）
    Omni_Wheel_Speed_Calc(&final_speed_input, (Wheel_Speed_Output_t *)&ctrl->wheel_speed);

    float i1 = 0.0f, i2 = 0.0f, i3 = 0.0f, i4 = 0.0f;  // 4个电机目标电流

    if (ctrl->enabled) {
        // 全PID闭环控制：轮速目标值 vs 电机实际速度反馈
        i1 = PID_Calc(&wheel1_pid, ctrl->wheel_speed.wheel1_speed, wheel1_motor.speed);
        i2 = PID_Calc(&wheel2_pid, ctrl->wheel_speed.wheel2_speed, wheel2_motor.speed);
        i3 = PID_Calc(&wheel3_pid, ctrl->wheel_speed.wheel3_speed, wheel3_motor.speed);
        i4 = PID_Calc(&wheel4_pid, ctrl->wheel_speed.wheel4_speed, wheel4_motor.speed);

        // 发送4电机电流指令
        m3508_send_multi_current_cmd(&hcan2, i1, i2, i3, i4);
    } else {
        // 电机禁用：发送0电流指令
        m3508_send_multi_current_cmd(&hcan2, 0.0f, 0.0f, 0.0f, 0.0f);

        // 重置所有PID（避免积分饱和，下次使能时快速响应）
        PID_Reset(&wheel1_pid);
        PID_Reset(&wheel2_pid);
        PID_Reset(&wheel3_pid);
        PID_Reset(&wheel4_pid);
        PID_Reset(&chassis_follow_pid);  // 跟随模式专属PID重置
    }
}

/**
 * @brief  云台控制主循环
 * @param  chassis_gimbal_vel: 云台角速度
 * @retval None
 */
void Gimbal_Control_Loop(const Chassis_Ctrl_t *ctrl, const ChassisGimbalVel_CANData *chassis_gimbal_vel) {
    float v1 = 0.0f;
    if (ctrl->enabled){
    float target_yaw_vel = int16_to_float(chassis_gimbal_vel->yaw_vel, VEL_SCALE_FACTOR);
    float feedback_yaw_vel = YAW_ctrl.para.vel;
    v1 = PID_Calc(&gimbal_yaw_pid, target_yaw_vel, feedback_yaw_vel);
    speed_ctrl(&hcan1, YAW_ID + 3, v1);
    }else{
    speed_ctrl(&hcan1, YAW_ID + 3, 0);
    PID_Reset(&gimbal_yaw_pid);
    }
}