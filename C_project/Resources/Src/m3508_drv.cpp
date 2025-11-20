#include "m3508_drv.hpp"
#include "arm_math.h"
#include "HW_can.hpp"

M3508_Motor_t wheel1_motor = {0};
M3508_Motor_t wheel2_motor = {0};
M3508_Motor_t wheel3_motor = {0};
M3508_Motor_t wheel4_motor = {0};

void m3508_motor_init(M3508_Motor_t *motor, uint16_t id) {
  if (motor == NULL || id > 4 || id < 1) return;
  
  motor->id = id;
  // 初始化原始数据
  motor->mechanical_angle = 0;
  motor->rpm = 0;
  motor->torque_current = 0;
  motor->temperature = 0;
  // 初始化物理量
  motor->angle = 0.0f;
  motor->speed = 0.0f;
  motor->current = 0.0f;
  motor->torque = 0.0f;
  motor->state = 0;
}

void m3508_parse_feedback(M3508_Motor_t *motor, uint8_t *rx_data, uint32_t data_len) {
  if (motor == NULL || rx_data == NULL || data_len != 8) return;

  motor->mechanical_angle = (uint16_t)((rx_data[0] << 8) | rx_data[1]);  // 机械角度（0~8191）
  motor->rpm = (int16_t)((rx_data[2] << 8) | rx_data[3]);                // 转速（rpm）
  motor->torque_current = (int16_t)((rx_data[4] << 8) | rx_data[5]);     // 转矩电流原始值
  motor->temperature = rx_data[6];                                       // 电机温度（℃）

  // 物理量角度
  motor->angle = motor->mechanical_angle * (2 * PI / M3508_ENCODER_RES);
  // 速度：
  motor->speed = motor->rpm * (2 * PI / 60.0f) / M3508_GEAR_RATIO;
  // 电流
  motor->current = m3508_raw_to_current(motor->torque_current);
  // 扭矩
  motor->torque = motor->current * 1.8f;
  // 状态判断（温度≥125℃为异常）
  motor->state = (motor->temperature >= 125) ? 1 : 0;
}


int16_t m3508_current_to_raw(float current) {

  if (current > M3508_CURRENT_MAX) 
  current = M3508_CURRENT_MAX;
  else if (current < M3508_CURRENT_MIN) 
  current = M3508_CURRENT_MIN;

  return (int16_t)(current * M3508_CURRENT_SCALE / M3508_CURRENT_MAX);
}


float m3508_raw_to_current(int16_t raw) {
  return raw * M3508_CURRENT_MAX / M3508_CURRENT_SCALE;
}

void m3508_send_current_cmd(CAN_HandleTypeDef *hcan, const M3508_Motor_t *motor, float target_current) {
  if (hcan == NULL || motor == NULL || motor->id > 4 || motor->id < 1) return;

  uint8_t data[8] = {0};
  int16_t raw_current = m3508_current_to_raw(target_current);

  switch (motor->id) {
    case 1:
      data[0] = (raw_current >> 8) & 0xFF;
      data[1] = raw_current & 0xFF;
      break;
    case 2:
      data[2] = (raw_current >> 8) & 0xFF;
      data[3] = raw_current & 0xFF;
      break;
    case 3:
      data[4] = (raw_current >> 8) & 0xFF;
      data[5] = raw_current & 0xFF;
      break;
    case 4:
      data[6] = (raw_current >> 8) & 0xFF;
      data[7] = raw_current & 0xFF;
      break;
  }

  CAN_Send_Msg(hcan, data, M3508_CTRL_ID_1_4, 8);
}


void m3508_send_multi_current_cmd(CAN_HandleTypeDef *hcan, float current1, float current2, float current3, float current4) {
  if (hcan == NULL) return;

  uint8_t data[8] = {0};
  int16_t raw1 = m3508_current_to_raw(current1);
  int16_t raw2 = m3508_current_to_raw(current2);
  int16_t raw3 = m3508_current_to_raw(current3);
  int16_t raw4 = m3508_current_to_raw(current4);

  data[0] = (raw1 >> 8) & 0xFF;
  data[1] = raw1 & 0xFF;
  data[2] = (raw2 >> 8) & 0xFF;
  data[3] = raw2 & 0xFF;
  data[4] = (raw3 >> 8) & 0xFF;
  data[5] = raw3 & 0xFF;
  data[6] = (raw4 >> 8) & 0xFF;
  data[7] = raw4 & 0xFF;

  CAN_Send_Msg(hcan, data, M3508_CTRL_ID_1_4, 8);
}