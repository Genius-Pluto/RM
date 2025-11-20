#include "omni_wheel_calc.h"

/**
 * @brief  麦轮底盘速度解算
 */
void Omni_Wheel_Speed_Calc(const Chassis_Speed_Input_t *input, Wheel_Speed_Output_t *output) {
  if (input == NULL || output == NULL) return;

  float L = WHEEL_DISTANCE_X + WHEEL_DISTANCE_Y;  // 轮心到旋转中心的对角线距离
  float inv_R = 1.0f / WHEEL_RADIUS;              // 轮子半径倒数

  output->wheel1_speed = (input->vx * cos(M_PI_4) + input->vy * sin(M_PI_4) + input->vw * L) * inv_R;
  output->wheel2_speed = (input->vx * cos(M_PI_4) - input->vy * sin(M_PI_4) - input->vw * L) * inv_R;
  output->wheel3_speed = (input->vx * cos(M_PI_4) - input->vy * sin(M_PI_4) + input->vw * L) * inv_R;
  output->wheel4_speed = (input->vx * cos(M_PI_4) + input->vy * sin(M_PI_4) - input->vw * L) * inv_R;

  // 轮速限幅
  #define LIMIT_SPEED(speed)  \
    if (speed > MAX_WHEEL_SPEED) speed = MAX_WHEEL_SPEED;  \
    else if (speed < -MAX_WHEEL_SPEED) speed = -MAX_WHEEL_SPEED;

  LIMIT_SPEED(output->wheel1_speed);
  LIMIT_SPEED(output->wheel2_speed);
  LIMIT_SPEED(output->wheel3_speed);
  LIMIT_SPEED(output->wheel4_speed);
}