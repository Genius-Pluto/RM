#include "HW_can.hpp"
#include "system_user.hpp"

extern float chassis_quat[];
extern float pitch_target;

void CAN_Send_ChassisQuat() {
     uint8_t send_buf[8];
    for (uint8_t i = 0; i < 4; i++) {
        int16_t data_16bit = float_to_int16(chassis_quat[i], QUAT_SCALE_FACTOR, INT16_MIN_VAL, INT16_MAX_VAL);
        // 拆分字节（大端模式）
        send_buf[2 * i]     = (uint8_t)(data_16bit >> 8);  // 高8位
        send_buf[2 * i + 1] = (uint8_t)(data_16bit & 0xFF); // 低8位
    }
    CAN_Send_Msg(&hcan1, send_buf, CAN_ID_CHASSIS_QUAT, 8);
}

void CAN_Send_Yaw_Feedback(ChassisGimbalVel_CANData *chassis_gimbal_vel) {
    if (chassis_gimbal_vel == NULL) return; 

    uint8_t send_buf[8] = {0}; 
    chassis_gimbal_vel->pitch_vel = float_to_uint(pitch_target, 0.0f, M_PI/4, 16);

    // 1. 填充yaw_vel（小端模式）
    send_buf[0] = (uint8_t)(chassis_gimbal_vel->yaw_vel & 0xFF);        // 低8位
    send_buf[1] = (uint8_t)((chassis_gimbal_vel->yaw_vel >> 8) & 0xFF); // 高8位

    // 2. 填充pitch_vel
    send_buf[2] = (uint8_t)(chassis_gimbal_vel->pitch_vel & 0xFF);      // 低8位
    send_buf[3] = (uint8_t)((chassis_gimbal_vel->pitch_vel >> 8) & 0xFF); // 高8位

    send_buf[4] = chassis_gimbal_vel->enable;

    CAN_Send_Msg(&hcan1, send_buf, CAN_ID_CHASSIS_GIMBAL_VEL, 8);
}