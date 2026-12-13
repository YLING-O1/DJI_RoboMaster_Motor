//
// Created by 34285 on 2026/6/4.
//

#include "dvc_DJI_M3508.h"

// M3508 + C620 物理参数 (原装 P19 减速箱 3591/187 下输出轴转矩常数约 0.3 N*m/A，满量程 16384 对应 20 A)
#define M3508_DEFAULT_GEARBOX_RATE (3591.0f / 187.0f)
#define M3508_CURRENT_MAX          20.0f
#define M3508_TORQUE_CONSTANT_OUT  0.3f

/**
 * @brief 初始化M3508电机
 *
 * @param hcan CAN句柄
 * @param motor M3508电机结构体指针
 * @param motor_id 电机ID
 * @param control_method 控制方式
 * @param gearbox_rate 减速箱减速比, 默认为原装减速箱3591/187, 如拆去减速箱则该值设为1
 * @param torque_max 最大扭矩, 需根据不同负载测量后赋值, 也就开环和扭矩环输出用得到
 */
void DJI_M3508_Init(CAN_HandleTypeDef *hcan, Struct_RM_Motor_M3508 *motor, Enum_RM_Motor_ID motor_id,
                    Enum_Control_Method control_method, float gearbox_rate, float torque_max)
{
    if (hcan->Instance==CAN1)
    {
        motor->CAN_Manage_Object = &CAN1_Manage_Object;
    }
    else if (hcan->Instance==CAN2)
    {
        motor->CAN_Manage_Object = &CAN2_Manage_Object;
    }

    motor->RM_Motor_ID = motor_id;
    motor->Control_Method = control_method;
    motor->Gearbox_Rate = (gearbox_rate > 0.0f) ? gearbox_rate : 1.0f;
    motor->Torque_Max = torque_max;
    motor->CAN_Tx_Data = Allocate_Tx_Data(hcan, motor_id);

    motor->Encoder_Num_Per_Round = 8192;
    motor->Output_Max = 16384;

    motor->Flag = 0;
    motor->Pre_Flag = 0;
    motor->Is_First_Rx = 1;
    motor->Rx_Encoder = 0;
    motor->Rx_Omega = 0;
    motor->Rx_Torque = 0;
    motor->Rx_Temperature = 0;
    motor->Pre_Encoder = 0;
    motor->Total_Encoder = 0;
    motor->Total_Round = 0;
    motor->RM_Motor_Status = RM_Motor_Status_Disable;
    motor->Now_Angle = 0.0f;
    motor->Now_Omega = 0.0f;
    motor->Now_Torque = 0.0f;
    motor->Now_Temperature = 0;
    motor->Target_Angle = 0.0f;
    motor->Target_Omega = 0.0f;
    motor->Target_Torque = 0.0f;
    motor->Out = 0.0f;
}

/**
 * @brief M3508电机数据输出到CAN总线发送缓冲区
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 */
void DJI_M3508_Output(Struct_RM_Motor_M3508 *motor)
{
    if (motor->CAN_Tx_Data)
    {
        float out = motor->Out;
        MATH_CONSTRAIN(&out, -(float)motor->Output_Max, (float)motor->Output_Max);
        motor->Out = out;
        uint16_t raw = (uint16_t)(int16_t)out;
        motor->CAN_Tx_Data[0] = (uint8_t)(raw >> 8);
        motor->CAN_Tx_Data[1] = (uint8_t)(raw & 0xFF);
    }
}

/**
 * @brief 获取M3508电机的最大输出值
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 最大输出值
 */
uint16_t DJI_M3508_Get_Output_Max(Struct_RM_Motor_M3508 *motor)
{
    return motor->Output_Max;
}

/**
 * @brief 获取M3508电机状态
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 电机状态
 */
Enum_RM_Motor_Status DJI_M3508_Get_CAN_Motor_Status(Struct_RM_Motor_M3508 *motor)
{
    return motor->RM_Motor_Status;
}

/**
 * @brief 获取M3508电机当前角度, rad
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 当前角度, rad
 */
float DJI_M3508_Get_Now_Angle(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Angle;
}

/**
 * @brief 获取M3508电机当前角速度, rad/s
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 当前角速度, rad/s
 */
float DJI_M3508_Get_Now_Omega(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Omega;
}

/**
 * @brief 获取M3508电机当前扭矩, N*m
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 当前扭矩, N*m
 */
float DJI_M3508_Get_Now_Torque(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Torque;
}

/**
 * @brief 获取M3508电机当前温度, ℃
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 当前温度, ℃
 */
uint8_t DJI_M3508_Get_Now_Temperature(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Temperature;
}

/**
 * @brief 获取电机控制方式
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 电机控制方式
 */
Enum_Control_Method DJI_M3508_Get_Control_Method(Struct_RM_Motor_M3508 *motor)
{
    return motor->Control_Method;
}

/**
 * @brief 获取M3508电机目标角度, rad
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 目标角度, rad
 */
float DJI_M3508_Get_Target_Angle(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Angle;
}

/**
 * @brief 获取M3508电机目标角速度, rad/s
 *
 * @param motor RM_Motor_M3508结构体指针
 * @return 目标角速度, rad/s
 */
float DJI_M3508_Get_Target_Omega(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Omega;
}

/**
 * @brief 获取M3508电机目标扭矩, N*m
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 目标扭矩, N*m
 */
float DJI_M3508_Get_Target_Torque(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Torque;
}

/**
 * @brief 获取M3508电机输出值
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @return 输出值
 */
float DJI_M3508_Get_Out(Struct_RM_Motor_M3508 *motor)
{
    return motor->Out;
}

/**
 * @brief 设置M3508电机控制方式
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @param control_method 控制方式
 */
void DJI_M3508_Set_Control_Method(Struct_RM_Motor_M3508 *motor, Enum_Control_Method control_method)
{
    motor->Control_Method = control_method;
}

/**
 * @brief 设置M3508电机目标角度, rad
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @param target_angle 目标角度, rad
 */
void DJI_M3508_Set_Target_Angle(Struct_RM_Motor_M3508 *motor, float target_angle)
{
    motor->Target_Angle = target_angle;
}

/**
 * @brief 设置M3508电机目标角速度, rad/s
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @param target_omega 目标角速度, rad/s
 */
void DJI_M3508_Set_Target_Omega(Struct_RM_Motor_M3508 *motor, float target_omega)
{
    motor->Target_Omega = target_omega;
}

/**
 * @brief 设置M3508电机目标扭矩, N*m
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @param target_torque 目标扭矩, N*m
 */
void DJI_M3508_Set_Target_Torque(Struct_RM_Motor_M3508 *motor, float target_torque)
{
    motor->Target_Torque = target_torque;
}

/**
 * @brief 设置M3508电机输出值
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @param out 输出值
 */
void DJI_M3508_Set_Out(Struct_RM_Motor_M3508 *motor, float out)
{
    motor->Out = out;
}

/**
 * @brief M3508电机CAN接收完成回调函数, 解析CAN数据并更新电机状态
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 * @param Rx_Data 接收到的CAN数据帧
 */
void DJI_M3508_CAN_RxCpltCallback(Struct_RM_Motor_M3508 *motor, uint8_t *Rx_Data)
{
    int16_t delta_encoder;

    motor->Rx_Encoder = (uint16_t)((Rx_Data[0] << 8) | Rx_Data[1]);
    motor->Rx_Omega = (int16_t)((Rx_Data[2] << 8) | Rx_Data[3]);
    motor->Rx_Torque = (int16_t)((Rx_Data[4] << 8) | Rx_Data[5]);
    motor->Rx_Temperature = Rx_Data[6];

    if (motor->Is_First_Rx)
    {
        motor->Pre_Encoder = motor->Rx_Encoder;
        motor->Is_First_Rx = 0;
    }
    else
    {
        delta_encoder = (int16_t)(motor->Rx_Encoder - motor->Pre_Encoder);
        if (delta_encoder < -4096)
        {
            //正方向转过了一圈
            motor->Total_Round++;
        }
        else if (delta_encoder > 4096)
        {
            //反方向转过了一圈
            motor->Total_Round--;
        }
        motor->Pre_Encoder = motor->Rx_Encoder;
    }

    motor->Total_Encoder = (int64_t)motor->Total_Round * (int64_t)motor->Encoder_Num_Per_Round +
                           (int64_t)motor->Rx_Encoder;

    if (motor->Gearbox_Rate > 0.0f && motor->Encoder_Num_Per_Round > 0)
    {
        motor->Now_Angle = (float)motor->Total_Encoder / (float)motor->Encoder_Num_Per_Round * 2.0f * PI /
                            motor->Gearbox_Rate;
        motor->Now_Omega = (float)motor->Rx_Omega * RPM_TO_RADPS / motor->Gearbox_Rate;
        // 将电调反馈电流原始值换算为输出轴扭矩 (N*m)
        motor->Now_Torque = ((float)motor->Rx_Torque / (float)motor->Output_Max * M3508_CURRENT_MAX) *
                            (M3508_TORQUE_CONSTANT_OUT / M3508_DEFAULT_GEARBOX_RATE) * motor->Gearbox_Rate;
    }
    motor->Now_Temperature = (uint8_t)motor->Rx_Temperature;

    motor->RM_Motor_Status = RM_Motor_Status_Enable;
    motor->Flag++;
}

/**
 * @brief M3508电机存活检测回调函数, 建议以 50~100ms 周期调用, 断线时清零积分与输出
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 */
void DJI_M3508_TIM_Alive_PeriodElapsedCallback(Struct_RM_Motor_M3508 *motor)
{
    uint32_t current_flag = motor->Flag;

    //判断该时间段内是否接收过电机数据
    if (current_flag == motor->Pre_Flag)
    {
        //电机断开连接，停止输出并清零积分
        motor->RM_Motor_Status = RM_Motor_Status_Disable;
        PID_Set_I_Error(&motor->PID_Angle, 0.0f);
        PID_Set_I_Error(&motor->PID_Omega, 0.0f);
        motor->Out = 0.0f;
        DJI_M3508_Output(motor);
    }
    else
    {
        //电机保持连接
        motor->RM_Motor_Status = RM_Motor_Status_Enable;
    }
    motor->Pre_Flag = current_flag;
}

/**
 * @brief M3508电机PID控制回调函数, 根据当前控制方式计算输出值并更新CAN发送缓冲区
 *
 * @param motor Struct_RM_Motor_M3508结构体指针
 */
void DJI_M3508_TIM_PID_PeriodElapsedCallback(Struct_RM_Motor_M3508 *motor)
{
    if (motor->RM_Motor_Status == RM_Motor_Status_Disable)
    {
        DJI_M3508_Set_Out(motor, 0.0f);
        DJI_M3508_Output(motor);
        return;
    }

    switch (motor->Control_Method)
    {
        case Control_Method_OPENLOOP:
            {

            }
        break;
        //默认闭环扭矩控制
        case Control_Method_TORQUE:
            {
                if (motor->Torque_Max > 0.0f)
                {
                    DJI_M3508_Set_Out(motor, motor->Target_Torque / motor->Torque_Max * (float)motor->Output_Max);
                }
                else
                {
                    DJI_M3508_Set_Out(motor, 0.0f);
                }
            }
        break;
        case Control_Method_OMEGA:
            {
                PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
                PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
                PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
                DJI_M3508_Set_Out(motor, PID_Get_Out(&motor->PID_Omega));
            }
        break;
        case Control_Method_ANGLE:
            {
                PID_Set_Target(&motor->PID_Angle, motor->Target_Angle);
                PID_Set_Now(&motor->PID_Angle, motor->Now_Angle);
                PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Angle);
                motor->Target_Omega = PID_Get_Out(&motor->PID_Angle);
                PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
                PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
                PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
                DJI_M3508_Set_Out(motor, PID_Get_Out(&motor->PID_Omega));
            }
        break;
        default:
            {
                DJI_M3508_Set_Out(motor, 0.0f);
            }
        break;
    }
    DJI_M3508_Output(motor);
}