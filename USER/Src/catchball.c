//
// Created by chengfeng on 25-7-29.
//

#include "catchball.h"
#include <string.h> // 提供 memset 函数声明
#include "ibus.h"
#include "wheelchassis.h"

extern CAN_HandleTypeDef hcan1;

uint8_t G_CatchBall_FeedbackData[3][8];
MotorData CatchBall_MotorData;
PID_Params CatchBall_ANGLE_PID_Params[2];
PID_Params CatchBall_SPEED_PID_Params[2];
uint8_t CatchBall_Flag = 0;
float Expect_Angle[3] = {0};
extern ProcessedChannelValue G_Value;


void CatchBall_CAN_SendData(uint8_t *data)
{
    uint32_t TxMailbox;

    CAN_TxHeaderTypeDef TxHeader;
    TxHeader.StdId = 0x1FF;
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 0x08;
    TxHeader.TransmitGlobalTime = DISABLE;

    HAL_CAN_AddTxMessage(&hcan1, &TxHeader, data, &TxMailbox);
}

void CatchBall_GetFeedbackData(MotorData data[3])
{
    for (int i = 0; i < 3; i++)
    {
        data[i].angle = ((G_CatchBall_FeedbackData[i][0] << 8) | G_CatchBall_FeedbackData[i][1]) * 360.0f / 8191.0f;
        if (i != 0)
        {
            data[i].speed = (int16_t) ((G_CatchBall_FeedbackData[i][2] << 8) | G_CatchBall_FeedbackData[i][3]) / 60.0f /
                            (36.0f / 1.0f); // 单位：r/s
        } else
        {
            data[i].speed = (int16_t) ((G_CatchBall_FeedbackData[i][2] << 8) | G_CatchBall_FeedbackData[i][3]) / 60.0f /
                            (3591.0f / 187.0f);
        }
        data[i].TorqueCurrent = (int16_t) ((G_CatchBall_FeedbackData[i][4] << 8) | G_CatchBall_FeedbackData[i][5]) *
                                20.0f / 16384.0f;
    }
}

void CatchBall_CAN_SendCurrent(float *current)
{
    uint8_t data[8];
    int16_t tmp[4];
    for (int i = 0; i < 4; i++)
    {
        tmp[i] = (int16_t)current[i];  // 直接转换为整数，因为范围已经是 -16384 到 +16384
    }
    int j = 0;
    for (int i = 0; i < 8; i += 2)
    {
        data[i] = tmp[i - j] >> 8;
        data[i + 1] = tmp[i - j];
        j++;
    }
    CatchBall_CAN_SendData(data);
}

void CatchBall_Init_PID_Params(void)
{
	// 上升的PID参数
    // 角度环PID参数
    CatchBall_ANGLE_PID_Params[1].Kp = 10.0f;
    CatchBall_ANGLE_PID_Params[1].Ki = 1.0f;
    CatchBall_ANGLE_PID_Params[1].Kd = 0.0f;
    CatchBall_ANGLE_PID_Params[1].IntegralLimit = 5400.0f;
    CatchBall_ANGLE_PID_Params[1].OutputLimit = 5400.0f;

    // 速度环PID参数
    CatchBall_SPEED_PID_Params[1].Kp = 0.8f;
    CatchBall_SPEED_PID_Params[1].Ki = 0.5f;
    CatchBall_SPEED_PID_Params[1].Kd = 0.0f;
    CatchBall_SPEED_PID_Params[1].IntegralLimit = 2000.0f;
    CatchBall_SPEED_PID_Params[1].OutputLimit = 2000.0f; // 补偿量限幅
	
    // 下降的PID参数
    // 角度环PID参数
    CatchBall_ANGLE_PID_Params[0].Kp = 3.0f;
    CatchBall_ANGLE_PID_Params[0].Ki = 0.02f;
    CatchBall_ANGLE_PID_Params[0].Kd = 1.0f;
    CatchBall_ANGLE_PID_Params[0].IntegralLimit = 100.0f;
    CatchBall_ANGLE_PID_Params[0].OutputLimit = 500.0f;

    // 速度环PID参数
    CatchBall_SPEED_PID_Params[0].Kp = 1.0f;
    CatchBall_SPEED_PID_Params[0].Ki = 0.02f;
    CatchBall_SPEED_PID_Params[0].Kd = 0.25f;
    CatchBall_SPEED_PID_Params[0].IntegralLimit = 100.0f;
    CatchBall_SPEED_PID_Params[0].OutputLimit = 1000.0f; // 补偿量限幅

    
}

void CatchBall_TurnAngleControl(float expectangle, float *ExpectSpeed, float anglenow,PID_Params CatchBall_ANGLE_PID_Params)
{
    static float Integral = 0.0f;
    static float Error = 0.0f, Errorlast = 0.0f;
    static float anglelast = 0.0f;
    static float turn_angle = 0.0f;
    
    float Kp = CatchBall_ANGLE_PID_Params.Kp;
    float Ki = CatchBall_ANGLE_PID_Params.Ki;
    float Kd = CatchBall_ANGLE_PID_Params.Kd;
    float IntegralLimit = CatchBall_ANGLE_PID_Params.IntegralLimit;
    float OutputLimit = CatchBall_ANGLE_PID_Params.OutputLimit;

    float angle_diff = anglenow - anglelast;
		
		if (angle_diff > 180.0f) {
        angle_diff -= 360.0f;  // 反向跨越
    } else if (angle_diff < -180.0f) {
        angle_diff += 360.0f;  // 正向跨越
    }
    turn_angle += angle_diff;
		
		Error = expectangle - turn_angle;
		Integral += Error;
    if (Integral > IntegralLimit)
    {
        Integral = IntegralLimit;
    }
    if (Integral < -IntegralLimit)
    {
        Integral = -IntegralLimit;
    }
		
		static float last_ExpectSpeed = 0;
		float max_accel = 1000.0f; // 每次最多加速多少（单位：期望速度/s）

		float delta = *ExpectSpeed - last_ExpectSpeed;
		if (delta > max_accel) delta = max_accel;
		if (delta < -max_accel) delta = -max_accel;

		*ExpectSpeed = last_ExpectSpeed + delta;
		last_ExpectSpeed = *ExpectSpeed;
		
    // 正确的跨越判断：基于角度差大小，不是速度
    

  
    
    // 更新积分项并限幅
    

    // 计算PID输出并限幅
    *ExpectSpeed = Kp * Error + Ki * Integral + Kd * (Error - Errorlast);
    if (*ExpectSpeed > OutputLimit)
    {
        *ExpectSpeed = OutputLimit;
    }
    if (*ExpectSpeed < -OutputLimit)
    {
        *ExpectSpeed = -OutputLimit;
    }

    Errorlast = Error;
    anglelast = anglenow;
}





void CatchBall_MotorSpeedControl(float *ExpectSpeed, float *Current_Output, MotorData *data,PID_Params CatchBall_SPEED_PID_Params)
{
    static float Integral[3];
    static float Error[3], Errorlast[3];
    float Kp = CatchBall_SPEED_PID_Params.Kp;
    float Ki = CatchBall_SPEED_PID_Params.Ki;
    float Kd = CatchBall_SPEED_PID_Params.Kd;
    float IntegralLimit = CatchBall_SPEED_PID_Params.IntegralLimit;
    float OutputLimit = CatchBall_SPEED_PID_Params.OutputLimit;

    for (int i = 0; i < 3; i++)
    {
        Error[i] = ExpectSpeed[i] - data[i].speed;
        // 更新积分项
        Integral[i] += Error[i];
        // 积分限幅
        if (Integral[i] > IntegralLimit)
        {
            Integral[i] = IntegralLimit;
        }
        if (Integral[i] < -IntegralLimit)
        {
            Integral[i] = -IntegralLimit;
        }

        // 计算PID输出
        Current_Output[i] = Kp * Error[i] + Ki * Integral[i] + Kd * (Error[i] - Errorlast[i]);

        // 输出限幅
        if (Current_Output[i] > OutputLimit)
        {
            Current_Output[i] = OutputLimit;
        }
        if (Current_Output[i] < -OutputLimit)
        {
            Current_Output[i] = -OutputLimit;
        }

        Errorlast[i] = Error[i];
    }
}

//5号电机为m3508，减速比为3591/187
void CatchBall_SetM3508Angle(float angle)
{
    Expect_Angle[0] = angle * 3591 / 187;
}


void CatchBall_PID_ResetIntegral(void)
{
    static float Integral_Angle[2] = {0};
    static float Integral_Speed[3] = {0};

    memset(Integral_Angle, 0, sizeof(Integral_Angle));
    memset(Integral_Speed, 0, sizeof(Integral_Speed));
}

void CatchBall_Task(void)
{
    MotorData data[3];
    CatchBall_GetFeedbackData(data);

    float ExpectSpeed[3] = {0.0f, 0.0f, 0.0f};
    float current[3];
    static uint8_t last_SWA = 255;

    if (G_Value.SWA == 0)
    {
        CatchBall_SetM3508Angle(0);
        CatchBall_TurnAngleControl(Expect_Angle[0],&ExpectSpeed[0], data[0].angle,CatchBall_ANGLE_PID_Params[0]);
		CatchBall_MotorSpeedControl(ExpectSpeed, current, data,CatchBall_SPEED_PID_Params[0]);
    }
		
    if (G_Value.SWA == 1)
    {
        CatchBall_SetM3508Angle(-570);
        CatchBall_TurnAngleControl(Expect_Angle[0],&ExpectSpeed[0], data[0].angle,CatchBall_ANGLE_PID_Params[1]);
		CatchBall_MotorSpeedControl(ExpectSpeed, current, data,CatchBall_SPEED_PID_Params[1]);
    }
   
		if (G_Value.SWA != last_SWA) 
		{
    CatchBall_PID_ResetIntegral(); 
    last_SWA = G_Value.SWA;
		}

    //CatchBall_TurnAngleControl(Expect_Angle[1],&ExpectSpeed[1], data[1].angle);
    //CatchBall_TurnAngleControl(Expect_Angle[2],&ExpectSpeed[2], data[2].angle);

    
    CatchBall_CAN_SendCurrent(current);
}

