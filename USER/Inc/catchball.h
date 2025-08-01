//
// Created by chengfeng on 25-7-29.
//

#ifndef CATCHBALL_H
#define CATCHBALL_H

#include "main.h"
#include "wheelchassis.h"


void CatchBall_CAN_SendCurrent(float *current);
void CatchBall_Task(void);
void CatchBall_Init_PID_Params(void);
void CatchBall_GetFeedbackData(MotorData data[3]);
void CatchBall_TurnAngleControl(float expectangle, float *ExpectSpeed, float anglenow,PID_Params CatchBall_ANGLE_PID_Params);
void CatchBall_SetM3508Angle(float angle);

#endif //CATCHBALL_H
