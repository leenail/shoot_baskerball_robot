//
// Created by chengfeng on 25-7-29.
//

#include "userit.h"


extern uint8_t G_FeedbackData[4][8];
extern uint8_t G_CatchBall_FeedbackData[3][8];
extern uint8_t wheelchassis_Task_Flag;
extern TIM_HandleTypeDef htim6;
extern uint8_t CatchBall_Flag;

/**
 * @brief CAN FIFO0消息挂起回调。
 *
 * 功能：
 * - 接收并解析0x201~0x204反馈报文，存入全局反馈缓冲区。
 *
 * @param hcan CAN句柄指针。
 *
 * 注意事项：
 * - 仅处理0x201~0x204，其他ID自动丢弃。
 * - 需在HAL库中注册为回调。
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t Rxdata[8];

    CAN_RxHeaderTypeDef RxHeader;

    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, Rxdata);

    switch (RxHeader.StdId)
    {
        case 0x201:
            for (int i = 0; i < 8; i++)
            {
                G_FeedbackData[0][i] = Rxdata[i];
            }
            break;
        case 0x202:
            for (int i = 0; i < 8; i++)
            {
                G_FeedbackData[1][i] = Rxdata[i];
            }
            break;
        case 0x203:
            for (int i = 0; i < 8; i++)
            {
                G_FeedbackData[2][i] = Rxdata[i];
            }
            break;
        case 0x204:
            for (int i = 0; i < 8; i++)
            {
                G_FeedbackData[3][i] = Rxdata[i];
            }
            break;
        case 0x205:
            for (int i = 0; i < 8; i++)
            {
                G_CatchBall_FeedbackData[0][i] = Rxdata[i];
            }
            break;
        case 0x206:
            for (int i = 0; i < 8; i++)
            {
                G_CatchBall_FeedbackData[1][i] = Rxdata[i];
            }
            break;
        case 0x207:
            for (int i = 0; i < 8; i++)
            {
                G_CatchBall_FeedbackData[2][i] = Rxdata[i];
            }
            break;
        default:
        {
            break;
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim6)
    {
        wheelchassis_Task_Flag = 1;
        CatchBall_Flag = 1;
    }
}
