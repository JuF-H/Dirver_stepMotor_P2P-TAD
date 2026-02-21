#ifndef __DRIVER_STEPMOTOR_H__
#define __DRIVER_STEPMOTOR_H__

#include "stm32f1xx_hal.h"   // 请根据实际芯片系列调整头文件
#include <stdlib.h>

/* 加减速状态枚举 */
typedef enum {
    ACCSpeed_Status = 0,    // 加速
    KEEPSpeed_Status,       // 匀速
    DECSpeed_Status,        // 减速
    CLEARSpeed_Status       // 停止
} AccelerationPhase;

typedef enum
{
    Failed = 0,
    OK = 1,
} setStates;

/* 步进电机实例结构体（包含硬件资源和运动参数） */
typedef struct {
    // 硬件资源
    TIM_HandleTypeDef *htim;        // 定时器句柄
    uint32_t           Channel;      // PWM通道
    GPIO_TypeDef      *en_Port;      // 使能引脚端口
    uint16_t           en_Pin;       // 使能引脚号
    GPIO_TypeDef      *dir_Port;     // 方向引脚端口
    uint16_t           dir_Pin;      // 方向引脚号
    uint32_t           TimerClkFreq; // 定时器时钟频率(Hz)
    uint16_t           StepsPerRev;  // 每转脉冲数（细分后）

    // 运动参数（单位：步，步/秒，步/秒²）
    int32_t  S_TARGET_POS;           // 目标位置
    int32_t  S_START_POS;            // 起始位置
    int32_t  S_CURRENT_POS;          // 当前位置
    int32_t  S_POSSHIFT;             // 单次运行步数
    uint32_t S_ABS_POSSHIFT;         // 单次运行步数绝对值
    uint32_t S_STEP_CNT;             // 已运行步数计数器

    int8_t   S_DIRECTION;            // 运行方向：1顺时针，-1逆时针

    uint16_t S_MAX_SPEED;            // 最大速度
    uint32_t S_MAX_SPEED_SQ;         // 最大速度平方
    uint16_t S_MIN_SPEED;            // 最小启动速度（可为0）
    uint32_t S_MIN_SPEED_SQ;         // 最小速度平方
    uint16_t S_CURRENT_SPEED;        // 当前速度
    uint32_t S_CURRENT_SPEED_SQ;     // 当前速度平方

    uint32_t S_ACCELERATION_VALUE;   // 加速度

    uint32_t S_ACC_STEPS;            // 理论加速步数
    uint32_t S_DEC_STEPS;            // 理论减速步数
    uint32_t S_ACC_ADD_DEC_STEPS;    // 理论加减速总步数

    uint32_t S_REAL_ACC_STEPS;       // 实际加速步数
    uint32_t S_REAL_DEC_STEPS;       // 实际减速步数

    AccelerationPhase S_CURRENT_STATUS; // 当前运行状态
    uint8_t BUSY;                   // 是否正在运行
} StepMotor_HandleTypeDef;

/* 函数声明 */
void StepMotor_Init(StepMotor_HandleTypeDef *hmotor,
                    TIM_HandleTypeDef *htim,
                    uint32_t Channel,
                    GPIO_TypeDef *EN__Port, uint16_t EN__Pin,
                    GPIO_TypeDef *DIR__Port, uint16_t DIR__Pin,
                    uint32_t TimerClkFreq,
                    uint16_t StepsPerRev,
                    uint16_t MaxSpeed,
                    uint16_t MinStartSpeed,
                    uint32_t ACCValue);

void StepMotor_Stop(StepMotor_HandleTypeDef *hmotor);
setStates StepMotor_TargetPos_Set(StepMotor_HandleTypeDef *hmotor, int32_t TargetPos);
void StepMotor_Pos_Run_Function(StepMotor_HandleTypeDef* hmotor); // 定时器中断中调用
setStates StepMotor_RelativeAngle_Set(StepMotor_HandleTypeDef *hmotor, float RelativeAngle);
setStates StepMotor_TargetAngle_Set(StepMotor_HandleTypeDef *hmotor, float TargetAngle);
uint8_t StepMotor_Busy(StepMotor_HandleTypeDef *hmotor);

#endif