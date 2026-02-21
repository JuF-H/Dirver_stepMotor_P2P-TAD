#include "Driver_StepMotor.h"
#include <math.h>       // 仅用于角度转换中的浮点，可替换为定点

/* 快速整数平方根（适用于32位无符号数） */
static uint32_t isqrt32(uint32_t x) {
    uint32_t res = 0;
    uint32_t bit = 1 << 30;  // 从最高位开始
    while (bit > x) bit >>= 2;
    while (bit != 0) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

/* 更新定时器频率（根据当前速度设置ARR和比较值） */
static inline void Update_TIM_Speed(StepMotor_HandleTypeDef *hmotor, uint16_t speed) {
    if (speed == 0) return;
    uint32_t psc = hmotor->htim->Init.Prescaler;
    uint32_t arr = hmotor->TimerClkFreq / ((psc + 1) * speed);
    if (arr > 65535) arr = 65535;   // 16位定时器上限
    __HAL_TIM_SET_AUTORELOAD(hmotor->htim, arr);
    __HAL_TIM_SET_COMPARE(hmotor->htim, hmotor->Channel, arr / 2);
}

/* 初始化步进电机实例 */
void StepMotor_Init(StepMotor_HandleTypeDef *hmotor,
                    TIM_HandleTypeDef *htim,
                    uint32_t Channel,
                    GPIO_TypeDef *EN__Port, uint16_t EN__Pin,
                    GPIO_TypeDef *DIR__Port, uint16_t DIR__Pin,
                    uint32_t TimerClkFreq,
                    uint16_t StepsPerRev,
                    uint16_t MaxSpeed,
                    uint16_t MinStartSpeed,
                    uint32_t ACCValue) {
    // 保存硬件资源
    hmotor->htim = htim;
    hmotor->Channel = Channel;
    hmotor->en_Port = EN__Port;
    hmotor->en_Pin = EN__Pin;
    hmotor->dir_Port = DIR__Port;
    hmotor->dir_Pin = DIR__Pin;
    hmotor->TimerClkFreq = TimerClkFreq;
    hmotor->StepsPerRev = StepsPerRev;

    // 停止电机输出
    HAL_TIM_Base_Stop_IT(htim);
    HAL_TIM_PWM_Stop(htim, Channel);
    HAL_GPIO_WritePin(EN__Port, EN__Pin, GPIO_PIN_SET);   // 禁用使能（高电平有效？请根据实际修改）

    // 初始化运动参数
    hmotor->S_TARGET_POS = 0;
    hmotor->S_CURRENT_POS = 0;
    hmotor->S_START_POS = 0;
    hmotor->S_STEP_CNT = 0;
    hmotor->S_DIRECTION = 0;
    hmotor->S_POSSHIFT = 0;

    hmotor->S_MAX_SPEED = MaxSpeed;
    hmotor->S_MIN_SPEED = MinStartSpeed;
    hmotor->S_CURRENT_SPEED = MinStartSpeed;
    // 如果最小速度为0，暂不更新定时器（后续在设置目标时处理）
    if (MinStartSpeed != 0) {
        Update_TIM_Speed(hmotor, MinStartSpeed);
    }

    hmotor->S_ACCELERATION_VALUE = ACCValue;

    // 理论加减速步数
    if (MinStartSpeed == 0) {
        // 从0开始加速
        hmotor->S_ACC_STEPS = (MaxSpeed * MaxSpeed) / (2 * ACCValue);
    } else {
        hmotor->S_ACC_STEPS = (MaxSpeed * MaxSpeed - MinStartSpeed * MinStartSpeed) / (2 * ACCValue);
    }
    hmotor->S_DEC_STEPS = hmotor->S_ACC_STEPS;   // 对称加减速

    hmotor->S_MIN_SPEED_SQ = (uint32_t)MinStartSpeed * MinStartSpeed;
    hmotor->S_MAX_SPEED_SQ = (uint32_t)MaxSpeed * MaxSpeed;

    hmotor->S_CURRENT_STATUS = CLEARSpeed_Status;
    hmotor->BUSY = 0;
}

/* 紧急停止电机 */
void StepMotor_Stop(StepMotor_HandleTypeDef *hmotor) {
    HAL_TIM_Base_Stop_IT(hmotor->htim);
    HAL_TIM_PWM_Stop(hmotor->htim, hmotor->Channel);
    HAL_GPIO_WritePin(hmotor->en_Port, hmotor->en_Pin, GPIO_PIN_SET); // 禁用使能
    hmotor->S_CURRENT_STATUS = CLEARSpeed_Status;
    hmotor->BUSY = 0;
    hmotor->S_TARGET_POS = hmotor->S_CURRENT_POS;   // 防止意外重启
    hmotor->S_CURRENT_SPEED = hmotor->S_MIN_SPEED;  // 复位启动速度
}

/* 设置目标位置（绝对位置） */
setStates StepMotor_TargetPos_Set(StepMotor_HandleTypeDef *hmotor, int32_t TargetPos) {
    // 检查电机是否正在运行，如果是则拒绝新的设置
    if (hmotor->BUSY)
    {
        return Failed; // 电机正在运行，拒绝新的目标位置设置
    }
    else
    {
        // 停止当前运动
        HAL_TIM_Base_Stop_IT(hmotor->htim);
        HAL_TIM_PWM_Stop(hmotor->htim, hmotor->Channel);
        HAL_GPIO_WritePin(hmotor->en_Port, hmotor->en_Pin, GPIO_PIN_SET);

        hmotor->S_TARGET_POS = TargetPos;
        hmotor->S_START_POS = hmotor->S_CURRENT_POS;
        hmotor->S_POSSHIFT = TargetPos - hmotor->S_START_POS;
        hmotor->S_ABS_POSSHIFT = abs(hmotor->S_POSSHIFT);
        hmotor->S_ACC_ADD_DEC_STEPS = hmotor->S_ACC_STEPS + hmotor->S_DEC_STEPS;

        // 计算实际加减速步数（支持最小速度为0）
        if (hmotor->S_ABS_POSSHIFT > hmotor->S_ACC_ADD_DEC_STEPS)
        {
            hmotor->S_REAL_ACC_STEPS = hmotor->S_ACC_STEPS;
            hmotor->S_REAL_DEC_STEPS = hmotor->S_DEC_STEPS;
        }
        else
        {
            // 三角形或梯形（无匀速）——加速和减速步数相等，多出的一步作为匀速
            hmotor->S_REAL_ACC_STEPS = hmotor->S_ABS_POSSHIFT / 2;
            hmotor->S_REAL_DEC_STEPS = hmotor->S_ABS_POSSHIFT / 2; // 相等，总和可能小于总步数，多余步为匀速
        }

        // 方向判断
        hmotor->S_DIRECTION = (hmotor->S_POSSHIFT > 0) ? 1 : -1;
        HAL_GPIO_WritePin(hmotor->dir_Port, hmotor->dir_Pin,
                          (hmotor->S_DIRECTION > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        hmotor->S_STEP_CNT = 0;
        hmotor->S_CURRENT_STATUS = CLEARSpeed_Status; // 进入准备状态
        hmotor->S_CURRENT_SPEED = hmotor->S_MIN_SPEED;

        // 启动前的速度设置：若最小速度为0，则先设置为第一步的速度
        if (hmotor->S_MIN_SPEED == 0)
        {
            uint32_t first_speed_sq = 2 * hmotor->S_ACCELERATION_VALUE;
            uint16_t first_speed = (uint16_t)isqrt32(first_speed_sq);
            Update_TIM_Speed(hmotor, first_speed);
        }
        else
        {
            Update_TIM_Speed(hmotor, hmotor->S_CURRENT_SPEED);
        }

        // 启动输出
        hmotor->BUSY = 1;
        HAL_GPIO_WritePin(hmotor->en_Port, hmotor->en_Pin, GPIO_PIN_RESET); // 使能（低电平有效？请根据实际修改）
        HAL_TIM_Base_Start_IT(hmotor->htim);
        HAL_TIM_PWM_Start(hmotor->htim, hmotor->Channel);
        return OK;
    }

}

/* 梯形加减速位置控制（在定时器中断中调用） */
void StepMotor_Pos_Run_Function(StepMotor_HandleTypeDef *hmotor) {
    // 到达目标位置则停止
    if (abs(hmotor->S_TARGET_POS - hmotor->S_CURRENT_POS) < 1) {
        hmotor->S_CURRENT_STATUS = CLEARSpeed_Status;
        hmotor->S_CURRENT_POS = hmotor->S_TARGET_POS;
        hmotor->BUSY = 0;
        HAL_GPIO_WritePin(hmotor->en_Port, hmotor->en_Pin, GPIO_PIN_SET);
        HAL_TIM_Base_Stop_IT(hmotor->htim);
        HAL_TIM_PWM_Stop(hmotor->htim, hmotor->Channel);
        return;
    }

    // 根据步数计数器确定当前阶段
    if (hmotor->S_STEP_CNT < hmotor->S_REAL_ACC_STEPS) {
        hmotor->S_CURRENT_STATUS = ACCSpeed_Status;
    } else if (hmotor->S_STEP_CNT < (hmotor->S_ABS_POSSHIFT - hmotor->S_REAL_DEC_STEPS)) {
        hmotor->S_CURRENT_STATUS = KEEPSpeed_Status;
    } else {
        hmotor->S_CURRENT_STATUS = DECSpeed_Status;
    }

    uint32_t dec_start_sq;
    uint32_t dec_step;

    switch (hmotor->S_CURRENT_STATUS) {
        case ACCSpeed_Status:
            // 加速阶段：根据最小速度是否为0选择公式
            if (hmotor->S_MIN_SPEED_SQ == 0) {
                // 从0开始加速：v² = 2 * a * (step_cnt + 1)
                hmotor->S_CURRENT_SPEED_SQ = 2 * hmotor->S_ACCELERATION_VALUE * (hmotor->S_STEP_CNT + 1);
            } else {
                // 从最小速度开始加速：v² = v0² + 2 * a * step_cnt
                hmotor->S_CURRENT_SPEED_SQ = hmotor->S_MIN_SPEED_SQ +
                                              2 * hmotor->S_ACCELERATION_VALUE * hmotor->S_STEP_CNT;
            }
            if (hmotor->S_CURRENT_SPEED_SQ > hmotor->S_MAX_SPEED_SQ)
                hmotor->S_CURRENT_SPEED_SQ = hmotor->S_MAX_SPEED_SQ;
            hmotor->S_CURRENT_SPEED = (uint16_t)isqrt32(hmotor->S_CURRENT_SPEED_SQ);
            Update_TIM_Speed(hmotor, hmotor->S_CURRENT_SPEED);
            hmotor->S_CURRENT_POS += hmotor->S_DIRECTION;
            hmotor->S_STEP_CNT++;
            break;

        case KEEPSpeed_Status:
            hmotor->S_CURRENT_POS += hmotor->S_DIRECTION;
            hmotor->S_STEP_CNT++;
            break;

        case DECSpeed_Status:
            // 计算减速起始速度平方
            if (hmotor->S_ABS_POSSHIFT > hmotor->S_ACC_ADD_DEC_STEPS) {
                dec_start_sq = hmotor->S_MAX_SPEED_SQ;
            } else {
                // 根据最小速度是否为0计算加速结束时的速度平方
                if (hmotor->S_MIN_SPEED_SQ == 0) {
                    // 加速最后一步的速度平方 = 2 * a * S_REAL_ACC_STEPS
                    dec_start_sq = 2 * hmotor->S_ACCELERATION_VALUE * hmotor->S_REAL_ACC_STEPS;
                } else {
                    dec_start_sq = hmotor->S_MIN_SPEED_SQ +
                                   2 * hmotor->S_ACCELERATION_VALUE * (hmotor->S_REAL_ACC_STEPS - 1);
                }
            }
            dec_step = hmotor->S_STEP_CNT - (hmotor->S_ABS_POSSHIFT - hmotor->S_REAL_DEC_STEPS);
            if (dec_step > 0) {
                hmotor->S_CURRENT_SPEED_SQ = dec_start_sq - 2 * hmotor->S_ACCELERATION_VALUE * dec_step;
                // 防止负值（理论上不会，但安全钳位）
                if (hmotor->S_CURRENT_SPEED_SQ > dec_start_sq) {
                    hmotor->S_CURRENT_SPEED_SQ = 0;
                }
                if (hmotor->S_CURRENT_SPEED_SQ < hmotor->S_MIN_SPEED_SQ)
                    hmotor->S_CURRENT_SPEED_SQ = hmotor->S_MIN_SPEED_SQ;
                hmotor->S_CURRENT_SPEED = (uint16_t)isqrt32(hmotor->S_CURRENT_SPEED_SQ);
                Update_TIM_Speed(hmotor, hmotor->S_CURRENT_SPEED);
            }
            hmotor->S_CURRENT_POS += hmotor->S_DIRECTION;
            hmotor->S_STEP_CNT++;
            break;

        case CLEARSpeed_Status:
        default:
            break;
    }
}

/* 相对角度设置（角度→步数，浮点运算，调用频率低，可接受） */
setStates StepMotor_RelativeAngle_Set(StepMotor_HandleTypeDef *hmotor, float RelativeAngle) {
    if (hmotor->BUSY) {
        return Failed;  // 电机正在运行，拒绝新的目标位置设置
    }else
    {
        if (RelativeAngle == 0.0f) return OK;
        int32_t steps = (int32_t)(RelativeAngle * hmotor->StepsPerRev / 360.0f);
        StepMotor_TargetPos_Set(hmotor, hmotor->S_CURRENT_POS + steps);
        return OK;
    }
}

/* 绝对角度设置 */
setStates StepMotor_TargetAngle_Set(StepMotor_HandleTypeDef *hmotor, float TargetAngle) {
    if (hmotor->BUSY) {
        return Failed;  // 电机正在运行，拒绝新的目标位置设置
    }else
    {
        int32_t targetPos = (int32_t)(TargetAngle * hmotor->StepsPerRev / 360.0f);
        StepMotor_TargetPos_Set(hmotor, targetPos);
        return OK;
    }

}

uint8_t StepMotor_Busy(StepMotor_HandleTypeDef *hmotor){
        return hmotor->BUSY;
}