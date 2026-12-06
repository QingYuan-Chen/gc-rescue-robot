#include "servo.h"

#include "main.h"

#include "FreeRTOS.h"
#include "task.h"

#define SERVO_PERIOD_US 20000U
#define SERVO_TIM7_PSC 239U /* 240 MHz / 240 = 1 MHz，1 tick = 1 μs */
#define SERVO_TIM7_IRQ_PRIORITY 6U

/* 0 表示该路关闭，对应引脚保持低电平。 */
static servo_gimbal_pose_t gimbal_pose;
static servo_gripper_state_t gripper_state;
static volatile uint16_t gimbal_pulse_us;
static volatile uint16_t gripper_pulse_us;
static uint32_t gimbal_changed_ms;
static uint32_t gripper_changed_ms;
static uint32_t frame_gimbal_us;
static uint32_t frame_gripper_us;
static uint8_t phase;
static bool running;

static void stop_timer_and_low(void)
{
    TIM7->CR1 = 0U;
    TIM7->DIER = 0U;
    TIM7->SR = 0U;
    GPIOE->BSRR = ((uint32_t)Servo1_Pin | (uint32_t)Servo2_Pin) << 16U;
    frame_gimbal_us = 0U;
    frame_gripper_us = 0U;
    phase = 0U;
    running = false;
}

static void start_timer_if_needed(void)
{
    if (running)
    {
        return;
    }
    running = true;
    phase = 0U;
    TIM7->CNT = 0U;
    TIM7->ARR = 50U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
    TIM7->DIER = TIM_DIER_UIE;
    TIM7->CR1 = TIM_CR1_CEN;
}

static void sync_timer_state(void)
{
    if (gimbal_pulse_us == 0U && gripper_pulse_us == 0U)
    {
        stop_timer_and_low();
    }
    else
    {
        start_timer_if_needed();
    }
}

void servo_init(void)
{
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->CR1 = 0U;
    TIM7->DIER = 0U;
    TIM7->PSC = SERVO_TIM7_PSC;
    TIM7->ARR = SERVO_PERIOD_US - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
    HAL_NVIC_SetPriority(TIM7_IRQn, SERVO_TIM7_IRQ_PRIORITY, 0U);
    HAL_NVIC_ClearPendingIRQ(TIM7_IRQn);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);

    gimbal_pose = SERVO_GIMBAL_OFF;
    gripper_state = SERVO_GRIPPER_OFF;
    gimbal_pulse_us = 0U;
    gripper_pulse_us = 0U;
    gimbal_changed_ms = 0U;
    gripper_changed_ms = 0U;
    stop_timer_and_low();
}

bool servo_set_gimbal(servo_gimbal_pose_t pose)
{
    uint16_t pulse_us;
    switch (pose)
    {
    case SERVO_GIMBAL_OFF:
        pulse_us = 0U;
        break;
    case SERVO_GIMBAL_OVERLOOK:
        pulse_us = SERVO_GIMBAL_OVERLOOK_US;
        break;
    case SERVO_GIMBAL_SEARCH:
        pulse_us = SERVO_GIMBAL_SEARCH_US;
        break;
    default:
        return false;
    }

    const uint32_t now_ms = HAL_GetTick();
    taskENTER_CRITICAL();
    if (gimbal_pose != pose)
    {
        gimbal_pose = pose;
        gimbal_changed_ms = now_ms;
    }
    gimbal_pulse_us = pulse_us;
    sync_timer_state();
    taskEXIT_CRITICAL();
    return true;
}

bool servo_set_gripper(servo_gripper_state_t state)
{
    uint16_t pulse_us;
    switch (state)
    {
    case SERVO_GRIPPER_OFF:
        pulse_us = 0U;
        break;
    case SERVO_GRIPPER_OPEN:
        pulse_us = SERVO_GRIPPER_OPEN_US;
        break;
    case SERVO_GRIPPER_CLOSED:
        pulse_us = SERVO_GRIPPER_CLOSED_US;
        break;
    default:
        return false;
    }

    const uint32_t now_ms = HAL_GetTick();
    taskENTER_CRITICAL();
    if (gripper_state != state)
    {
        gripper_state = state;
        gripper_changed_ms = now_ms;
    }
    gripper_pulse_us = pulse_us;
    sync_timer_state();
    taskEXIT_CRITICAL();
    return true;
}

void servo_disable_all(void)
{
    const uint32_t now_ms = HAL_GetTick();
    taskENTER_CRITICAL();
    if (gimbal_pose != SERVO_GIMBAL_OFF)
    {
        gimbal_pose = SERVO_GIMBAL_OFF;
        gimbal_changed_ms = now_ms;
    }
    if (gripper_state != SERVO_GRIPPER_OFF)
    {
        gripper_state = SERVO_GRIPPER_OFF;
        gripper_changed_ms = now_ms;
    }
    gimbal_pulse_us = 0U;
    gripper_pulse_us = 0U;
    stop_timer_and_low();
    taskEXIT_CRITICAL();
}

void servo_get_status(servo_status_t *status)
{
    if (status == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    status->gimbal_pose = gimbal_pose;
    status->gripper_state = gripper_state;
    status->gimbal_pulse_us = gimbal_pulse_us;
    status->gripper_pulse_us = gripper_pulse_us;
    status->gimbal_changed_ms = gimbal_changed_ms;
    status->gripper_changed_ms = gripper_changed_ms;
    status->running = running;
    taskEXIT_CRITICAL();
}

void TIM7_IRQHandler(void)
{
    if ((TIM7->SR & TIM_SR_UIF) == 0U)
    {
        return;
    }
    TIM7->SR = 0U;

    /* 三阶段时分复用：Servo1 高电平 -> Servo2 高电平 -> 剩余低电平周期（合计 20 ms）。 */
    if (phase == 0U)
    {
        frame_gimbal_us = gimbal_pulse_us;
        frame_gripper_us = gripper_pulse_us;
        if (frame_gimbal_us != 0U)
        {
            TIM7->ARR = frame_gimbal_us - 1U;
            TIM7->CNT = 0U;
            TIM7->SR = 0U;
            GPIOE->BSRR = Servo1_Pin;
            phase = 1U;
            return;
        }
        if (frame_gripper_us != 0U)
        {
            TIM7->ARR = frame_gripper_us - 1U;
            TIM7->CNT = 0U;
            TIM7->SR = 0U;
            GPIOE->BSRR = Servo2_Pin;
            phase = 2U;
            return;
        }
        TIM7->ARR = SERVO_PERIOD_US - 1U;
        return;
    }

    if (phase == 1U)
    {
        GPIOE->BSRR = (uint32_t)Servo1_Pin << 16U;
        if (frame_gripper_us != 0U)
        {
            TIM7->ARR = frame_gripper_us - 1U;
            TIM7->CNT = 0U;
            TIM7->SR = 0U;
            GPIOE->BSRR = Servo2_Pin;
            phase = 2U;
            return;
        }
        TIM7->ARR = SERVO_PERIOD_US - frame_gimbal_us - 1U;
        phase = 0U;
        return;
    }

    GPIOE->BSRR = (uint32_t)Servo2_Pin << 16U;
    TIM7->ARR = SERVO_PERIOD_US - frame_gimbal_us - frame_gripper_us - 1U;
    phase = 0U;
}
