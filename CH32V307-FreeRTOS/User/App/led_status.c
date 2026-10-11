#include "led_status.h"

#include "FreeRTOS.h"
#include "task.h"
#include "IMU_app.h"
#include "mag_encoder.h"
#include "board_native.h"
#include "ch32v30x_gpio.h"

#include <math.h>

#define LED_STATUS_GPIO                 GPIOB
#define LED_STATUS_PIN                  GPIO_Pin_11
#define LED_STATUS_TASK_PERIOD_MS       (10U)
#define LED_STATUS_INIT_DELAY_MS        (1500U)
#define LED_STATUS_ENCODER_FAST_MS      (120U)
#define LED_STATUS_IMU_SLOW_MS          (600U)
#define LED_STATUS_BREATH_PERIOD_MS     (1600U)
#define LED_STATUS_BREATH_PWM_PERIOD_MS (100U)
#define LED_STATUS_BREATH_MIN_LEVEL     (5U)
#define LED_STATUS_BREATH_MAX_LEVEL     (95U)

typedef enum
{
  LED_STATUS_INIT = 0U,
  LED_STATUS_NORMAL,
  LED_STATUS_ENCODER_OFFLINE,
  LED_STATUS_IMU_OFFLINE,
  LED_STATUS_IMU_INVALID
} led_status_mode_t;

static volatile uint8_t s_started = 0U;

static void LedStatus_Set(uint8_t on)
{
  if (on != 0U)
  {
    GPIO_SetBits(LED_STATUS_GPIO, LED_STATUS_PIN);
  }
  else
  {
    GPIO_ResetBits(LED_STATUS_GPIO, LED_STATUS_PIN);
  }
}

static uint8_t LedStatus_EncoderOnline(void)
{
  return (uint8_t)((MagEncoder_IsAngleValid(1) != 0U) &&
                   (MagEncoder_IsAngleValid(2) != 0U));
}

static uint8_t LedStatus_ImuAllZero(const imu_app_state_t *state)
{
  const float eps = 1.0e-6f;

  return (uint8_t)((fabsf(state->accel_x_mps2) < eps) &&
                   (fabsf(state->accel_y_mps2) < eps) &&
                   (fabsf(state->accel_z_mps2) < eps) &&
                   (fabsf(state->gyro_x_rps) < eps) &&
                   (fabsf(state->gyro_y_rps) < eps) &&
                   (fabsf(state->gyro_z_rps) < eps) &&
                   (fabsf(state->yaw_deg) < eps) &&
                   (fabsf(state->pitch_deg) < eps) &&
                   (fabsf(state->roll_deg) < eps) &&
                   (fabsf(state->quat_w) < eps) &&
                   (fabsf(state->quat_x) < eps) &&
                   (fabsf(state->quat_y) < eps) &&
                   (fabsf(state->quat_z) < eps));
}

static uint8_t LedStatus_ImuInvalid(const imu_app_state_t *state)
{
  return (uint8_t)((state->data_valid == 0U) ||
                   LedStatus_ImuAllZero(state) ||
                   !isfinite(state->yaw_deg) ||
                   !isfinite(state->gyro_z_rps));
}

static led_status_mode_t LedStatus_GetMode(const imu_app_state_t *imu_state)
{
  if (LedStatus_EncoderOnline() == 0U)
  {
    return LED_STATUS_ENCODER_OFFLINE;
  }

  if (imu_state->data_valid == 0U)
  {
    return LED_STATUS_IMU_OFFLINE;
  }

  if (LedStatus_ImuInvalid(imu_state) != 0U)
  {
    return LED_STATUS_IMU_INVALID;
  }

  return LED_STATUS_NORMAL;
}

static void LedStatus_Breath(uint32_t tick_ms)
{
  uint32_t phase = tick_ms % LED_STATUS_BREATH_PERIOD_MS;
  uint32_t level;
  uint32_t pwm_phase = tick_ms % LED_STATUS_BREATH_PWM_PERIOD_MS;
  uint32_t on_ms;

  if (phase < (LED_STATUS_BREATH_PERIOD_MS / 2U))
  {
    level = LED_STATUS_BREATH_MIN_LEVEL +
            ((LED_STATUS_BREATH_MAX_LEVEL - LED_STATUS_BREATH_MIN_LEVEL) * phase) /
            (LED_STATUS_BREATH_PERIOD_MS / 2U);
  }
  else
  {
    level = LED_STATUS_BREATH_MAX_LEVEL -
            ((LED_STATUS_BREATH_MAX_LEVEL - LED_STATUS_BREATH_MIN_LEVEL) *
             (phase - (LED_STATUS_BREATH_PERIOD_MS / 2U))) /
            (LED_STATUS_BREATH_PERIOD_MS / 2U);
  }

  on_ms = (LED_STATUS_BREATH_PWM_PERIOD_MS * level) / 100U;
  LedStatus_Set((uint8_t)(pwm_phase < on_ms));
}

void LedStatus_Init(void)
{
  LedStatus_Set(0U);
  s_started = 0U;
}

void LedStatus_Start(void)
{
  s_started = 1U;
  LedStatus_Set(0U);
}

void LedStatus_Task(void *argument)
{
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t start_tick = Board_GetTickMs();
  uint32_t tick_ms;
  uint32_t elapsed_ms;
  uint32_t phase_tick;
  imu_app_state_t imu_state;
  led_status_mode_t mode;

  (void)argument;
  IMU_App_GetState(&imu_state);

  for (;;)
  {
    tick_ms = Board_GetTickMs();
    elapsed_ms = tick_ms - start_tick;
    IMU_App_GetState(&imu_state);

    if ((s_started == 0U) || (elapsed_ms < LED_STATUS_INIT_DELAY_MS))
    {
      LedStatus_Set(0U);
    }
    else
    {
      mode = LedStatus_GetMode(&imu_state);
      if (mode == LED_STATUS_NORMAL)
      {
        LedStatus_Breath(tick_ms);
      }
      else if (mode == LED_STATUS_IMU_INVALID)
      {
        LedStatus_Set(1U);
      }
      else if (mode == LED_STATUS_ENCODER_OFFLINE)
      {
        phase_tick = tick_ms % LED_STATUS_ENCODER_FAST_MS;
        LedStatus_Set((uint8_t)(phase_tick < (LED_STATUS_ENCODER_FAST_MS / 2U)));
      }
      else
      {
        phase_tick = tick_ms % LED_STATUS_IMU_SLOW_MS;
        LedStatus_Set((uint8_t)(phase_tick < (LED_STATUS_IMU_SLOW_MS / 2U)));
      }
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(LED_STATUS_TASK_PERIOD_MS));
  }
}
