/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// ─────────────────────────────────────────────────────────────
// PROJECT : Smart Contactless Conveyor Sorting System
// BOARD   : Nucleo-F303RE (STM32F303RETx)
// DRIVER  : ULN2003 (4-wire half-step sequence)
// PINS    : PA0 = TRIG (GPIO Out)
//           PA1 = TIM2_CH2 Echo (Input Capture)
//           PA8 = TIM1_CH1 Servo PWM
//           PC0 = IN1 | PC1 = IN2 | PC2 = IN3 | PC3 = IN4
// ─────────────────────────────────────────────────────────────

// ── Sorting threshold ─────────────────────────────────────────
// Objects BELOW this height → Bin A (short)
// Objects AT or ABOVE      → Bin B (tall)
#define HEIGHT_THRESHOLD_CM     5.0f

// ── Servo pulse widths (TIM1 at 1 MHz → 1 tick = 1 µs) ───────
#define SERVO_CENTER            1500   // Neutral — arm resting
#define SERVO_BIN_A             1000   // Arm sweeps LEFT  → Bin A
#define SERVO_BIN_B             2000   // Arm sweeps RIGHT → Bin B
#define SERVO_HOLD_MS           500    // Hold push position (ms)

// ── Stepper belt speed ────────────────────────────────────────
// ULN2003 + 28BYJ-48 uses a half-step sequence of 8 steps.
// Each call to stepper_step() fires one entry in that sequence.
// Delay between steps controls speed.
// 28BYJ-48 spec: minimum ~1 ms between steps at full load.
// Start at 3 ms for reliability, reduce carefully if needed.
#define STEP_DELAY_MS           1      // Delay between each half-step (ms)

// ── Sensor geometry ───────────────────────────────────────────
#define SENSOR_HEIGHT_CM        20.0f  // Sensor face to belt (cm)
#define SOUND_SPEED_DIVIDER     58.0f  // µs-to-cm: echo_µs / 58 = cm
#define SORT_COOLDOWN_MS     2000   // Wait 2 seconds after sorting
                                    // before allowing next detection.
                                    // Gives object time to clear the belt.

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// ── ULN2003 half-step sequence ────────────────────────────────
// The 28BYJ-48 motor has 4 coils: A, B, C, D (IN1–IN4).
// Half-stepping energizes them in 8 phases instead of 4.
// This gives smoother rotation and doubles angular resolution.
//
// Each row is one phase: {IN1, IN2, IN3, IN4}
// 1 = coil energized (GPIO HIGH), 0 = coil off (GPIO LOW)
//
// Phase table (half-step, 8 steps per electrical cycle):
//        IN1  IN2  IN3  IN4
// Step 0:  1    0    0    0   → only coil A energized
// Step 1:  1    1    0    0   → coils A+B energized
// Step 2:  0    1    0    0   → only coil B energized
// Step 3:  0    1    1    0   → coils B+C energized
// Step 4:  0    0    1    0   → only coil C energized
// Step 5:  0    0    1    1   → coils C+D energized
// Step 6:  0    0    0    1   → only coil D energized
// Step 7:  1    0    0    1   → coils D+A energized
// Then repeats from Step 0.
//
// Reversing the table (7→0) reverses motor direction.

const uint8_t step_sequence[8][4] = {
  {1, 0, 0, 0},  // Step 0
  {1, 1, 0, 0},  // Step 1
  {0, 1, 0, 0},  // Step 2
  {0, 1, 1, 0},  // Step 3
  {0, 0, 1, 0},  // Step 4
  {0, 0, 1, 1},  // Step 5
  {0, 0, 0, 1},  // Step 6
  {1, 0, 0, 1},  // Step 7
};

uint8_t step_index = 0;
// Tracks which row of step_sequence we fire next.
// Increments (or decrements for reverse) each call to stepper_step().

// ── TIM2 CH2 Input Capture variables ─────────────────────────
volatile uint32_t ic_val1 = 0;   // Timer count at Echo rising edge
volatile uint32_t ic_val2 = 0;   // Timer count at Echo falling edge
volatile uint8_t  ic_done = 0;   // 1 = both edges captured
volatile uint8_t  ic_edge = 0;   // 0 = waiting rising, 1 = waiting falling

uint8_t sort_in_progress = 0;
// 0 = system idle, ready to detect and sort
// 1 = sorting just happened, cooldown active
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void delay_us(uint32_t us);
void stepper_step(void);
void stepper_stop(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  // ── Enable DWT cycle counter for delay_us() ──────────────
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  // Enables the DWT trace subsystem inside Cortex-M4 core.
  // Without this bit set, CYCCNT stays stuck at 0.

  DWT->CYCCNT = 0;
  // Reset cycle counter to 0 (clean starting point).

  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  // Starts CYCCNT ticking at 72 MHz (one count per CPU cycle).
  // Used by delay_us() for microsecond-accurate timing.

  // ── Start Servo PWM on TIM1 CH1 (PA8) ───────────────────
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  // Generates a continuous 50 Hz PWM signal on PA8.
  // Signal is always running; pulse width determines servo angle.

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, SERVO_CENTER);
  // Sets TIM1 CCR1 = 1500 → 1.5 ms pulse per 20 ms period.
  // Servo sits at center (neutral). Arm is not pushing anything.

  // ── Make sure all stepper coils start de-energized ───────
  stepper_stop();
  // Sets IN1–IN4 all LOW. Prevents motor from holding current
  // at startup (reduces heat and power draw when idle).
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
   // ═══════════════════════════════════════════════════════
   // SECTION A — Drive conveyor belt forward (runs every loop)
   // ═══════════════════════════════════════════════════════
   // stepper_step() fires the next phase in the half-step
   // sequence, then waits STEP_DELAY_MS before returning.
   // Calling it repeatedly in the loop keeps the belt moving.

   stepper_step();
   // Advances motor by one half-step (~0.088° for 28BYJ-48).
   // 4096 half-steps = 1 full shaft revolution (with gearbox).


   // ═══════════════════════════════════════════════════════
   // SECTION B — Trigger ultrasonic sensor every 50 ms
   // ═══════════════════════════════════════════════════════
   // We use a static timestamp to fire a measurement every
   // 50 ms regardless of how fast the stepper loop runs.

   static uint32_t last_measure_ms = 0;
   // Persists between loop iterations (initialized once to 0).

   if ((HAL_GetTick() - last_measure_ms) >= 50)
   {
     last_measure_ms = HAL_GetTick();
     // Record when this measurement started.

     // ── Reset capture state for fresh measurement ──────
     ic_done = 0;
     ic_edge = 0;

     // Set TIM2 CH2 to capture RISING edge first
     __HAL_TIM_SET_CAPTUREPOLARITY(&htim2, TIM_CHANNEL_2,
                                    TIM_INPUTCHANNELPOLARITY_RISING);
     // Configures CCER register: CC2P = 0 → rising edge.
     // Echo pin (PA1) going HIGH will trigger the interrupt.

     HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2);
     // Enables TIM2 CH2 input capture with interrupt.
     // Any edge on PA1 now calls HAL_TIM_IC_CaptureCallback().

     // ── Send 10 µs TRIG pulse to HC-SR04 ──────────────
     HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
     delay_us(10);
     // TRIG HIGH for 10 µs → sensor fires 8 ultrasonic bursts.
     HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
     // TRIG LOW → sensor starts listening for return echo.


     // ═══════════════════════════════════════════════════
     // SECTION C — Wait for echo measurement to complete
     // ═══════════════════════════════════════════════════

     uint32_t timeout_start = HAL_GetTick();
     while (ic_done == 0)
     {
       if ((HAL_GetTick() - timeout_start) > 30)
         break;
       // No echo within 30 ms → object out of range or absent.
       // Maximum HC-SR04 range ≈ 4 m → echo returns in < 24 ms.
       // 30 ms timeout gives comfortable margin.
     }

     HAL_TIM_IC_Stop_IT(&htim2, TIM_CHANNEL_2);
     // Stop input capture interrupt between measurements.
     // Prevents false edges during stepper switching noise
     // from being misread as an echo signal.


     // ═══════════════════════════════════════════════════
     // SECTION D — Calculate distance and object height
     // ═══════════════════════════════════════════════════

     if (ic_done == 1)
     {
       uint32_t echo_duration_us;

       if (ic_val2 >= ic_val1)
       {
         echo_duration_us = ic_val2 - ic_val1;
         // Standard case: falling edge counter > rising edge counter.
         // Direct subtraction gives echo pulse width in microseconds.
       }
       else
       {
         echo_duration_us = (65535 - ic_val1) + ic_val2;
         // Timer overflow: TIM2 counter wrapped from 65535 → 0
         // between the two captures. Correct for the wrap-around.
         // (65535 - ic_val1) = ticks from rising edge to overflow
         // + ic_val2         = ticks from 0 to falling edge
       }

       float distance_cm = (float)echo_duration_us / SOUND_SPEED_DIVIDER;
       // Convert echo pulse width to distance.
       // distance = echo_µs / 58 (speed of sound, round-trip ÷ 2 baked in)
       // Example: 1160 µs → 1160 / 58 = 20 cm from sensor to surface.

       float object_height_cm = SENSOR_HEIGHT_CM - distance_cm;
       // Sensor is mounted 20 cm above belt surface, pointing down.
       // distance_cm = gap between sensor and top of object.
       // height = 20 - distance.
       // Example: object is 8 cm tall → sensor reads 12 cm → 20 - 12 = 8 cm.

       if (object_height_cm < 0.0f) object_height_cm = 0.0f;
       // Clamp negative values (happen when belt is empty and
       // sensor reads slightly more than SENSOR_HEIGHT_CM due to noise).


       // ═══════════════════════════════════════════════
       // SECTION E — Sorting decision and servo action
       // ═══════════════════════════════════════════════

       if (object_height_cm > 0.5f && sort_in_progress == 0)
       {
           sort_in_progress = 1;
           // Lock out any further sort triggers immediately.
           // While this is 1, even if sensor fires again during
           // cooldown, the sort block will not re-enter.

           stepper_stop();
           // De-energize all 4 coils — belt stops moving.
           // Object stays in place under the servo arm.

           if (object_height_cm < HEIGHT_THRESHOLD_CM)
           {
               __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, SERVO_BIN_A);
               // Short object → CCR1 = 1000 → 1 ms pulse → servo left → Bin A
           }
           else
           {
               __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, SERVO_BIN_B);
               // Tall object → CCR1 = 2000 → 2 ms pulse → servo right → Bin B
           }

           HAL_Delay(SERVO_HOLD_MS);
           // Wait 500 ms — servo physically completes its push.

           __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, SERVO_CENTER);
           // Return arm to neutral (CCR1 = 1500 → 1.5 ms → center).

           HAL_Delay(300);
           // Wait 300 ms for arm to physically return to center.

           last_measure_ms = HAL_GetTick();
           // Reset sensor timestamp so the 50 ms interval
           // starts fresh AFTER the sort — not mid-cooldown.

           HAL_Delay(SORT_COOLDOWN_MS);
           // Block for 2 seconds — sorted object clears the belt.
           // No STEP pulses fire during this time (belt stays stopped).
           // Sensor cannot fire because last_measure_ms was just reset.

           sort_in_progress = 0;
           // Unlock — system is ready for the next object.
           // Belt resumes on the very next while(1) iteration.
       }
     }
   }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_TIM1
                              |RCC_PERIPHCLK_TIM2;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  PeriphClkInit.Tim2ClockSelection = RCC_TIM2CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
// ═══════════════════════════════════════════════════════════════
// stepper_step()
// ---------------------------------------------------------------
// Fires the next phase in the 8-step half-step sequence.
// Called repeatedly from the main loop to keep the belt moving.
// Each call = one half-step of the motor shaft.
//
// 28BYJ-48 with ULN2003:
//   - 8 half-steps per electrical cycle
//   - 64 electrical cycles per shaft revolution (before gearbox)
//   - Gear ratio ≈ 1:64
//   - So 8 × 64 = 512... but actual measured = 4096 half-steps/rev
//   - Each half-step = 360° / 4096 ≈ 0.088°
// ═══════════════════════════════════════════════════════════════
void stepper_step(void)
{
  // Write the current step phase to all 4 coil pins at once.
  // step_sequence[step_index] is one row: {IN1, IN2, IN3, IN4}

  HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin,
    step_sequence[step_index][0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  // IN1: if sequence value is 1 → HIGH (coil A energized)
  //      if sequence value is 0 → LOW  (coil A off)

  HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin,
    step_sequence[step_index][1] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  // IN2: controls coil B

  HAL_GPIO_WritePin(IN3_GPIO_Port, IN3_Pin,
    step_sequence[step_index][2] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  // IN3: controls coil C

  HAL_GPIO_WritePin(IN4_GPIO_Port, IN4_Pin,
    step_sequence[step_index][3] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  // IN4: controls coil D

  step_index = (step_index + 1) % 8;
  // Advance to next phase in the 8-step table.
  // Modulo 8 wraps: after index 7, goes back to 0.
  // To REVERSE the belt, change this to:
  //   step_index = (step_index + 7) % 8;
  // (subtracting 1 in modular arithmetic = adding 7 mod 8)

  HAL_Delay(STEP_DELAY_MS);
  // Wait between steps.
  // Too fast → motor skips steps and loses position / stalls.
  // 28BYJ-48 typical minimum: 2–3 ms at light load.
  // Increase this value if motor vibrates or skips.
}


// ═══════════════════════════════════════════════════════════════
// stepper_stop()
// ---------------------------------------------------------------
// De-energizes all 4 coils by setting IN1–IN4 all LOW.
// Call this when the belt needs to pause during sorting.
// ---------------------------------------------------------------
// WARNING: When all coils are off, the motor has NO holding
// torque. The belt may drift slightly if on a slope.
// If holding position matters, keep one phase energized instead
// (remove this function and leave last phase active).
// ═══════════════════════════════════════════════════════════════
void stepper_stop(void)
{
  HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(IN3_GPIO_Port, IN3_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(IN4_GPIO_Port, IN4_Pin, GPIO_PIN_RESET);
  // All coil pins LOW → no magnetic field → motor free to coast.
  // ULN2003 LEDs on the driver board will all go off.
}


// ═══════════════════════════════════════════════════════════════
// HAL_TIM_IC_CaptureCallback()
// ---------------------------------------------------------------
// Called automatically by HAL from the TIM2 IRQ handler
// each time TIM2_CH2 (PA1) detects the configured edge.
// Captures timer count on rising AND falling edge of Echo pin.
// ═══════════════════════════════════════════════════════════════
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
    // Confirm this is TIM2 Channel 2 (PA1 / Echo pin).
    {
      if (ic_edge == 0)
      {
        // ── First capture: RISING edge ─────────────────────
        // Echo pin just went HIGH — HC-SR04 burst fired.

        ic_val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
        // Reads TIM2->CCR2 — the exact timer count when the
        // rising edge was detected in hardware (no software lag).

        ic_edge = 1;
        // Next interrupt should be the falling edge.

        __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_2,
                                       TIM_INPUTCHANNELPOLARITY_FALLING);
        // Reconfigure CH2 to capture on FALLING edge now.
        // CCER: CC2P = 1 → captures HIGH→LOW transition.
      }
      else
      {
        // ── Second capture: FALLING edge ───────────────────
        // Echo pin just went LOW — burst has returned to sensor.

        ic_val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
        // Reads TIM2->CCR2 at the falling edge moment.
        // (ic_val2 - ic_val1) gives echo pulse width in µs.

        ic_done = 1;
        // Signal main loop: measurement ready to process.

        ic_edge = 0;
        // Reset for next measurement cycle.
      }
    }
  }
}


// ═══════════════════════════════════════════════════════════════
// delay_us()
// ---------------------------------------------------------------
// Microsecond-accurate busy-wait using DWT cycle counter.
// Required for TRIG pulse (10 µs) — HAL_Delay is ms only.
// DWT->CYCCNT must be enabled in USER CODE BEGIN 2 first.
// ═══════════════════════════════════════════════════════════════
void delay_us(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  // Read current CPU cycle count at entry.

  uint32_t cycles_to_wait = us * (SystemCoreClock / 1000000UL);
  // Convert microseconds → CPU cycles.
  // At 72 MHz: 1 µs = 72 cycles.
  // delay_us(10) → spin for 720 cycles → exactly 10 µs.

  while ((DWT->CYCCNT - start) < cycles_to_wait);
  // Unsigned subtraction handles counter overflow correctly.
  // Spin until enough cycles have passed.
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
