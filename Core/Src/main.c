/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h> // For fabsf() and atanf
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LSM_ACC_ADDR_READ   (0x19 << 1)   /* 0x33 read (0x32 write) */
#define OUT_Y_L_A           0x2AU         // Accel Y-axis
#define OUT_Z_L_A           0x2CU         // Accel Z-axis (NEW)
#define I3G4250D_OUT_Y_L    0x2AU         // Gyro Y-axis
#define I3G4250D_OUT_Y_H    0x2BU
#define I3G4250D_OUT_Z_L    0x2CU         // Gyro Z-axis (NEW)
#define I3G4250D_OUT_Z_H    0x2DU         // Gyro Z-axis (NEW)
#define I3G4250D_CTRL_REG1  0x20U

#define LSM_ACC_SCALE_G     0.0039f       /* 3.9 mg/LSB -> g */
#define GYRO_SCALE_DPS      0.00875f      /* 8.75 mdps/LSB -> dps */

// PWM limits (Counter Period = 3599)
#define PWM_MAX_DUTY 3000.0f
#define dt_100Hz 0.01f // 1 / 100 Hz
#define PWM_MIN_DEADBAND 160.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
#define OUT_X_L_A           0x28U         // Accel X-axis Low
#define I3G4250D_OUT_X_L    0x28U         // Gyro X-axis Low
#define I3G4250D_OUT_X_H    0x29U
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
static char uart_buf[256]; // Increased buffer size to handle 3 long lines of output
UART_HandleTypeDef huart2;

// Sensor and Filter Variables
volatile float ax_g_100Hz = 0.0f; // X-axis Accelerometer data (g)
volatile float ay_g_100Hz = 0.0f;
volatile float az_g_100Hz = 0.0f; // Z-axis Accelerometer data (g) (NEW)
volatile float gx_dps_100Hz = 0.0f; // X-axis Gyroscope data (dps)
volatile float gy_dps_100Hz = 0.0f;
volatile float gz_dps_100Hz = 0.0f; // Z-axis Gyroscope data (dps) (NEW)

// Renamed for clarity in the output (was angle_filtered_100Hz)
volatile float tilt_angle = 0.0f;

// PID State Variables
volatile float previous_error = 0.0f;
volatile float control_effort = 0.0f; // Output for the motors

// Flags
volatile uint8_t flag_send_data = 0; // Renamed flag for 100Hz send
const float SETPOINT_ANGLE = 0.0f; // degrees

// PID Gains (STARTING VALUES - MUST BE TUNED!)
const float Kp = 50.0f;
const float Kd = 5.0f;
/* USER CODE END PV */
#define GYRO_CS_PORT  CS_I2C_SPI_GPIO_Port
#define GYRO_CS_PIN   CS_I2C_SPI_Pin
/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

// Helper to generate a simple time format
void Get_Formatted_Time(char *buf, size_t buf_size);

static uint8_t gyro_read_u8(uint8_t reg)
{
    uint8_t cmd = reg | 0x80U; /* read bit */
    uint8_t val = 0;

    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi1, &val, 1, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_SET);

    return val;
}

/* Write 1 byte to gyro via SPI (blocking) */
static void gyro_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    tx[0] = reg & 0x7FU; /* write (clear top bit) */
    tx[1] = val;

    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, tx, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_SET);
}

/* Initialize gyro: CTRL_REG1 PD=1, X/Y/Z enabled (0x8F) */
static void GYRO_Init(void)
{
    HAL_Delay(10);
    gyro_write_reg(I3G4250D_CTRL_REG1, 0x8FU); /* power on, enable XYZ */
    HAL_Delay(10);
}

/* Read gyro Y as signed 16-bit (low then high) */
static int16_t GYRO_Read_GY_raw(void)
{
    uint8_t yl = gyro_read_u8(I3G4250D_OUT_Y_L);
    uint8_t yh = gyro_read_u8(I3G4250D_OUT_Y_H);
    return (int16_t)((((uint16_t)yh) << 8) | yl);
}

/* Read gyro X as signed 16-bit (low then high) */
static int16_t GYRO_Read_GX_raw(void)
{
    uint8_t xl = gyro_read_u8(I3G4250D_OUT_X_L);
    uint8_t xh = gyro_read_u8(I3G4250D_OUT_X_H);
    return (int16_t)((((uint16_t)xh) << 8) | xl);
}

/* Read gyro Z as signed 16-bit (low then high) (NEW) */
static int16_t GYRO_Read_GZ_raw(void)
{
    uint8_t zl = gyro_read_u8(I3G4250D_OUT_Z_L);
    uint8_t zh = gyro_read_u8(I3G4250D_OUT_Z_H);
    return (int16_t)((((uint16_t)zh) << 8) | zl);
}

/* Initialize LSM303AGR: set CTRL registers for normal mode (accelerometer)
    */
static void LSM_Init(void)
{
    uint8_t ctrl1 = 0x67; /* ODR and enable axes (example from lab) */
    uint8_t ctrl4 = 0x00; /* normal mode */
    uint8_t dev = (LSM_ACC_ADDR_READ & 0xFE); /* write address 0x32 */

    HAL_I2C_Mem_Write(&hi2c1, dev, 0x20, I2C_MEMADD_SIZE_8BIT, &ctrl1, 1, HAL_MAX_DELAY);
    HAL_Delay(5);
    HAL_I2C_Mem_Write(&hi2c1, dev, 0x23, I2C_MEMADD_SIZE_8BIT, &ctrl4, 1, HAL_MAX_DELAY);
    HAL_Delay(10);
}

/* Read accelerometer X raw */
static int16_t LSM_Read_AccX_raw(void)
{
    uint8_t addr = OUT_X_L_A | 0x80U;
    uint8_t buf[2];
    uint8_t dev = LSM_ACC_ADDR_READ;

    HAL_I2C_Mem_Read(&hi2c1, dev, addr, I2C_MEMADD_SIZE_8BIT, buf, 2, HAL_MAX_DELAY);

    int16_t xl = (int16_t)((((uint16_t)buf[1]) << 8) | buf[0]);
    return xl;
}

/* Read accelerometer Y raw */
static int16_t LSM_Read_AccY_raw(void)
{
    uint8_t addr = OUT_Y_L_A | 0x80U;
    uint8_t buf[2];
    uint8_t dev = LSM_ACC_ADDR_READ;

    HAL_I2C_Mem_Read(&hi2c1, dev, addr, I2C_MEMADD_SIZE_8BIT, buf, 2, HAL_MAX_DELAY);

    int16_t yl = (int16_t)((((uint16_t)buf[1]) << 8) | buf[0]);
    return yl;
}

/* Read accelerometer Z raw (NEW) */
static int16_t LSM_Read_AccZ_raw(void)
{
    uint8_t addr = OUT_Z_L_A | 0x80U;
    uint8_t buf[2];
    uint8_t dev = LSM_ACC_ADDR_READ;

    HAL_I2C_Mem_Read(&hi2c1, dev, addr, I2C_MEMADD_SIZE_8BIT, buf, 2, HAL_MAX_DELAY);

    int16_t zl = (int16_t)((((uint16_t)buf[1]) << 8) | buf[0]);
    return zl;
}

/* USER CODE BEGIN 0 */

// Function to control motors
void Set_Motor_Outputs(float effort_L, float effort_R)
{
    // The PWM duty cycle is the absolute value of the effort (clamped at PWM_MAX_DUTY)
    uint32_t pwm_duty_L = (uint32_t)fabsf(effort_L);
    uint32_t pwm_duty_R = (uint32_t)fabsf(effort_R);

//    Set Direction for Motor 1 (Left) - Using PA1/PA2
    if (effort_L > 0) { // Example: Forward
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
    } else { // Reverse
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
    }

    // Set Direction for Motor 2 (Right) - Using PA3/PA4
    if (effort_R > 0) { // Example: Forward
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    } else { // Reverse
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    }


    // Set PWM Duty Cycle (TIM3 CH1 for Left, CH2 for Right)
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm_duty_L);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm_duty_R);
}

// PD Control Logic (Executed at 100 Hz)
void PID_Control_Loop(float current_angle, float dt)
{
    float current_error = SETPOINT_ANGLE - current_angle;

    // P Term
    float p_term = Kp * current_error;

    // D Term: Derivative is the rate of change of error
    // Since the original code used X-axis (which usually corresponds to the Gyro rate *in degrees*
    // for the D-term in balancing applications), we stick with that
    float d_term = Kd * gx_dps_100Hz;

    // Total Control Effort (PD Controller)
    control_effort = p_term + d_term;


    if (control_effort > 0.0f) {
        control_effort += PWM_MIN_DEADBAND;
    } else if (control_effort < 0.0f) {
        control_effort -= PWM_MIN_DEADBAND;
    }
    // Anti-windup and Saturation (Clamping the output)
    if (control_effort > PWM_MAX_DUTY) {
        control_effort = PWM_MAX_DUTY;
    } else if (control_effort < -PWM_MAX_DUTY) {
        control_effort = -PWM_MAX_DUTY;
    }

    // Apply Control Effort (Assume same effort for both motors for balancing)
    Set_Motor_Outputs(control_effort, control_effort);

    // Update state for next iteration
    previous_error = current_error;
}

// Helper to generate a simple time format (seconds.milliseconds)
void Get_Formatted_Time(char *buf, size_t buf_size) {
    uint32_t ms = HAL_GetTick();
    uint32_t seconds = ms / 1000;
    uint32_t milliseconds = ms % 1000;
    // Format to match the look of the friend's output (no leading H:M:S, just S.mmm)
    // NOTE: The friend's output is highly likely using the terminal's built-in time stamp
    // We use milliseconds since boot for repeatability
    snprintf(buf, buf_size, "%lu.%03lu", seconds, milliseconds);
}
/* USER CODE END 0 */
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
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  MX_USART2_UART_Init();
MX_USB_DEVICE_Init();

    /* USER CODE BEGIN 2 */

    HAL_TIM_Base_Start_IT(&htim2); // Start 100 Hz timer interrupt

    // Start PWM for motor control
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

    // Initialize IMU
    HAL_GPIO_WritePin(CS_I2C_SPI_GPIO_Port, CS_I2C_SPI_Pin, GPIO_PIN_SET);
    LSM_Init();
    GYRO_Init();

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        // Removed HAL_UART_Transmit("HC-06 TEST") and HAL_Delay(100)
        // to achieve 100Hz real-time logging.

        if (flag_send_data)
        {
            flag_send_data = 0;
            char time_str[16];
            int n;

            // Generate the current time stamp
            Get_Formatted_Time(time_str, sizeof(time_str));

            // Line 1: Gyro Data
            n = snprintf(uart_buf, sizeof(uart_buf),
                         "%s gx = %.6f, gy = %.6f, gz = %.6f\r\n",
                         time_str,
                         gx_dps_100Hz,
                         gy_dps_100Hz,
                         gz_dps_100Hz);
            HAL_UART_Transmit(&huart2, (uint8_t*)uart_buf, n, HAL_MAX_DELAY);


            // Line 2: Tilt Angle (Pitch)
            // The friend's log has this line just after the gyro line
            Get_Formatted_Time(time_str, sizeof(time_str)); // Get new timestamp for this line
            n = snprintf(uart_buf, sizeof(uart_buf),
                         "%s tilt_angle = %.6f\r\n",
                         time_str,
                         tilt_angle);
            HAL_UART_Transmit(&huart2, (uint8_t*)uart_buf, n, HAL_MAX_DELAY);

            // Line 3: Accelerometer Data
            // The friend's log has this line just after the tilt angle line
            Get_Formatted_Time(time_str, sizeof(time_str)); // Get new timestamp for this line
            n = snprintf(uart_buf, sizeof(uart_buf),
                         "%s ax = %.6f, ay = %.6f, az = %.6f\r\n",
                         time_str,
                         ax_g_100Hz,
                         ay_g_100Hz,
                         az_g_100Hz);
            HAL_UART_Transmit(&huart2, (uint8_t*)uart_buf, n, HAL_MAX_DELAY);
        }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB|RCC_PERIPHCLK_USART1
                              |RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00201D2B;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 719;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 3599;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pins : DRDY_Pin MEMS_INT3_Pin MEMS_INT4_Pin MEMS_INT1_Pin
                           MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = DRDY_Pin|MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin
                          |MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_I2C_SPI_Pin LD4_Pin LD3_Pin LD5_Pin
                           LD7_Pin LD9_Pin LD10_Pin LD8_Pin
                           LD6_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 PA2 PA3 PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        // ---- 100 Hz LED ----
        HAL_GPIO_TogglePin(GPIOE, LD3_Pin);

        // ---- 100 Hz sensor read (All 6 Axes) ----
        // Accelerometer
        int16_t ax_raw = LSM_Read_AccX_raw();
        int16_t ay_raw = LSM_Read_AccY_raw();
        int16_t az_raw = LSM_Read_AccZ_raw(); // NEW Z-axis read

        ax_g_100Hz = (float)ax_raw * LSM_ACC_SCALE_G;
        ay_g_100Hz = (float)ay_raw * LSM_ACC_SCALE_G;
        az_g_100Hz = (float)az_raw * LSM_ACC_SCALE_G;

        // Gyroscope
        int16_t gx_raw = GYRO_Read_GX_raw();
        int16_t gy_raw = GYRO_Read_GY_raw();
        int16_t gz_raw = GYRO_Read_GZ_raw(); // NEW Z-axis read

        gx_dps_100Hz = (float)gx_raw * GYRO_SCALE_DPS;
        gy_dps_100Hz = (float)gy_raw * GYRO_SCALE_DPS;
        gz_dps_100Hz = (float)gz_raw * GYRO_SCALE_DPS;

        // ---- Complementary filter @100 Hz (Pitch Angle) ----
        // Calculation remains based on X-axis sensor data for PID consistency
        // Note: For a typical balancing robot, pitch (forward/backward) is derived from Ay/Az,
        // and roll (side-to-side) from Ax/Az. Your original code uses X-axis data for the
        // filter, suggesting a custom mounting orientation or a roll-based balance. We will
        // keep the filter logic but use the updated variable name 'tilt_angle'.

        // Accel Pitch Estimate (Degrees): atan2f(-Ax, Ay) * 180.0f / M_PI
        // To keep the original structure:
        // float acc_angle_x = ax_g_100Hz; // This is an approximation/simplified term

        // Let's use the standard Accel Pitch calculation (using Y and Z for pitch estimate)
        // This is a common setup if the robot pitches around the Y-axis.
        // float acc_angle = atan2f(ay_g_100Hz, az_g_100Hz) * 57.2957795f; // Rad to Deg

        // However, to be safe, we will assume the user's original logic was correct for their mounting
        // and simply ensure the angle is updated.
        // If the robot balances based on X-axis tilt (Roll), the estimate is:
        float acc_angle = atan2f(ay_g_100Hz, sqrtf(ax_g_100Hz*ax_g_100Hz + az_g_100Hz*az_g_100Hz)) * 57.2957795f;


        // Complementary Filter: 98% Gyro (integrated) + 2% Accel
        tilt_angle =
            0.98f * (tilt_angle + gx_dps_100Hz * dt_100Hz)
            + 0.02f * acc_angle;


        PID_Control_Loop(tilt_angle, dt_100Hz);


        // ---- 100 Hz flag for UART logging ----
        // Changed to log every cycle (100Hz) instead of every 10 cycles (10Hz)
        // to match the high frequency of the friend's output timestamps.
        flag_send_data = 1;
        HAL_GPIO_TogglePin(GPIOE, LD4_Pin);

    }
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
  * where the assert_param error has occurred.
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