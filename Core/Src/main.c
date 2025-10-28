/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - LSM accel (I2C1) + I3G4250D gyro (SPI1)
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdio.h>
#include <string.h>

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define LSM_ACC_ADDR_READ   (0x33)   /* 0x33 read (0x32 write) */
#define OUT_X_L_A           0x28U

#define I3G4250D_OUT_TEMP   0x26U
#define I3G4250D_OUT_X_L    0x28U
#define I3G4250D_OUT_X_H    0x29U
#define I3G4250D_CTRL_REG1  0x20U

#define LSM_ACC_SCALE_G     0.0039f   /* 3.9 mg/LSB -> g */
#define GYRO_SCALE_DPS      0.00875f  /* 8.75 mdps/LSB -> dps */

/* CS for gyro (adjust if CubeMX defined differently) */
#define GYRO_CS_PORT  CS_I2C_SPI_GPIO_Port  /* CubeMX usually generates this macro */
#define GYRO_CS_PIN   CS_I2C_SPI_Pin

/* Private macro -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
static char uart_buf[128];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);

/* Helper prototypes */
static void LSM_Init(void);
static int16_t LSM_Read_AccX_raw(void);
static void GYRO_Init(void);
static int16_t GYRO_Read_GX_raw(void);
static uint8_t gyro_read_u8(uint8_t reg);
static void gyro_write_reg(uint8_t reg, uint8_t val);

/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Read 1 byte from gyro via SPI (blocking) */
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

/* Initialize gyro: CTRL_REG1 PD=1, X/Y/Z enabled (0x0F) */
static void GYRO_Init(void)
{
    HAL_Delay(10);
    gyro_write_reg(I3G4250D_CTRL_REG1, 0x0FU); /* power on, enable XYZ */
    HAL_Delay(10);
}

/* Read gyro X as signed 16-bit (low then high) */
static int16_t GYRO_Read_GX_raw(void)
{
    uint8_t xl = gyro_read_u8(I3G4250D_OUT_X_L);
    uint8_t xh = gyro_read_u8(I3G4250D_OUT_X_H);
    return (int16_t)((((uint16_t)xh) << 8) | xl);
}

/* Initialize LSM303AGR: set CTRL registers for normal mode (accelerometer)
   For this minimal init we write CTRL_REG1_A=0x63, CTRL_REG4_A=0x00 as lab recommends.
   CTRL_REG1_A address = 0x20, CTRL_REG4_A = 0x23 (same as lab doc) */
static void LSM_Init(void)
{
    uint8_t ctrl1 = 0x63; /* ODR and enable axes (example from lab) */
    uint8_t ctrl4 = 0x00; /* normal mode */
    uint8_t dev = (LSM_ACC_ADDR_READ & 0xFE); /* write address 0x32 */

    HAL_I2C_Mem_Write(&hi2c1, dev, 0x20, I2C_MEMADD_SIZE_8BIT, &ctrl1, 1, HAL_MAX_DELAY);
    HAL_Delay(5);
    HAL_I2C_Mem_Write(&hi2c1, dev, 0x23, I2C_MEMADD_SIZE_8BIT, &ctrl4, 1, HAL_MAX_DELAY);
    HAL_Delay(10);
}

/* Read accelerometer X raw (16-bit little endian) using multi-byte read (auto-increment) */
static int16_t LSM_Read_AccX_raw(void)
{
    uint8_t addr = OUT_X_L_A | 0x80U; /* set MSB for auto-increment in LSM devices */
    uint8_t buf[6];
    uint8_t dev = LSM_ACC_ADDR_READ; /* 7-bit shifted address for HAL I2C Mem functions: HAL expects 8-bit addr; in HAL we pass the 8-bit address (as used earlier) */
    /* Actually HAL_I2C_Mem_Read expects the device address in 7-bit <<1 form (so 0x33 is OK) */
    HAL_I2C_Mem_Read(&hi2c1, dev, addr, I2C_MEMADD_SIZE_8BIT, buf, 6, HAL_MAX_DELAY);
    int16_t xl = (int16_t)((((uint16_t)buf[1]) << 8) | buf[0]);
    /* We only return X; but we read all 3 axes at once for bus efficiency */
    return xl;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();

  /* Ensure CS idle High */
  HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_SET);

  /* Initialize sensors */
  LSM_Init();
  GYRO_Init();

  /* Optional: print header */
  int hn = snprintf(uart_buf, sizeof(uart_buf), "ACC_X(g), GYRO_X(dps)\r\n");
  if (hn > 0) HAL_UART_Transmit(&huart1, (uint8_t*)uart_buf, (uint16_t)hn, HAL_MAX_DELAY);

  /* Infinite loop */
  while (1)
  {
    /* Read accel X raw */
    int16_t ax_raw = LSM_Read_AccX_raw();
    float ax_g = (float)ax_raw * LSM_ACC_SCALE_G;

    /* Read gyro X raw */
    int16_t gx_raw = GYRO_Read_GX_raw();
    float gx_dps = (float)gx_raw * GYRO_SCALE_DPS;

    /* Print with 2 decimal places */
    int n = snprintf(uart_buf, sizeof(uart_buf), "%.2f, %.2f\r\n", ax_g, gx_dps);
    if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t*)uart_buf, (uint16_t)n, HAL_MAX_DELAY);

    HAL_Delay(100);
  }
}

/* System Clock Configuration
   NOTE: You may want to keep the CubeMX-generated SystemClock_Config from your project.
   Below is a simple placeholder that is likely OK for the default CubeMX clock.
   If you have a CubeMX-generated version already, keep that instead.
*/
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /* Configure the main internal regulator output voltage */
  __HAL_RCC_PWR_CLK_ENABLE();

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) { Error_Handler(); }
}

/* Peripheral init functions.
   IMPORTANT:
   - If you generated MX_*_Init() via CubeMX in your project, keep those generated functions.
   - Below are simple implementations; replace them with your CubeMX versions if present.
*/

static void MX_I2C1_Init(void)
{
  /* Configure I2C1 on PB6/PB7 - AF4 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00201D2B; /* example timing - adjust with CubeMX if needed */
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) { Error_Handler(); }
  HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE);
  HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0);
}

static void MX_SPI1_Init(void)
{
  /* SPI1 - master, 8-bit frames */
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT; /* critical: must be 8-bit for sensor */
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK) { Error_Handler(); }
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK) { Error_Handler(); }
}

/**
  * @brief GPIO Initialization Function
  * Note: make sure the CS pin (PE3) and I2C pins are configured in CubeMX exactly as PB6/PB7 AF4.
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* Configure CS pin (PE3) as push-pull output */
  HAL_GPIO_WritePin(GPIOE, GYRO_CS_PIN, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = GYRO_CS_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GYRO_CS_PORT, &GPIO_InitStruct);

  /* I2C1 pins PB6/PB7 are configured via CubeMX AF; if not, configure alternate function here:
     (This code assumes CubeMX already did AF for PB6/PB7). */
}

/* Error handler */
void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* Optional: report assert to UART */
}
#endif
