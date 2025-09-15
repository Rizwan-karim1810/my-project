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
#include <stdlib.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
// Student ID digits (replace with your actual ID)
uint8_t student_id[] = {0, 8, 4, 4, 4};  
uint8_t current_index = 0;
uint8_t button_was_pressed = 0;


/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Lookup table for hex digits (0-F) — common cathode encoding
const uint8_t hex_to_segments[16] = {
    0x3F, // 0 -> a,b,c,d,e,f
    0x06, // 1 -> b,c
    0x5B, // 2 -> a,b,d,e,g
    0x4F, // 3 -> a,b,c,d,g
    0x66, // 4 -> b,c,f,g
    0x6D, // 5 -> a,c,d,f,g
    0x7D, // 6 -> a,c,d,e,f,g
    0x07, // 7 -> a,b,c
    0x7F, // 8 -> all segments
    0x6F, // 9 -> a,b,c,d,f,g
    0x77, // A -> a,b,c,e,f,g
    0x7C, // b -> c,d,e,f,g
    0x39, // C -> a,d,e,f
    0x5E, // d -> b,c,d,e,g
    0x79, // E -> a,d,e,f,g
    0x71  // F -> a,e,f,g
};

////////////////////////////////////////////////////////////
//fOR TASK 3 I'M REASSIGNING THE gpio PINs THESE ARE FOR TASK 1 3 AND 4.
/*void display_number(uint8_t num)
{
    uint8_t segments = hex_to_segments[num & 0x0F];
    segments = ~segments;  // invert bits for common anode

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, (segments & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, (segments & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, (segments & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, (segments & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, (segments & 0x10) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, (segments & 0x20) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, (segments & 0x40) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}*/
// ***************************************************************** I DIDN'T USE THIS ONE FOR TASK4*********************************************************************

void display_number(uint8_t num)
{
    uint8_t segments = hex_to_segments[num & 0x0F];
    segments = ~segments;  // invert bits for common anode

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, (segments & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET); // PB0 instead of PA0
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, (segments & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, (segments & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, (segments & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, (segments & 0x10) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, (segments & 0x20) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, (segments & 0x40) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  * 
  */
 ///////////////////////////////////////////////////////////////////////////
 ///////////Task_1//////////////////////////////////////////////////////////
/*int main(void)
{

  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART1_UART_Init();

  while (1)
  {
      for (uint8_t digit = 0; digit < 16; digit++)
      {
          display_number(digit);    // Show hex digit
          HAL_Delay(2000);          // 2 second delay between digits
      }
  }
}*/
//////////////////////////////////////////////////////////////////////////////
/////////////////Task_2///////////////////////////////////////////////////////
/*int main(void)
{

  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART1_UART_Init();

   while (1)
{
    GPIO_PinState button_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7); // Read button on PA7

    if (button_state == GPIO_PIN_RESET && button_was_pressed == 0)  // Button pressed (assuming active LOW)
    {
        HAL_Delay(50);  // debounce delay

        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7) == GPIO_PIN_RESET)
        {
            current_index++;
            if (current_index >= sizeof(student_id)) current_index = 0;

            display_number(student_id[current_index]);

            button_was_pressed = 1;
        }
    }

    if (button_state == GPIO_PIN_SET)  // Button released
    {
        button_was_pressed = 0;
    }
}



}*/
/////////////////////////////////////////////////////////////////////////////////
/////////////////////////Task4///////////////////////////////////////////////////
/*int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART1_UART_Init();

    srand(HAL_GetTick());  // Seed the random number generator with system tick

    uint8_t button_was_pressed = 0;

    while (1)
    {
        GPIO_PinState button_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7);  // Read button (PA7)

        if (button_state == GPIO_PIN_RESET && button_was_pressed == 0)  // Button pressed (active LOW)
        {
            HAL_Delay(50);  // debounce delay

            if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7) == GPIO_PIN_RESET)
            {
                uint8_t random_num = (rand() % 6) + 1;  // Random number between 1 and 6
                display_number(random_num);              // Display the random number on 7-seg
                button_was_pressed = 1;
            }
        }

        if (button_state == GPIO_PIN_SET)  // Button released
        {
            button_was_pressed = 0;
        }
    }
}*/
///////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////Task3////////////////////////////////////////////////////////////////


/**
  * @brief System Clock Configuration
  * @retval None
  */


/* ------------------ Global Variables ------------------ */
UART_HandleTypeDef huart1;

uint8_t counter = 0;
uint8_t prev_pa0_state = 0;
uint8_t prev_pb5_state = 0;

// const uint8_t hex_to_segments[16] = {
//     0x3F, // 0
//     0x06, // 1
//     0x5B, // 2
//     0x4F, // 3
//     0x66, // 4
//     0x6D, // 5
//     0x7D, // 6
//     0x07, // 7
//     0x7F, // 8
//     0x6F, // 9
//     0x77, // A
//     0x7C, // b
//     0x39, // C
//     0x5E, // d
//     0x79, // E
//     0x71  // F
// };

/* ------------- Function Prototypes ------------------ */
// void SystemClock_Config(void);
// static void MX_GPIO_Init(void);
// static void MX_USART1_UART_Init(void);
// void display_number(uint8_t num);

/* ------------------ Display Function ------------------ */
// void display_number(uint8_t num)
// {
//     uint8_t segments = ~hex_to_segments[num & 0x0F]; // Invert for common-anode

//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, (segments & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET); // A
//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, (segments & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET); // B
//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, (segments & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET); // C
//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, (segments & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET); // D
//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, (segments & 0x10) ? GPIO_PIN_SET : GPIO_PIN_RESET); // E
//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, (segments & 0x20) ? GPIO_PIN_SET : GPIO_PIN_RESET); // F
//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, (segments & 0x40) ? GPIO_PIN_SET : GPIO_PIN_RESET); // G
// }

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART1_UART_Init();

    display_number(counter);

    while (1)
    {
        GPIO_PinState pa0_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
        GPIO_PinState pb5_state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);

        // Increment on PA0 rising edge
        if (pa0_state == GPIO_PIN_SET && prev_pa0_state == GPIO_PIN_RESET)
        {
            counter = (counter + 1) % 16;
            display_number(counter);
        }

        // Decrement on PB5 rising edge
        if (pb5_state == GPIO_PIN_SET && prev_pb5_state == GPIO_PIN_RESET)
        {
            counter = (counter == 0) ? 15 : counter - 1;
            display_number(counter);
        }

        // Save states for edge detection
        prev_pa0_state = pa0_state;
        prev_pb5_state = pb5_state;

        HAL_Delay(50); // Debounce delay
    }
}


void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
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
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
/*static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();

  //Configure GPIO pins PA0 to PA6 for 7-segment display (outputs) 
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                        GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // Configure PA7 as input with pull-up (button input) 
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;  // Enable internal pull-up resistor
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;  // Pull-down for both buttons
  //Initialize 7-segment pins to LOW 
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                            GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_RESET);
}*/

/*static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                          GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                              GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_RESET);
}*/
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* GPIO Ports Clock Enable */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();  // Enable GPIOB clock

    /* Configure GPIO pin PB0 for 7-segment display (output) */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Configure GPIO pins PA1 to PA6 for 7-segment display (outputs) */
    GPIO_InitStruct.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                          GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Configure PA0 as input with pull-down (free pin to avoid floating) */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Configure PA7 as input with pull-up (decrement button input) */
    GPIO_InitStruct.Pin = GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Configure PA8 as input with pull-up (increment button input) */
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Initialize 7-segment pins to LOW */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                              GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_RESET);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
