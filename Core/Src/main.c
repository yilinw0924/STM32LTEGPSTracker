/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (patched, safer UART/USB/SMS flow)
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"
#include "adc.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "a7670c.h"
#include "usbd_cdc_if.h"
#include "buzzer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ----- EEPROM/Flash emulation ----- */
#define EEPROM_MAGIC_ADDR_OFFSET 0U     // we store at start of a chosen flash page
#define EEPROM_MAGIC_VAL 0xAB

#define FLASH_STORAGE_PAGE_ADDRESS ((uint32_t)0x0800F800UL)  // adjust if necessary
#define FLASH_STORAGE_WORDS 256  // enough space

#define USB_TX_TIMEOUT_MS  300   // timeout for trying to send debug via USB
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint16_t timer_cnt = 0;

volatile uint8_t pulse_started = 0;
volatile uint32_t pulse_start_time = 0;
volatile uint32_t pulse_width_ms = 0;
uint8_t net_irq_flag  = 0;
uint8_t wire_cut_flag = 0;

volatile uint8_t ringbuf[RINGBUF_SIZE];
volatile uint16_t rb_head = 0;
volatile uint16_t rb_tail = 0;
uint8_t rx_byte;

char admin_num_list[ADMIN_MAX_COUNT][ADMIN_MAX_LEN] = {};

uint8_t admin_count = 0;

uint8_t buzzer_started = 0;

extern double lat;
extern double lon;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* Helpers */

static void Load_Admin_Number_From_Flash(void);
void Save_Admin_Number_To_Flash(void);

void set_module_sleep(uint8_t sleep);
void enter_deep_sleep(void);//enter module deep sleep

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CONFIG: set the DTR/sleep pin polarity here */
#define MODULE_WAKE_LEVEL GPIO_PIN_RESET
#define MODULE_SLEEP_LEVEL GPIO_PIN_SET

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
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  //MX_USB_DEVICE_Init();
  MX_TIM3_Init();
	MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
	buzzer_init();
	rb_head = 0;
	rb_tail =0;
	Load_Admin_Number_From_Flash();
	HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
  // start timer for periodic tasks if used
  HAL_TIM_Base_Start_IT(&htim2);

  // start UART RX interrupt loop
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

	HAL_Delay(3000); // let board / modem stabilize
	HAL_NVIC_EnableIRQ(EXTI1_IRQn);
	
	while(A7670C_Initialize() < INIT_CMD_NUM);
	
	//gnss_get_fix(&lat, &lon, 60000);
	//sms_send_to("+8615104098090", "Device Started.");
  // Optionally allow modem to sleep depending on your use-case
	enter_deep_sleep();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // Keep module awake if we need to interact periodically.
		if (net_irq_flag)
    {        
        sms_main_process();
				
				net_irq_flag = 0;
    }
		buzzer_task();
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* HAL callback - called from ISR context when a byte arrives */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint16_t next = (uint16_t)(rb_head + 1);
				if (next >= RINGBUF_SIZE) next = 0;

        if (next == rb_tail)
				{
						/* advance tail to make space */
						rb_tail = (uint16_t)(rb_tail + 1);
						if (rb_tail >= RINGBUF_SIZE) rb_tail = 0;
				}
				ringbuf[rb_head] = rx_byte;
				rb_head = next;
        // else: buffer overflow ? byte dropped (safe)

        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance == TIM2)
	{
		if(pulse_started) pulse_start_time++;
		if(++timer_cnt == 500)
		{
			HAL_GPIO_TogglePin(GPIOB, LED_BLUE_Pin);
			timer_cnt = 0;
		}
	}
}

/* External GPIO EXTI callback (user) */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
		if (GPIO_Pin == GPIO_PIN_1)
		{
				wire_cut_flag = 1;
				net_irq_flag = 1;
		}
    else if (GPIO_Pin == GPIO_PIN_15)
    {
        // user handling for pin 15 if needed
				GPIO_PinState level = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15);

				if (level == GPIO_PIN_RESET) 
        {
            // FALLING EDGE: pulse start
            pulse_started = 1;
            pulse_start_time = 0;
        }
        else 
        {
            // RISING EDGE: pulse end
            if (pulse_started)
            {
                
                pulse_width_ms = pulse_start_time;

                // classify SMS pulse
                if (pulse_width_ms > 30)   // SMS is long pulse
                {
                    net_irq_flag = 1;
                }

                pulse_started = 0;
            }
        }
								
    }
}

/* ---------- Threshold storage (Flash emulation) ---------- */
static void Load_Admin_Number_From_Flash(void)
{
    uint8_t magic = *(uint8_t *)(FLASH_STORAGE_PAGE_ADDRESS + EEPROM_MAGIC_ADDR_OFFSET);
	
    if (magic != EEPROM_MAGIC_VAL) {
        admin_count = 0;
        Save_Admin_Number_To_Flash();   // writes empty admin list
        return;
    }

    uint32_t addr = FLASH_STORAGE_PAGE_ADDRESS + 2;

    // read admin_count (halfword)
    admin_count = *(uint16_t *)addr;
    if (admin_count > ADMIN_MAX_COUNT) admin_count = 0;
    addr += 2;

    // read each admin entry
    for (int n = 0; n < admin_count; n++)
    {
        uint8_t *flash_ptr = (uint8_t *)addr;
        for (int i = 0; i < ADMIN_MAX_LEN; i++)
        {
            admin_num_list[n][i] = flash_ptr[i];
            if (flash_ptr[i] == '\0') break;
        }
        addr += ((ADMIN_MAX_LEN + 1) / 2) * 2;
    }
}

void Save_Admin_Number_To_Flash(void)
{
  // Erase page then program. HAL FLASH functions expect 16-bit halfwords for F1.
  HAL_FLASH_Unlock();

  // Erase page
  FLASH_EraseInitTypeDef EraseInitStruct;
  uint32_t PageError = 0;
  EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
  EraseInitStruct.PageAddress = FLASH_STORAGE_PAGE_ADDRESS;
  EraseInitStruct.NbPages = 1;
  HAL_FLASHEx_Erase(&EraseInitStruct, &PageError);

  // write magic byte at offset 0 (we must write halfwords: write 0xAB00)
  // We'll pack as halfwords; we store magic in first byte and keep second unused.
  uint32_t addr = FLASH_STORAGE_PAGE_ADDRESS;

    /* ---- Write MAGIC ---- */
    uint16_t magic_hw = (uint16_t)EEPROM_MAGIC_VAL;
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr, magic_hw);
    addr += 2;

    /* ---- Write admin_count ---- */
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr, admin_count);
    addr += 2;

    /* ---- Write each admin string ---- */
    for (int n = 0; n < admin_count; n++)
    {
        for (int i = 0; i < ADMIN_MAX_LEN; i += 2)
        {
            uint8_t b0 = admin_num_list[n][i];
            uint8_t b1 = (i + 1 < ADMIN_MAX_LEN) ? admin_num_list[n][i+1] : 0xFF;

            uint16_t hw = ((uint16_t)b1 << 8) | b0;

            HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr, hw);
            addr += 2;

            if (b0 == '\0' || b1 == '\0')
                break;
        }

        /* move to next fixed slot */
        addr = FLASH_STORAGE_PAGE_ADDRESS + 4 + (n + 1) * ((ADMIN_MAX_LEN + 1) / 2) * 2;
    }

  HAL_FLASH_Lock();
}

void enter_deep_sleep(void)
{
		if(buzzer_started) {
			buzzer_started = 0;
		}
		else{
			
			HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
			set_module_sleep(1);
				
			HAL_Delay(5000);
		}	
		HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);   // enable EXTI wake
		HAL_GPIO_WritePin(GPIOB, LED_BLUE_Pin, GPIO_PIN_RESET);
    HAL_SuspendTick();                   // stop SysTick
		__HAL_UART_DISABLE_IT(&huart1, UART_IT_RXNE);
		HAL_TIM_Base_Stop_IT(&htim2);
	
    HAL_PWR_EnterSTOPMode(
        PWR_LOWPOWERREGULATOR_ON,
        PWR_STOPENTRY_WFI
    );

    HAL_ResumeTick();
    SystemClock_Config();                // RESTORE PLL
		__HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);
		HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
		HAL_TIM_Base_Start_IT(&htim2);

}

/* set_module_sleep(1) -> assert sleep level; set_module_sleep(0) -> wake */
void set_module_sleep(uint8_t sleep)
{
    if (sleep)
    {
				rb_init();
			  
        HAL_GPIO_WritePin(GPIOB, PWR_CTL_Pin, MODULE_SLEEP_LEVEL);
				pulse_started = 0;
				pulse_start_time = 0;
				net_irq_flag = 0;
    }
    else
    {
        HAL_GPIO_WritePin(GPIOB, PWR_CTL_Pin, MODULE_WAKE_LEVEL);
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

#ifdef  USE_FULL_ASSERT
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
