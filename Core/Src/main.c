/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
//joint1->huart2
//joint2->huart4
//joint3->huart7
//joint4->huart8
#include "joint.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct {
    int16_t SetAngle1;         // 消息数据内容
    int16_t SetAngle2;        // 消息长度
	int16_t SetAngle3; 
} Joint_Message_t;
//typedef struct {
    int16_t Real_Angle1;         // 消息数据内容
    int16_t Real_Angle2;        // 消息长度
	int16_t Real_Angle3; 
//} Joint_Real_Angle_t;
//extern uint8_t joint1_RxPacket[10];

//单片机→驱动器，指令报文格式
////使能驱动器
//uint8_t Start1[11] = {0x53,0x09,0x01,0x02,0x40,0x60,0x00,0x06,0x00,0x2C,0x45};
//uint8_t Start2[11] = {0x53,0x09,0x01,0x02,0x40,0x60,0x00,0x0F,0x00,0x25,0x45};
//电机驱动指令
//Telegram[7]为期望角度低八位
//Telegram[8]为期望角度高八位
//Telegram[9],Telegram[10]与设定速度正负有关
//Telegram[12]为CRC8校验和
//uint8_t Telegram1[13] = {0x53,0x0B,0x01,0x02,0x7A,0x60,0x00,0x00,0x00,0x00,0x00,0x00,0x45};
//uint8_t Telegram2[13] = {0x53,0x0B,0x01,0x02,0x7A,0x60,0x00,0x00,0x00,0x00,0x00,0x00,0x45};
//uint8_t Telegram3[13] = {0x53,0x0B,0x01,0x02,0x7A,0x60,0x00,0x00,0x00,0x00,0x00,0x00,0x45};
//uint8_t Telegram4[13] = {0x53,0x0B,0x01,0x02,0x7A,0x60,0x00,0x00,0x00,0x00,0x00,0x00,0x45};
//uint8_t Controlword1[11] = {0x53,0x09,0x01,0x02,0x40,0x60,0x00,0x0F,0x00,0x25,0x45};
//uint8_t Controlword2[11] = {0x53,0x09,0x01,0x02,0x40,0x60,0x00,0x7F,0x00,0x55,0x45};
//uint8_t Position_actual_value[9] = {0x53,0x07,0x01,0x01,0x64,0x60,0x00,0x56,0x45};
#define RX_BUFFER_SIZE 128
uint8_t rx_buffer1[RX_BUFFER_SIZE];
uint16_t length;
Joint_Message_t msg = {0};
Joint_Message_t target_msg = {0};
//Joint_Real_Angle_t Real_Angle;
uint8_t joint1_RxPacket[13];
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int fputc(int ch,FILE *f)
{
	HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xffff);
	return ch;
}
int is_in(char *wenben, char *search_word)
{
    int i = 0, j = 0, flag = 0;
    while (i < strlen(wenben) && j < strlen(search_word))
    {
        if (wenben[i] == search_word[j])
        { //如果字符相同则两个字符都增加
            i++;
            j++;
        }
        else
        {
            i = i - j + 1; //主串字符回到比较最开始比较的后一个字符
            j = 0;         //字串字符重新开始
        }
        if (j == strlen(search_word))
        {             //如果匹配成功
            flag = 1; //字串出现
            break;
        }
    }
    return flag;
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(huart);
  /* NOTE: This function should not be modified, when the callback is needed,
           the HAL_UART_RxCpltCallback could be implemented in the user file
   */
if(huart == &huart1) {
    // 1. 获取接收长度并确保安全
    length = huart->RxXferSize - huart->hdmarx->Instance->NDTR;
    if (length >= RX_BUFFER_SIZE) length = RX_BUFFER_SIZE - 1;

    char char_string[RX_BUFFER_SIZE];
    memcpy(char_string, rx_buffer1, length);
    char_string[length] = '\0'; 
//printf("Raw Data: [%s], Length: %d\n", char_string, length);
    // 定义用于解析的中转变量（放在外面，不要在if里重定义）
    int i_num1, i_num2, i_num3;
    float f_num1, f_num2, f_num3;

    // --- 协议解析开始 ---

    // 2. 解析 T 协议 (Target Angle)
    // 注意：格式字符串去掉了末尾可能干扰的 N*，只要匹配到3个数字就认为成功
    if(sscanf(char_string, "T,%d,N,%d,N,%d", &i_num1, &i_num2, &i_num3) == 3) {
        target_msg.SetAngle1 = (int16_t)i_num1;
        target_msg.SetAngle2 = (int16_t)i_num2;
        target_msg.SetAngle3 = (int16_t)i_num3;  

        printf("T指令解析成功: %d, %d, %d\n", 
                target_msg.SetAngle1, target_msg.SetAngle2, target_msg.SetAngle3);

        joint_target(1, target_msg.SetAngle1);
        joint_target(2, target_msg.SetAngle2);
        joint_target(3, target_msg.SetAngle3);
    }
    // 3. 解析 M 协议 (Move Angle)
    else if(sscanf(char_string, "M,%f,N,%f,N,%f", &f_num1, &f_num2, &f_num3) == 3) {
        msg.SetAngle1 = (int16_t)f_num1;
        msg.SetAngle2 = (int16_t)f_num2;
        msg.SetAngle3 = (int16_t)f_num3;  

        printf("M指令解析成功: %d, %d, %d\n", msg.SetAngle1, msg.SetAngle2, msg.SetAngle3);

        joint_move(1, msg.SetAngle1);
        joint_move(2, msg.SetAngle2);
        joint_move(3, msg.SetAngle3);
    }
    // 4. 其他情况或非法格式
    else {
        printf("UART1数据未知或格式错误: %s\n", char_string);
    }

    // 5. 如果你用的是循环 DMA，可能不需要重启；
    // 如果是一次性 DMA，请在这里取消注释：
     HAL_UART_Receive_DMA(&huart1, rx_buffer1, RX_BUFFER_SIZE);
}
	if(huart == &huart2){
				uint16_t raw_value = (joint1_RxPacket[8] << 8) | joint1_RxPacket[7];
				Real_Angle1 = (int16_t)raw_value;
				Real_Angle1 = Real_Angle1;
	}
	if(huart == &huart4){

				Real_Angle2 = (joint1_RxPacket[8] << 8) | joint1_RxPacket[7];
				Real_Angle2 <<= 8;
				Real_Angle2 |= joint1_RxPacket[7];
				Real_Angle2 = Real_Angle2;
	}
	if(huart == &huart7){

				Real_Angle3 = joint1_RxPacket[8];
				Real_Angle3 <<= 8;
				Real_Angle3 |= joint1_RxPacket[7];
				Real_Angle3 = Real_Angle3;
	}
	if(huart == &huart8){
		if(joint1_RxPacket[joint1_RxPacket[1]+2]==0x45){
			if(joint1_RxPacket[0]==0x53){
//				Real_Angle.Real_Angle4 = joint1_RxPacket[6];
//				Real_Angle.Real_Angle4 <<= 8;
//				Real_Angle.Real_Angle4 |= joint1_RxPacket[5];
//				Real_Angle.Real_Angle4 = Real_Angle.Real_Angle4*360/4096.0;
			}
		}
	}
}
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
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_UART4_Init();
  MX_UART7_Init();
  MX_USART2_UART_Init();
  MX_UART8_Init();
  /* USER CODE BEGIN 2 */
  __HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);
  __HAL_UART_ENABLE_IT(&huart2,UART_IT_IDLE);
  __HAL_UART_ENABLE_IT(&huart4,UART_IT_IDLE);
  __HAL_UART_ENABLE_IT(&huart7,UART_IT_IDLE);
  HAL_UART_Receive_DMA(&huart1,rx_buffer1,sizeof(rx_buffer1)-1);
  HAL_Delay(30);
  joint_init(1);
  HAL_Delay(30);
  joint_init(2);
  HAL_Delay(30);
  joint_init(3);
  HAL_Delay(30);
  joint_move(1,5);
//	  HAL_Delay(30);
//				joint_move(2,5);
//				  HAL_Delay(30);
//				joint_move(3,5);
//				  HAL_Delay(30);
  joint_homing(1);
  joint_homing(2);
  joint_homing(3);
//  HAL_Delay(5000);
//  joint_target(1,3000);
 
//  joint_init(4);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	 joint_position_search(1);
	 HAL_Delay(30);
	 joint_position_search(2);
	 HAL_Delay(30);
	 joint_position_search(3);
	 HAL_Delay(30);
//	  printf("关节号1：%f关节号2：%f关节号3：%f\r\n",Real_Angle1*1.0,Real_Angle2*1.0,Real_Angle3*1.0);
	  
	  printf("DATA:%d，%d，%d\r\n",Real_Angle1,Real_Angle2,Real_Angle3);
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */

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
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
