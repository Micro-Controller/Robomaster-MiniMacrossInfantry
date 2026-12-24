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
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include "crsf.h"
#include "icm20602.h"
#include "bsp_can.h"
#include "ZDT_X42S.h"
#include "servo.h"
#include "aimbot.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct{
    int16_t ch1;
    int16_t ch2;
    int16_t ch3;
    int16_t ch4;
    int16_t ch5;
    bool switch1;
    bool switch2;
    bool switch3;
    uint8_t switch4;
    uint8_t switch5;
}RemoteControl;

typedef struct{
    float yawnow;//���̽Ƕ�
    float yawsin;//���̽���
    float yawcos;//���̽���
    float pitch;//pithc����
    float yaw;//yaw�����
    float lastyaw;//����yaw���ͨ�˲�
    float yawk;//����yaw�����
    int8_t cat;//è��״̬��
}RobotCtrl;

typedef struct{
    float Target;
    float Actual;
    float Error;
    float LastError;
    float Integral;
    float OutPut;
}YawPID;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SERVO_MIN 75u
#define SERVO_MAX 140u
#define MOTOR_ADDR   1U
#define Pi   3.14159f
#define YKP 100
#define YKI 1
#define YKD 1
#define YIMAX 2000
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
CRSF_Handle_t hcrsf;
ChassisCtrl chctrl;
RemoteControl rcrxd;
AimbotCtrl abctrl;
RobotCtrl rbctrl;
icm20602_t imu;
YawPID ypid;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int32_t map(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max)
{
    if (x < in_min) x = in_min;
    if (x > in_max) x = in_max;
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
float fmap(float x, float in_min, float in_max, float out_min, float out_max)
{
    if (x < in_min) x = in_min;
    if (x > in_max) x = in_max;
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
void rcmap(void)
{
    rbctrl.yawnow = X_Get_Position_Deg();
    rbctrl.yawsin = sin(fmap(rbctrl.yawnow, 0, 360, -Pi,Pi));
    rbctrl.yawcos = cos(fmap(rbctrl.yawnow, 0, 360, -Pi,Pi));
    rcrxd.ch1 = map(hcrsf.rx.channel[0], 172, 1811, -100, 100);
    rcrxd.ch2 = map(hcrsf.rx.channel[1], 172, 1811, -100, 100);
    rcrxd.ch3 = map(hcrsf.rx.channel[2], 172, 1811, -100, 100);
    rcrxd.ch4 = map(hcrsf.rx.channel[3], 172, 1811, -100, 100);
    rcrxd.ch5 = map(hcrsf.rx.channel[9], 172, 1811, -100, 100);
    rcrxd.switch1 = map(hcrsf.rx.channel[4], 500, 1000, 0, 1);
    rcrxd.switch2 = map(hcrsf.rx.channel[7], 500, 1000, 0, 1);
    rcrxd.switch3 = map(hcrsf.rx.channel[8], 500, 1000, 0, 1);
    rcrxd.switch4 = map(hcrsf.rx.channel[5], 500, 1000, 0, 2);
    rcrxd.switch5 = map(hcrsf.rx.channel[6], 500, 1000, 0, 2);
    if(rcrxd.switch2){
        rcrxd.ch1 = map(abctrl.yaw, -2000, 2000, -100, 100);
        rcrxd.ch2 = map(abctrl.pitch, -2000, 2000, -100, 100);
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
  //HAL_Delay(2000);
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_CAN1_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_TIM10_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
    rbctrl.pitch = 90;
    rbctrl.cat = 1;
    CRSF_Init(&hcrsf, &huart2);
    can_init();
    Can_SetNodeAddr(1U);
    icm20602_begin(&imu, &hspi1, GPIOA, GPIO_PIN_4, &htim6);
    //HAL_Delay(4000);
    Servo_Init();
    X_En_Control(MOTOR_ADDR, X_EN_ENABLE, X_SYNC_NOW);
    X_Async_Init(MOTOR_ADDR);
    HAL_TIM_Base_Start_IT(&htim7);
    bool ok = Aimbot_Init(&abctrl); 
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    //icm20602_print(&imu);
    //printf("%d %d %d\r\n", rcrxd.switch2, abctrl.yaw,abctrl.pitch);
    printf("%d %d\r\n",rcrxd.ch1 ,rcrxd.ch2);
    HAL_Delay(10);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)//imu�����ж�
    {
        icm20602_update(&imu, ICM20602_DEFAULT_DT);
    }
    if (htim->Instance == TIM7)//���̽����ж�
    {
        X_Async_1kHz();//yaw��Ƕ�get
        rcmap();//ң��������ӳ��
        if(rcrxd.switch4 == 0)//�ϵ�У׼
        {
            rbctrl.yaw = rcrxd.ch1;
            if(rbctrl.yaw < 0)
            {
                rbctrl.yaw = -rbctrl.yaw;
                X_Vel_Control(MOTOR_ADDR, X_DIR_CW, 60000U, X_RPM_TO_RAW(rbctrl.yaw), X_SYNC_NOW);
            }else{
                X_Vel_Control(MOTOR_ADDR, X_DIR_CCW, 60000U, X_RPM_TO_RAW(rbctrl.yaw), X_SYNC_NOW);
            }
            X_Zero_Position(MOTOR_ADDR);//yaw��Ƕ����
            ypid.Target = imu.yaw;//imuyaw�����
        }else{//����״̬
            chctrl.x = rcrxd.ch3 * rbctrl.yawcos - rcrxd.ch4 * rbctrl.yawsin;//���̽���
            chctrl.y = rcrxd.ch3 * rbctrl.yawsin + rcrxd.ch4 * rbctrl.yawcos;
            if(rcrxd.switch1 == 0)//����ģʽ
            {
                rbctrl.yawk = rbctrl.yawnow-180;//���̸���(PIDֻ��P)
            }else{
                switch(rcrxd.switch5)
                {
                    case 0://С����
                        rbctrl.yawk = 60;
                    break;
                    case 1://è����bug��
                        if(rbctrl.yawnow - 180 < -20) rbctrl.cat = -1;
                        if(rbctrl.yawnow > 20) rbctrl.cat = 1;
                        if(rbctrl.cat == -1 && rbctrl.yawk < 60) rbctrl.yawk += 1;
                        if(rbctrl.cat == 1 && rbctrl.yawk > -60) rbctrl.yawk -= 1;
                    break;
                    case 2://������
                        rbctrl.yawk = 0;
                    break;
                }
            }
            rbctrl.yawk = rbctrl.lastyaw * 0.995 + rbctrl.yawk * 0.005;//��ͨ�˲�
            rbctrl.lastyaw = rbctrl.yawk;
            chctrl.yaw = rbctrl.yawk;
            Can_SendStruct(NODE_F103, APP_TYPE_CHASSIS, &chctrl, sizeof(chctrl));//can�������ݷ���
            
            //----yaw��PID----
            ypid.Target -= rcrxd.ch1 * 0.005;
            if(ypid.Target > 180) ypid.Target -= 360;
            if(ypid.Target < -180) ypid.Target += 360;
            ypid.Actual = imu.yaw;
            ypid.Error = ypid.Actual - ypid.Target;
            if(ypid.Error > 180) ypid.Error -= 360; 
            if(ypid.Error < -180) ypid.Error += 360;
            ypid.Integral += ypid.Error;
            if(ypid.Integral > YIMAX) ypid.Integral = YIMAX; 
            if(ypid.Integral < -YIMAX) ypid.Integral = -YIMAX;
            if(ypid.Error < 0.01) ypid.Integral = 0; 
            if(ypid.Error > -0.01) ypid.Integral = 0;
            ypid.OutPut = chctrl.yaw * -15 + YKP * ypid.Error + YKI * ypid.Integral + YKD * (ypid.Error - ypid.LastError) * 100;
            ypid.LastError = ypid.Error;
            X_Vel(MOTOR_ADDR, ypid.OutPut);
            //----yaw��PID----
            
            //----pitch��----
            rbctrl.pitch += rcrxd.ch2 * 0.003;
            if (rbctrl.pitch < SERVO_MIN) rbctrl.pitch = SERVO_MIN;
            if (rbctrl.pitch > SERVO_MAX) rbctrl.pitch = SERVO_MAX;
            Servo_SetAngle(rbctrl.pitch);
            //----pitch��----
            
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, rcrxd.switch3);//����
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, rcrxd.switch4 - 1);//������
        }
        
    }
}

int fputc(int ch,FILE *f)
{
    HAL_UART_Transmit(&huart1,(uint8_t *)&ch,1,HAL_MAX_DELAY);
return ch;
}

int fgetc(FILE *f)
{
uint8_t ch;
    HAL_UART_Receive( &huart1,(uint8_t*)&ch,1, HAL_MAX_DELAY );
return ch;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    Aimbot_RxEventCallback(huart, Size);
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
