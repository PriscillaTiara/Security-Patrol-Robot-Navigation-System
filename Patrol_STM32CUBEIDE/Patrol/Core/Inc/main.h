/* USER CODE BEGIN Header */
/**
  * main.h - gaya STM32CubeMX (label pin dari file .ioc)
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define ENC_RL_A_Pin GPIO_PIN_13
#define ENC_RL_A_GPIO_Port GPIOE
#define ENC_RL_B_Pin GPIO_PIN_14
#define ENC_RL_B_GPIO_Port GPIOE
#define ENC_RR_A_Pin GPIO_PIN_8
#define ENC_RR_A_GPIO_Port GPIOC
#define ENC_RR_B_Pin GPIO_PIN_9
#define ENC_RR_B_GPIO_Port GPIOC
#define W5500_CS_Pin GPIO_PIN_15
#define W5500_CS_GPIO_Port GPIOA
#define W5500_RST_Pin GPIO_PIN_7
#define W5500_RST_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
