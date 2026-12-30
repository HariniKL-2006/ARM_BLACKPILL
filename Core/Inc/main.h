/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define BL2_ENC_Pin GPIO_PIN_13
#define BL2_ENC_GPIO_Port GPIOC
#define BL1_ENC_Pin GPIO_PIN_14
#define BL1_ENC_GPIO_Port GPIOC
#define SERVO_S2_Pin GPIO_PIN_0
#define SERVO_S2_GPIO_Port GPIOA
#define SERVO_S1_Pin GPIO_PIN_1
#define SERVO_S1_GPIO_Port GPIOA
#define PWM_BL1_Pin GPIO_PIN_2
#define PWM_BL1_GPIO_Port GPIOA
#define PWM_BL2_Pin GPIO_PIN_3
#define PWM_BL2_GPIO_Port GPIOA
#define ADC_Pin GPIO_PIN_4
#define ADC_GPIO_Port GPIOA
#define J2_PWM_Pin GPIO_PIN_5
#define J2_PWM_GPIO_Port GPIOA
#define LIM_4_Pin GPIO_PIN_6
#define LIM_4_GPIO_Port GPIOA
#define LIM_3_Pin GPIO_PIN_7
#define LIM_3_GPIO_Port GPIOA
#define LIM_2_Pin GPIO_PIN_0
#define LIM_2_GPIO_Port GPIOB
#define LIM_1_Pin GPIO_PIN_1
#define LIM_1_GPIO_Port GPIOB
#define DIR_BL1_Pin GPIO_PIN_2
#define DIR_BL1_GPIO_Port GPIOB
#define J1_PWM_Pin GPIO_PIN_10
#define J1_PWM_GPIO_Port GPIOB
#define DIR_BL2_Pin GPIO_PIN_12
#define DIR_BL2_GPIO_Port GPIOB
#define BA_DIR_Pin GPIO_PIN_13
#define BA_DIR_GPIO_Port GPIOB
#define J2_DIR_Pin GPIO_PIN_14
#define J2_DIR_GPIO_Port GPIOB
#define J1_DIR_Pin GPIO_PIN_15
#define J1_DIR_GPIO_Port GPIOB
#define BA_ENC_A_Pin GPIO_PIN_8
#define BA_ENC_A_GPIO_Port GPIOA
#define BA_ENC_B_Pin GPIO_PIN_9
#define BA_ENC_B_GPIO_Port GPIOA
#define BA_PWM_Pin GPIO_PIN_3
#define BA_PWM_GPIO_Port GPIOB
#define J2_ENC_A_Pin GPIO_PIN_4
#define J2_ENC_A_GPIO_Port GPIOB
#define J2_ENC_B_Pin GPIO_PIN_5
#define J2_ENC_B_GPIO_Port GPIOB
#define J1_ENC_A_Pin GPIO_PIN_6
#define J1_ENC_A_GPIO_Port GPIOB
#define J1_ENC_B_Pin GPIO_PIN_7
#define J1_ENC_B_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
