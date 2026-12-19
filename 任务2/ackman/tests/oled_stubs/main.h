#ifndef OLED_TEST_MAIN_H
#define OLED_TEST_MAIN_H
#include <stdint.h>
typedef struct {uint32_t BSRR,BRR;} GPIO_TypeDef;
extern GPIO_TypeDef test_b,test_c;
#define GPIOB (&test_b)
#define GPIOC (&test_c)
#define GPIO_PIN_3 8u
#define GPIO_PIN_4 16u
#define GPIO_PIN_5 32u
#define GPIO_PIN_14 16384u
#define GPIO_MODE_OUTPUT_PP 1u
#define GPIO_SPEED_FREQ_HIGH 3u
#define GPIO_SPEED_FREQ_LOW 1u
typedef struct {uint32_t Pin,Mode,Speed;} GPIO_InitTypeDef;
void HAL_GPIO_Init(GPIO_TypeDef *p,GPIO_InitTypeDef *g);
void HAL_Delay(uint32_t ms);
uint32_t HAL_GetTick(void);

#endif
