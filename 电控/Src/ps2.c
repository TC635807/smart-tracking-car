/* Original PS2 pins and LSB-first protocol; no vibration/extra modes. */
#include "student_work.h"
static void delay_us(uint32_t us) {
    uint32_t start=DWT->CYCCNT;
    while((uint32_t)(DWT->CYCCNT-start)<us*(SystemCoreClock/1000000)) {}
}
static uint8_t transfer(uint8_t out) {
    uint8_t in=0; unsigned i;
    for(i=0;i<8;++i) {
        HAL_GPIO_WritePin(GPIOC,GPIO_PIN_9,(out&(1u<<i))?GPIO_PIN_SET:GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,GPIO_PIN_RESET); delay_us(5);
        HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,GPIO_PIN_SET); delay_us(5);
        if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_8)) in|=(uint8_t)(1u<<i);
    }
    delay_us(16); return in;
}
static void exchange(const uint8_t *command,uint8_t *data) {
    unsigned i;
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_4,GPIO_PIN_RESET); delay_us(16);
    for(i=0;i<9;++i) data[i]=transfer(command[i]);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_4,GPIO_PIN_SET); delay_us(16);
}
void PS2_Init(void) {
    GPIO_InitTypeDef g={0}; uint8_t data[9]; unsigned i;
    const uint8_t init[][9]={{1,0x42,0,0,0,0,0,0,0},{1,0x43,0,1,0,0,0,0,0},
                           {1,0x44,0,1,3,0,0,0,0},{1,0x43,0,0,0x5a,0x5a,0x5a,0x5a,0x5a}};
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk; DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_4|GPIO_PIN_8|GPIO_PIN_9,GPIO_PIN_SET);
    g.Pin=GPIO_PIN_4|GPIO_PIN_8|GPIO_PIN_9; g.Mode=GPIO_MODE_OUTPUT_PP; g.Speed=GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOC,&g);
    g.Pin=GPIO_PIN_8; g.Mode=GPIO_MODE_INPUT; g.Pull=GPIO_PULLUP; HAL_GPIO_Init(GPIOB,&g);
    HAL_Delay(100);
    for(i=0;i<4;++i) { exchange(init[i],data); HAL_Delay(10); }
}

int PS2_Read(int *forward,int *turn) {
    static const uint8_t poll[9]={1,0x42,0,0,0,0,0,0,0}; uint8_t data[9];
    exchange(poll,data);
    if((data[1]!=0x73&&data[1]!=0x79)||data[2]!=0x5a) return 0;
    *forward=128-(int)data[8]; *turn=(int)data[5]-128; return 1;
}
