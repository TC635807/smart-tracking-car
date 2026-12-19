/* Minimal board support, retaining the original board's pin mapping. */
#include "student_work.h"
#include <string.h>
UART_HandleTypeDef huart1;
static volatile unsigned tx_head, tx_tail;
static char tx[1024];
static volatile unsigned rx_head,rx_tail;
static volatile int rx_fault;
static volatile uint32_t rx_last_byte;
static char rx[512];
static void pin(GPIO_TypeDef *port, uint16_t pins, uint32_t mode, uint32_t pull) {
    GPIO_InitTypeDef g = {0};
    g.Pin=pins; g.Mode=mode; g.Pull=pull; g.Speed=GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port,&g);
}
void Error_Handler(void) { __disable_irq(); for (;;) {} }
void HAL_MspInit(void) {
    __HAL_RCC_AFIO_CLK_ENABLE(); __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
}
void SysTick_Handler(void) { HAL_IncTick(); }
void HardFault_Handler(void) { Error_Handler(); }
static void clock_init(void) {
    RCC_OscInitTypeDef o={0}; RCC_ClkInitTypeDef c={0};
    o.OscillatorType=RCC_OSCILLATORTYPE_HSE; o.HSEState=RCC_HSE_ON;
    o.HSEPredivValue=RCC_HSE_PREDIV_DIV1;
    o.PLL.PLLState=RCC_PLL_ON; o.PLL.PLLSource=RCC_PLLSOURCE_HSE;
    o.PLL.PLLMUL=RCC_PLL_MUL9;
    if(HAL_RCC_OscConfig(&o)!=HAL_OK) Error_Handler();
    c.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK; c.AHBCLKDivider=RCC_SYSCLK_DIV1;
    c.APB1CLKDivider=RCC_HCLK_DIV2; c.APB2CLKDivider=RCC_HCLK_DIV1;
    if(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_2)!=HAL_OK) Error_Handler();
}
void Board_Init(void) {
    HAL_Init(); clock_init();
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    pin(GPIOA,GPIO_PIN_0,GPIO_MODE_INPUT,GPIO_PULLDOWN);
    pin(GPIOC,GPIO_PIN_13,GPIO_MODE_INPUT,GPIO_NOPULL);
    __HAL_RCC_TIM1_CLK_ENABLE(); __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE(); __HAL_RCC_TIM8_CLK_ENABLE();
    pin(GPIOA,GPIO_PIN_8|GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_AF_PP,GPIO_NOPULL);
    pin(GPIOB,GPIO_PIN_0|GPIO_PIN_1,GPIO_MODE_AF_PP,GPIO_NOPULL);
    pin(GPIOB,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_INPUT,GPIO_NOPULL);
    pin(GPIOC,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_INPUT,GPIO_NOPULL);
    TIM1->PSC=71; TIM1->ARR=9999; TIM1->CCR1=1500;
    TIM1->CCMR1=0x68; TIM1->CCER=1; TIM1->BDTR=TIM_BDTR_MOE;
    TIM1->EGR=1; TIM1->CR1=TIM_CR1_ARPE|TIM_CR1_CEN;
    TIM3->PSC=0; TIM3->ARR=7199;
    TIM3->CCMR1=0x6868; TIM3->CCMR2=0x6868; TIM3->CCER=0x1111;
    TIM3->CCR1=TIM3->CCR2=TIM3->CCR3=TIM3->CCR4=7200;
    TIM3->EGR=1; TIM3->CR1=TIM_CR1_ARPE|TIM_CR1_CEN;
    TIM4->ARR=TIM8->ARR=65535;
    TIM4->CCMR1=TIM8->CCMR1=0x0101;
    TIM4->CCER=TIM8->CCER=0;
    TIM4->SMCR=TIM8->SMCR=3;
    TIM4->CR1=TIM8->CR1=1;
    __HAL_RCC_USART1_CLK_ENABLE();
    pin(GPIOA,GPIO_PIN_9,GPIO_MODE_AF_PP,GPIO_NOPULL);
    pin(GPIOA,GPIO_PIN_10,GPIO_MODE_INPUT,GPIO_NOPULL);
    huart1.Instance=USART1; huart1.Init.BaudRate=115200;
    huart1.Init.WordLength=UART_WORDLENGTH_8B; huart1.Init.StopBits=UART_STOPBITS_1;
    huart1.Init.Parity=UART_PARITY_NONE; huart1.Init.Mode=UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl=UART_HWCONTROL_NONE; huart1.Init.OverSampling=UART_OVERSAMPLING_16;
    if(HAL_UART_Init(&huart1)!=HAL_OK) Error_Handler();
    HAL_NVIC_SetPriority(USART1_IRQn,2,0); HAL_NVIC_EnableIRQ(USART1_IRQn);

    USART1->CR1|=USART_CR1_RXNEIE;
    /* 原车电池分压：PC1 / ADC2_IN11，ADC时钟12MHz，分压比11:1。 */
    RCC->CFGR=(RCC->CFGR&~RCC_CFGR_ADCPRE)|RCC_CFGR_ADCPRE_DIV6;
    __HAL_RCC_ADC2_CLK_ENABLE();
    pin(GPIOC,GPIO_PIN_1,GPIO_MODE_ANALOG,GPIO_NOPULL);
    ADC2->CR1=0; ADC2->CR2=ADC_CR2_ADON;
    HAL_Delay(1);
    ADC2->CR2|=ADC_CR2_RSTCAL;
    { uint32_t start=HAL_GetTick();
      while(ADC2->CR2&ADC_CR2_RSTCAL) if((uint32_t)(HAL_GetTick()-start)>10) Error_Handler(); }
    ADC2->CR2|=ADC_CR2_CAL;
    { uint32_t start=HAL_GetTick();
      while(ADC2->CR2&ADC_CR2_CAL) if((uint32_t)(HAL_GetTick()-start)>10) Error_Handler(); }
    ADC2->SMPR1=7u<<3; ADC2->SQR1=0; ADC2->SQR3=11;
    ADC2->CR2|=ADC_CR2_CONT|ADC_CR2_EXTTRIG|(7u<<17);
    ADC2->CR2|=ADC_CR2_SWSTART;
    Board_Output(0,0,1500);
}
void USART1_IRQHandler(void) {
    uint32_t status=USART1->SR;
    if(status&(USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
        char c=(char)USART1->DR;unsigned next=(rx_head+1)%sizeof(rx);
        rx_last_byte=HAL_GetTick();
        if(status&(USART_SR_ORE|USART_SR_FE|USART_SR_NE)) rx_fault=1;
        if(next==rx_tail) rx_fault=1;else {rx[rx_head]=c;rx_head=next;}
    }
    if((status&USART_SR_TXE)&&(USART1->CR1&USART_CR1_TXEIE)) {
        if(tx_tail!=tx_head) { USART1->DR=(uint8_t)tx[tx_tail]; tx_tail=(tx_tail+1)%sizeof(tx); }
        else USART1->CR1&=~USART_CR1_TXEIE;
    }
}
void Board_Send(const char *text) {
    unsigned n=(unsigned)strlen(text),i;
    if(n>=(tx_tail+sizeof(tx)-tx_head-1)%sizeof(tx)) return;
    for(i=0;i<n;++i) { tx[tx_head]=text[i]; tx_head=(tx_head+1)%sizeof(tx); }
    USART1->CR1|=USART_CR1_TXEIE;
}
/* This hard bound protects hardware; it is not the student limiter exercise. */
static int clamp(int x,int low,int high) { return x<low?low:(x>high?high:x); }
void Board_Output(int left,int right,int servo_us) {
    int a=-clamp(left,-6900,6900),b=clamp(right,-6900,6900);
    if(Board_StopRequested()) a=b=0;
    servo_us=clamp(servo_us,800,2200);
    Car_OutputState(-a,b,servo_us);
    TIM1->CCR1=(uint32_t)servo_us;
    TIM3->CCR1=a<0?7200:7200-a; TIM3->CCR2=a<0?7200+a:7200;
    TIM3->CCR3=b<0?7200:7200-b; TIM3->CCR4=b<0?7200+b:7200;
}
int Board_StopRequested(void) { return HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13)==GPIO_PIN_SET; }
void Board_ReadFeedback(Feedback *f,float dt,float diameter,float ticks_per_rev) {
    static uint16_t previous_left,previous_right;
    uint16_t left=(uint16_t)TIM4->CNT,right=(uint16_t)TIM8->CNT;
    int32_t dl=(uint16_t)(left-previous_left),dr=(uint16_t)(right-previous_right);
    /* Read continuously running counters; never clear CNT during sampling. */
    previous_left=left;previous_right=right;
    if(dl>=32768) dl-=65536;
    if(dr>=32768) dr-=65536;
    f->left_raw=left;f->right_raw=right;
    f->left_ticks=(int16_t)dl;f->right_ticks=(int16_t)(-dr);
    if(dt<=0 || diameter<=0 || ticks_per_rev<=0) { f->left_mps=f->right_mps=0; return; }
    f->left_mps=f->left_ticks*3.14159265f*diameter/(ticks_per_rev*dt);
    f->right_mps=f->right_ticks*3.14159265f*diameter/(ticks_per_rev*dt);
}

int Board_ReadCommand(char *line,unsigned capacity) {
 static char pending[384];static unsigned used;static int discard;
 if(rx_fault) {rx_fault=0;discard=1;used=0;}
 while(rx_tail!=rx_head) {
  char c=rx[rx_tail];rx_tail=(rx_tail+1)%sizeof(rx);
  if(rx_fault) {rx_fault=0;discard=1;used=0;}
  if(c=='\r') continue;
  if(c=='\n') {
   if(discard || used>=capacity) {discard=0;used=0;return -1;}
   if(used) {memcpy(line,pending,used);line[used]=0;used=0;return 1;}
  } else if(!discard) {
   if(used<sizeof(pending)-1 && (unsigned char)c>=32 && (unsigned char)c<=126) pending[used++]=c;
   else {discard=1;used=0;}
  }
 }
 /* Idle gap closes a frame; CR/LF remains optional for existing terminals. */
 if((used||discard) && rx_tail==rx_head &&
    (uint32_t)(HAL_GetTick()-rx_last_byte)>=SERIAL_IDLE_MS) {
  if(discard||used>=capacity) {discard=0;used=0;return -1;}
  memcpy(line,pending,used);line[used]=0;used=0;return 1;
 }
 return 0;
}

/* 显示电池电压；无电量曲线时不推算百分比，也不替代欠压保护。 */
float Board_BatteryVoltage(void) {
 static float volts;
 if(ADC2->SR&ADC_SR_EOC) {
  float sample=(float)ADC2->DR*(3.3f*11.0f/4095.0f);
  volts=volts==0?sample:(volts*0.8f+sample*0.2f);
 }
 return volts;
}
