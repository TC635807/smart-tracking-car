#include "student_work.h"
#include "car_config.h"
#include <stdio.h>
#include <string.h>
static UART_HandleTypeDef huart3;
/* Retain the failing step and reply for on-device diagnosis. */
static const char *bluetooth_config_stage = "ERR:NOT-RUN";
static char bluetooth_at_response[96];

/* Bounded polling keeps AT replies out of the remote-control parser.
 * Read the entire response window, including trailing CR/LF and status logs.
 */
static int Bluetooth_AT(const char *command, const char *expected)
{
    uint16_t used = 0;
    uint8_t byte;
    uint32_t started;
    HAL_StatusTypeDef status;

    bluetooth_at_response[0] = '\0';
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    status = HAL_UART_Transmit(&huart3, (uint8_t *)command,
                              (uint16_t)strlen(command), 100);
    if (status != HAL_OK)
    {
        bluetooth_config_stage = "ERR:TX";
        strcpy(bluetooth_at_response,
               status == HAL_BUSY ? "HAL_BUSY" :
               status == HAL_TIMEOUT ? "HAL_TIMEOUT" : "HAL_ERROR");
        return 0;
    }

    started = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - started) < 300)
    {
        status = HAL_UART_Receive(&huart3, &byte, 1, 10);
        if (status == HAL_BUSY || status == HAL_ERROR)
        {
            bluetooth_config_stage = "ERR:RX";
            strcpy(bluetooth_at_response,
                   status == HAL_BUSY ? "HAL_BUSY" : "HAL_ERROR");
            return 0;
        }
        if (status == HAL_OK)
        {
            if (used < sizeof(bluetooth_at_response) - 1)
                bluetooth_at_response[used++] = (char)byte;
        }
    }
    bluetooth_at_response[used] = '\0';
    if (used == 0)
        strcpy(bluetooth_at_response, "TX OK; RX TIMEOUT");
    return strstr(bluetooth_at_response, expected) != NULL;
}

/* Return 1 only if both queried names match after configuration.
 * On timeout/failure, normal remote reception still starts.
 * Query first to avoid rewriting module nonvolatile storage on every boot.
 */
static int Bluetooth_ConfigureName(void)
{
    int spp_ok, ble_ok;
    char expected[40],spp_command[40],ble_command[40];
    int changed = 0;
    uint8_t attempt;

    snprintf(expected,sizeof(expected),"+NAME=%s\r\n",car_params.name);
    snprintf(spp_command,sizeof(spp_command),"AT+NAME%s\r\n",car_params.name);
    snprintf(ble_command,sizeof(ble_command),"AT+NAMB%s\r\n",car_params.name);
    HAL_Delay(500);
    /* JDY-33 manual recommends VERSION as a serial wakeup command.
     * The wakeup reply may be lost while the module leaves sleep.
     */
    (void)Bluetooth_AT("AT+VERSION\r\n", "+VERSION=");
    bluetooth_config_stage = "ERR:AT";
    for (attempt = 0; attempt < 3; ++attempt)
    {
        if (Bluetooth_AT("AT\r\n", "+OK"))
            break;
        if (attempt < 2)
            HAL_Delay(200);
    }
    if (attempt == 3)
        return 0;

    spp_ok = Bluetooth_AT("AT+NAME\r\n",
                          expected);
    if (!spp_ok)
    {
        bluetooth_config_stage = "ERR:SPP-SET";
        if (!Bluetooth_AT(spp_command, "+OK"))
            return 0;
        changed = 1;
    }

    /* JDY-33 uses +NAME= for the NAMB query response too. */
    ble_ok = Bluetooth_AT("AT+NAMB\r\n",
                          expected);
    if (!ble_ok)
    {
        bluetooth_config_stage = "ERR:BLE-SET";
        if (!Bluetooth_AT(ble_command, "+OK"))
            return 0;
        changed = 1;
    }

    if (changed)
    {
        /* Allow the module to restart advertising with the new names. */
        (void)Bluetooth_AT("AT+RESET\r\n", "+OK");
        HAL_Delay(500);
    }
    bluetooth_config_stage = "ERR:SPP-READ";
    spp_ok = Bluetooth_AT("AT+NAME\r\n",
                          expected);
    if (!spp_ok)
        return 0;
    bluetooth_config_stage = "ERR:BLE-READ";
    ble_ok = Bluetooth_AT("AT+NAMB\r\n",
                          expected);
    if (!ble_ok)
        return 0;
    bluetooth_config_stage = "OK";
    return 1;
}


void USART3_IRQHandler(void) {
 if(USART3->SR&(USART_SR_RXNE|USART_SR_ORE)) Bluetooth_ProcessByte((uint8_t)USART3->DR);
}
void Bluetooth_Init(void) {
 GPIO_InitTypeDef g={0};char text[160];int ok;
 __HAL_RCC_USART3_CLK_ENABLE();
 g.Pin=GPIO_PIN_10;g.Mode=GPIO_MODE_AF_PP;g.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOB,&g);
 g.Pin=GPIO_PIN_11;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_NOPULL;HAL_GPIO_Init(GPIOB,&g);
 huart3.Instance=USART3;huart3.Init.BaudRate=9600;
 huart3.Init.WordLength=UART_WORDLENGTH_8B;huart3.Init.StopBits=UART_STOPBITS_1;
 huart3.Init.Parity=UART_PARITY_NONE;huart3.Init.Mode=UART_MODE_TX_RX;
 huart3.Init.HwFlowCtl=UART_HWCONTROL_NONE;huart3.Init.OverSampling=UART_OVERSAMPLING_16;
 if(HAL_UART_Init(&huart3)!=HAL_OK) Error_Handler();
 ok=Bluetooth_ConfigureName();
 if(ok) snprintf(text,sizeof(text),"BT OK %s\r\n",car_params.name);
 else snprintf(text,sizeof(text),"BT %s %s\r\n",bluetooth_config_stage,bluetooth_at_response);
 Board_Send(text);__HAL_UART_CLEAR_OREFLAG(&huart3);
 Bluetooth_RemoteEnable(1);
 HAL_NVIC_SetPriority(USART3_IRQn,1,0);HAL_NVIC_EnableIRQ(USART3_IRQn);
 USART3->CR1|=USART_CR1_RXNEIE;
}

const char *Bluetooth_Name(void) {return car_params.name;}
