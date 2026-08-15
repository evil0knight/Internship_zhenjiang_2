#include "uart4.h"

void boot_uart4_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    USART_InitTypeDef uart = {0};

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_UART4);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_UART4);
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);

    uart.USART_BaudRate = 230400U;
    uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1;
    uart.USART_Parity = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART4, &uart);
    USART_Cmd(UART4, ENABLE);
}

void boot_uart4_deinit(void)
{
    USART_Cmd(UART4, DISABLE);
    USART_DeInit(UART4);
    GPIO_DeInit(GPIOA);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, DISABLE);
}

uint32_t boot_uart4_byte_available(uint8_t *p_byte)
{
    if ((p_byte != 0) && (USART_GetFlagStatus(UART4, USART_FLAG_RXNE) != RESET))
    {
        *p_byte = (uint8_t)USART_ReceiveData(UART4);
        return 1U;
    }
    return 0U;
}

void boot_uart4_put_byte(uint8_t byte)
{
    while (USART_GetFlagStatus(UART4, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(UART4, byte);
}

void boot_uart4_put_string(const char *p_text)
{
    if (p_text == 0)
    {
        return;
    }
    while (*p_text != '\0')
    {
        boot_uart4_put_byte((uint8_t)*p_text++);
    }
}
