#ifndef FIXTURE_UART_H
#define FIXTURE_UART_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t CR3; } UartRegisters;
typedef struct { int state; } DMA_HandleTypeDef;
typedef struct {
    DMA_HandleTypeDef *hdmatx;
    UartRegisters *Instance;
    uint32_t error;
    unsigned RxState;
} UART_HandleTypeDef;
extern UART_HandleTypeDef huart1;
#define __NVIC_PRIO_BITS 4U
#define HAL_DMA_STATE_READY 1
#define HAL_UART_STATE_READY 1
#define HAL_UART_STATE_BUSY_RX 2
#define HAL_UART_ERROR_PE 1U
#define HAL_UART_ERROR_NE 2U
#define HAL_UART_ERROR_FE 4U
#define HAL_UART_ERROR_ORE 8U
#define HAL_UART_ERROR_DMA 16U
#define USART_CR3_DMAT 0x80U
#define CLEAR_BIT(reg, bit) ((reg) &= ~(bit))
#define HAL_OK 0
#define HAL_BUSY 2
uint32_t __get_BASEPRI(void);
void __set_BASEPRI_MAX(uint32_t saved);
void __set_BASEPRI(uint32_t saved);
void __DMB(void);
uint32_t HAL_GetTick(void);
int HAL_DMA_GetState(DMA_HandleTypeDef *dma);
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *, const uint8_t *, uint16_t);
int HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
uint32_t HAL_UART_GetError(UART_HandleTypeDef *u);
#endif
