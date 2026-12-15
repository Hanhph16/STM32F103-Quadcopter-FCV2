#ifndef PLATFORM_UART_LINK_H_
#define PLATFORM_UART_LINK_H_

#include <stdbool.h>
#include <stdint.h>

#define UART_TX_RING_SIZE   1024U
#define UART_TX_CHUNK_MAX   128U

void     uart_link_init(void);
bool     uart_link_send(const uint8_t *data, uint16_t len);
uint16_t uart_link_tx_free(void);
bool     uart_link_is_busy(void);
void     uart_link_poll(void);
void     uart_link_on_tx_cplt(void);

#endif
