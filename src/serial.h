#ifndef SERIAL_H
#define SERIAL_H

/*
 * UART transport for ButteRFly on the Nordic PCA10059 dongle (replaces USB CDC).
 *
 *   Dongle    Flipper Zero
 *   P0.24  <- pin 13 (TX)
 *   P0.20  -> pin 14 (RX)
 *   GND    -- pin 8, 11 or 18
 *   VBUS   <- pin 1 (5V). Never plug the dongle into USB at the same time.
 *
 * UARTE1 is used because the SDK drivers already own the UARTE0 interrupt.
 */

/* The USB headers are unused now, but kept so that files which pick up SDK
 * declarations through this header still compile. */
#include "nrf.h"
#include "nrf_delay.h"
#include "nrf_drv_usbd.h"
#include "nrf_drv_clock.h"
#include "nrf_drv_power.h"

#include "app_usbd_core.h"
#include "app_usbd.h"
#include "app_usbd_string_desc.h"
#include "app_usbd_cdc_acm.h"
#include "app_usbd_serial_num.h"
#include "nrf_cli_uart.h"
#include "app_timer.h"

#include "core.h"

class Core;

#define UART_RX_PIN         24      /* P0.24 */
#define UART_TX_PIN         20      /* P0.20 */
#define UART_BAUDRATE       UARTE_BAUDRATE_BAUDRATE_Baud115200
#define UART_IRQ_PRIORITY   6       /* Below the radio and timers. */

#define RX_BUFFER_SIZE      1024
#define TX_BUFFER_SIZE      1024

class SerialComm {
    public:
        static SerialComm *instance;

        SerialComm(void);
        bool send(uint8_t *buffer, size_t size);
        void init();
        void process();
        void handleInterrupt();

    private:
        /* Filled by the interrupt, emptied by process(). */
        uint8_t rxBuffer[RX_BUFFER_SIZE];
        volatile uint16_t rxHead;
        volatile uint16_t rxTail;

        /* EasyDMA targets, which must live in RAM. */
        uint8_t rxByte;
        uint8_t txBuffer[TX_BUFFER_SIZE];
        volatile bool txDone;
};

#endif
