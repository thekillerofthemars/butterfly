#include "serial.h"
#include <string.h>
#include <whad.h>

SerialComm* SerialComm::instance = NULL;

extern "C" void UARTE1_IRQHandler(void) {
    if (SerialComm::instance != NULL) {
        SerialComm::instance->handleInterrupt();
    }
}

SerialComm::SerialComm(void) {
    instance = this;
    this->rxHead = 0;
    this->rxTail = 0;
    this->rxByte = 0;
    this->txDone = false;
    this->init();
}

void SerialComm::init() {
    ret_code_t ret;

    /* Clock and app_timer setup which the rest of the firmware relies on. */
    ret = nrf_drv_clock_init();
    APP_ERROR_CHECK(ret);

    nrf_drv_clock_lfclk_request(NULL);
    while(!nrf_drv_clock_lfclk_is_running());

    ret = app_timer_init();
    APP_ERROR_CHECK(ret);

    /* An accurate baud rate needs the crystal oscillator. */
    const uint32_t xtal_running = CLOCK_HFCLKSTAT_SRC_Msk | CLOCK_HFCLKSTAT_STATE_Msk;
    if ((NRF_CLOCK->HFCLKSTAT & xtal_running) != xtal_running) {
        NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
        NRF_CLOCK->TASKS_HFCLKSTART = 1;
        while ((NRF_CLOCK->HFCLKSTAT & xtal_running) != xtal_running);
    }

    /* TX idles high. RX is pulled up so an unconnected wire reads as idle. */
    NRF_P0->OUTSET = (1UL << UART_TX_PIN);
    NRF_P0->PIN_CNF[UART_TX_PIN] =
          (GPIO_PIN_CNF_DIR_Output       << GPIO_PIN_CNF_DIR_Pos)
        | (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos);
    NRF_P0->PIN_CNF[UART_RX_PIN] =
          (GPIO_PIN_CNF_DIR_Input        << GPIO_PIN_CNF_DIR_Pos)
        | (GPIO_PIN_CNF_INPUT_Connect    << GPIO_PIN_CNF_INPUT_Pos)
        | (GPIO_PIN_CNF_PULL_Pullup      << GPIO_PIN_CNF_PULL_Pos);

    /* 8N1, no flow control. */
    NRF_UARTE1->PSEL.TXD = UART_TX_PIN;
    NRF_UARTE1->PSEL.RXD = UART_RX_PIN;
    NRF_UARTE1->PSEL.CTS = 0xFFFFFFFF;
    NRF_UARTE1->PSEL.RTS = 0xFFFFFFFF;
    NRF_UARTE1->CONFIG   = 0;
    NRF_UARTE1->BAUDRATE = UART_BAUDRATE;

    /* Receive one byte per DMA transfer. */
    NRF_UARTE1->RXD.PTR    = (uint32_t)&this->rxByte;
    NRF_UARTE1->RXD.MAXCNT = 1;

    NRF_UARTE1->INTENSET = UARTE_INTENSET_ENDRX_Msk
                         | UARTE_INTENSET_ENDTX_Msk
                         | UARTE_INTENSET_ERROR_Msk;
    NVIC_SetPriority(UARTE1_IRQn, UART_IRQ_PRIORITY);
    NVIC_ClearPendingIRQ(UARTE1_IRQn);
    NVIC_EnableIRQ(UARTE1_IRQn);

    NRF_UARTE1->ENABLE = UARTE_ENABLE_ENABLE_Enabled;
    NRF_UARTE1->TASKS_STARTRX = 1;
}

void SerialComm::handleInterrupt() {
    if (NRF_UARTE1->EVENTS_ENDRX) {
        NRF_UARTE1->EVENTS_ENDRX = 0;
        (void)NRF_UARTE1->EVENTS_ENDRX;

        uint16_t next = (this->rxHead + 1) % RX_BUFFER_SIZE;
        if (next != this->rxTail) {
            this->rxBuffer[this->rxHead] = this->rxByte;
            this->rxHead = next;
        }

        /* Bytes arriving before this restart wait in the hardware FIFO. */
        NRF_UARTE1->TASKS_STARTRX = 1;
    }

    if (NRF_UARTE1->EVENTS_ERROR) {
        NRF_UARTE1->EVENTS_ERROR = 0;
        (void)NRF_UARTE1->EVENTS_ERROR;
        NRF_UARTE1->ERRORSRC = NRF_UARTE1->ERRORSRC;    /* Write 1 to clear. */
    }

    if (NRF_UARTE1->EVENTS_ENDTX) {
        NRF_UARTE1->EVENTS_ENDTX = 0;
        (void)NRF_UARTE1->EVENTS_ENDTX;
        this->txDone = true;
    }
}

bool SerialComm::send(uint8_t *buffer, size_t size) {
    if (size > TX_BUFFER_SIZE) {
        size = TX_BUFFER_SIZE;
    }

    /* whad-lib sends nothing more until whad_transport_data_sent() is called. */
    memcpy(this->txBuffer, buffer, size);
    NRF_UARTE1->TXD.PTR    = (uint32_t)this->txBuffer;
    NRF_UARTE1->TXD.MAXCNT = size;
    NRF_UARTE1->TASKS_STARTTX = 1;
    return true;
}

void SerialComm::process() {
    /* Feed whad-lib from the main loop only, as its buffers are not interrupt safe. */
    while ((this->rxTail != this->rxHead) &&
           (whad_transport_get_rxbuf_size() < WHAD_RINGBUF_MAX_SIZE - 1)) {
        uint8_t byte = this->rxBuffer[this->rxTail];
        this->rxTail = (this->rxTail + 1) % RX_BUFFER_SIZE;
        whad_transport_data_received(&byte, 1);
    }

    if (this->txDone) {
        this->txDone = false;
        whad_transport_data_sent();
    }

    whad_transport_send_pending();
}
