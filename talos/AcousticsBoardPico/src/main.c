#include "adc_sample.pio.h"

// #include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "pico/types.h"
#include "titan/version.h"

#include <stdio.h>

const uint RX_WAIT_TIME_MS = 1000;
absolute_time_t rx_wait_time = { 0 };

// RX FIFO is joined with the TX FIFO, giving 8 entries
#define ADC_FIFO_DEPTH 8

// void setup_dma() {
//     int chan = dma_claim_unused_channel(true);
// }

/**
 * @brief Get samples from the ADC. Waits for Rx to be full (8 samples)
 *
 * Returns samples as all 0s if Rx is not filling
 *
 * @param pio
 * @param sm
 * @param samples
 */
void get_sample_from_adc(PIO pio, uint sm, uint16_t samples[ADC_FIFO_DEPTH]) {
    // Discard stale samples so the returned set is contiguous and fresh
    pio_sm_clear_fifos(pio, sm);
    rx_wait_time = make_timeout_time_ms(RX_WAIT_TIME_MS);

    while (!pio_sm_is_rx_fifo_full(pio, sm)) {
        tight_loop_contents();
        if (time_reached(rx_wait_time)) {
            memset(samples, 0, sizeof(uint16_t) * ADC_FIFO_DEPTH);
            return;
        }
    }

    // Autopush shifts left by 16, so each sample sits in the low 16 bits
    for (int i = 0; i < ADC_FIFO_DEPTH; i++) {
        samples[i] = (uint16_t) pio_sm_get(pio, sm);
    }
}

int main() {
    watchdog_enable(5000, true);
    stdio_init_all();
    printf("%s\n", FULL_BUILD_TAG);

    PIO pio = pio0;
    uint sm = 0;
    uint cs = 0;
    uint sclk = 1;
    uint sdo = 2;
    uint sclk_hz = 1000000;
    uint offset = pio_add_program(pio, &adc_sample_program);

    pio_adc_sample_init(pio, sm, offset, sclk, cs, sdo, sclk_hz);

    uint16_t samples[ADC_FIFO_DEPTH];

    while (true) {
        watchdog_update();

        get_sample_from_adc(pio, sm, samples);
        for (int i = 0; i < ADC_FIFO_DEPTH; i++) {
            printf("%u ", samples[i]);
        }
        printf("\n");
    }

    return 0;
}
