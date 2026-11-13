#include "adc_sample.pio.h"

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

/**
 * @brief Check if a timer is ready. If so advance it to the next interval.
 *
 * This will also raise a fault if timers are missed
 *
 * @param next_fire_ptr A pointer to the absolute_time_t holding the time the timer should next fire
 * @param interval_ms The interval the timer fires at
 * @return true The timer has fired, any action which was waiting for this timer should occur
 * @return false The timer has not fired
 */
static bool timer_ready(absolute_time_t *next_fire_ptr, uint32_t interval_ms, bool error_on_miss) {
    absolute_time_t time_tmp = *next_fire_ptr;
    if (time_reached(time_tmp)) {
        if (is_nil_time(time_tmp))
            return false;
        time_tmp = delayed_by_ms(time_tmp, interval_ms);
        if (time_reached(time_tmp)) {
            unsigned int i = 0;
            while (time_reached(time_tmp)) {
                time_tmp = delayed_by_ms(time_tmp, interval_ms);
                i++;
            }
            printf("Missed %u runs", i);
        }
        *next_fire_ptr = time_tmp;
        return true;
    }
    else {
        return false;
    }
}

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
