#include "adc_sample.pio.h"

#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/timer.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "pico/types.h"
#include "titan/version.h"

#include <stdio.h>
#include <string.h>

// DMA ring buffers. Each must be aligned to its size for the DMA write ring to wrap correctly
#define DMA_RING_ENTRIES 8
#define DMA_RING_SIZE_BITS 5  // log2(DMA_RING_ENTRIES * sizeof(uint32_t))
static uint32_t dma_samples[DMA_RING_ENTRIES] __attribute__((aligned(DMA_RING_ENTRIES * sizeof(uint32_t))));
static uint32_t dma_timestamps[DMA_RING_ENTRIES] __attribute__((aligned(DMA_RING_ENTRIES * sizeof(uint32_t))));

const uint RX_WAIT_TIME_MS = 1000;
const uint PRINT_SAMPLE_TIME_MS = 1000;
absolute_time_t rx_wait_time = { 0 };
absolute_time_t print_sample_time = { 0 };

// RX FIFO is joined with the TX FIFO, giving 8 entries
#define ADC_FIFO_DEPTH 8
#define ADC_MAX 65535
#define V_MAX 5
#define V_MIN 0

/**
 * @brief Timestamp every word pushed into the state machine's RX FIFO
 *
 * A DMA channel paced by the RX DREQ has to pop the FIFO, or the DREQ never
 * clears and the channel free-runs. So two channels trigger each other:
 *   sample_chan: paced by the RX DREQ, pops one word into dma_samples, then triggers time_chan
 *   time_chan:   unpaced, copies the timer's low word (us) into dma_timestamps, then re-arms sample_chan
 * The two transfers run a few cycles apart, so dma_timestamps[i] is the time dma_samples[i] arrived.
 *
 * Note: this drains the RX FIFO, so the CPU must not also read it with pio_sm_get.
 *
 * @param pio
 * @param sm
 */
void setup_dma(PIO pio, uint sm) {
    uint sample_chan = dma_claim_unused_channel(true);
    uint time_chan = dma_claim_unused_channel(true);

    // Sample channel: RX FIFO -> dma_samples ring, one word per DREQ
    dma_channel_config sample_cfg = dma_channel_get_default_config(sample_chan);
    channel_config_set_transfer_data_size(&sample_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&sample_cfg, false);
    channel_config_set_write_increment(&sample_cfg, true);
    channel_config_set_ring(&sample_cfg, true, DMA_RING_SIZE_BITS);
    channel_config_set_dreq(&sample_cfg, pio_get_dreq(pio, sm, false));
    channel_config_set_chain_to(&sample_cfg, time_chan);
    dma_channel_configure(sample_chan, &sample_cfg, dma_samples, &pio->rxf[sm], 1, false);

    // Timer channel: TIMERAWL -> dma_timestamps ring, runs as soon as the sample channel finishes
    dma_channel_config time_cfg = dma_channel_get_default_config(time_chan);
    channel_config_set_transfer_data_size(&time_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&time_cfg, false);
    channel_config_set_write_increment(&time_cfg, true);
    channel_config_set_ring(&time_cfg, true, DMA_RING_SIZE_BITS);
    channel_config_set_dreq(&time_cfg, DREQ_FORCE);
    channel_config_set_chain_to(&time_cfg, sample_chan);
    dma_channel_configure(time_chan, &time_cfg, dma_timestamps, &timer_hw->timerawl, 1, false);

    // Each chain trigger reloads the count of 1 and keeps the write address, so the rings keep advancing
    dma_channel_start(sample_chan);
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
    while (!pio_sm_is_rx_fifo_full(pio, sm)) {
        tight_loop_contents();
        if (time_reached(rx_wait_time)) {
            memset(samples, 0, sizeof(uint16_t) * ADC_FIFO_DEPTH);
            return;
        }
    }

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
    uint sclk_hz = 1000000;  // 1 Mhz
    uint offset = pio_add_program(pio, &adc_sample_program);

    pio_adc_sample_init(pio, sm, offset, sclk, cs, sdo, sclk_hz);

    uint16_t samples[ADC_FIFO_DEPTH];

    while (true) {
        watchdog_update();
        get_sample_from_adc(pio, sm, samples);
        if (time_reached(print_sample_time)) {
            print_sample_time = make_timeout_time_ms(PRINT_SAMPLE_TIME_MS);
            for (int i = 1; i < ADC_FIFO_DEPTH; i += 2) {
                float volt = (samples[i] / (ADC_MAX * 1.0)) * V_MAX;
                printf("%.2f ", volt);
            }
            printf("\n");
        }
    }

    return 0;
}
