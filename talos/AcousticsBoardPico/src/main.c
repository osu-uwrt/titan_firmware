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
static volatile uint32_t dma_samples[DMA_RING_ENTRIES] __attribute__((aligned(DMA_RING_ENTRIES * sizeof(uint32_t))));
static volatile dma_timestamps[DMA_RING_ENTRIES] __attribute__((aligned(DMA_RING_ENTRIES * sizeof(uint32_t))));

const uint PRINT_SAMPLE_TIME_MS = 1000;
absolute_time_t print_sample_time = { 0 };

// RX FIFO is joined with the TX FIFO, giving 8 entries
#define ADC_MAX 65535
#define V_MAX 5

/**
 * @brief Timestamp every word sample into the state machine's RX FIFO
 *
 * When a word is pushed into the RX FIFO, DREQ triggers the time dma channel.
 * The sample dma channel is immediately triggered after the time channel finished.
 * Both write to separate ring buffers.
 *
 * @param pio
 * @param sm
 */
void setup_dma(PIO pio, uint sm) {
    uint sample_chan = dma_claim_unused_channel(true);
    uint time_chan = dma_claim_unused_channel(true);

    // Timer channel: Runs first to make time as accurate as possible, triggered by RX FIFO DREQ
    dma_channel_config time_cfg = dma_channel_get_default_config(time_chan);
    channel_config_set_transfer_data_size(&time_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&time_cfg, false);
    channel_config_set_write_increment(&time_cfg, true);
    channel_config_set_ring(&time_cfg, true, DMA_RING_SIZE_BITS);
    channel_config_set_dreq(&time_cfg, pio_get_dreq(pio, sm, false));
    channel_config_set_chain_to(&time_cfg, sample_chan);
    dma_channel_configure(time_chan, &time_cfg, dma_timestamps, &timer_hw->timerawl, 1, false);

    // Sample channel: Runs right after timer channel
    dma_channel_config sample_cfg = dma_channel_get_default_config(sample_chan);
    channel_config_set_transfer_data_size(&sample_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&sample_cfg, false);
    channel_config_set_write_increment(&sample_cfg, true);
    channel_config_set_ring(&sample_cfg, true, DMA_RING_SIZE_BITS);
    channel_config_set_dreq(&sample_cfg, DREQ_FORCE);
    channel_config_set_chain_to(&sample_cfg, time_chan);
    dma_channel_configure(sample_chan, &sample_cfg, dma_samples, &pio->rxf[sm], 1, false);

    dma_channel_start(sample_chan);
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
    setup_dma(pio, sm);

    while (true) {
        watchdog_update();
        if (time_reached(print_sample_time)) {
            print_sample_time = make_timeout_time_ms(PRINT_SAMPLE_TIME_MS);
            for (int i = 1; i < DMA_RING_ENTRIES; i++) {
                float volt = (dma_samples[i] / (ADC_MAX * 1.0)) * V_MAX;
                printf("Voltage: %.2f, Time: %d", volt, dma_timestamps[i]);
                printf("\n");
            }
        }
    }

    return 0;
}
