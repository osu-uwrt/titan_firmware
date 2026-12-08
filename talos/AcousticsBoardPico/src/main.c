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

// One sample line per state machine on pio0. There are 2 ADCs, each with 2 sample lines (A & B)
// that share the ADC's CS/SCLK. The primary SMs (line A) drive CS/SCLK, while the secondary SMs
// (line B) only read SDO and run in lockstep with the primaries. Their CS/SCLK pins are dummies
// (30/31 are not bonded out on the RP2040), since side-set still needs somewhere to point.
#define NUM_SAMPLE_LINES 4
#define DUMMY_CS_PIN 30
#define DUMMY_SCLK_PIN 31

typedef struct {
    uint sm;
    bool primary;
    uint cs;
    uint sclk;
    uint sdo;
} sample_line_config_t;

static const sample_line_config_t sample_lines[NUM_SAMPLE_LINES] = {
    { .sm = 0, .primary = true, .cs = 0, .sclk = 1, .sdo = 2 },
    { .sm = 1, .primary = true, .cs = 3, .sclk = 4, .sdo = 5 },
    { .sm = 2, .primary = false, .cs = DUMMY_CS_PIN, .sclk = DUMMY_SCLK_PIN, .sdo = 6 },
    { .sm = 3, .primary = false, .cs = DUMMY_CS_PIN, .sclk = DUMMY_SCLK_PIN, .sdo = 7 },
};

// DMA ring buffers, one sample ring and one timestamp ring per sample line. Each ring must be
// aligned to its size for the DMA write ring to wrap correctly. Every row is exactly one ring in
// size, so aligning the whole array aligns every row.
#define DMA_RING_ENTRIES 8
#define DMA_RING_SIZE_BITS 5  // log2(DMA_RING_ENTRIES * sizeof(uint32_t))
#define DMA_RING_BYTES (DMA_RING_ENTRIES * sizeof(uint32_t))
static volatile uint32_t dma_samples[NUM_SAMPLE_LINES][DMA_RING_ENTRIES] __attribute__((aligned(DMA_RING_BYTES)));
static volatile uint32_t dma_timestamps[NUM_SAMPLE_LINES][DMA_RING_ENTRIES] __attribute__((aligned(DMA_RING_BYTES)));

const uint PRINT_SAMPLE_TIME_MS = 1000;
absolute_time_t print_sample_time = { 0 };

// ADC values to print read voltage instead of a bunch of bits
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
 * @param samples Sample ring buffer, DMA_RING_ENTRIES long and aligned to DMA_RING_BYTES
 * @param timestamps Timestamp ring buffer, DMA_RING_ENTRIES long and aligned to DMA_RING_BYTES
 */
void setup_dma(PIO pio, uint sm, volatile uint32_t *samples, volatile uint32_t *timestamps) {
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
    dma_channel_configure(time_chan, &time_cfg, timestamps, &timer_hw->timerawl, 1, false);

    // Sample channel: Runs right after timer channel
    dma_channel_config sample_cfg = dma_channel_get_default_config(sample_chan);
    channel_config_set_transfer_data_size(&sample_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&sample_cfg, false);
    channel_config_set_write_increment(&sample_cfg, true);
    channel_config_set_ring(&sample_cfg, true, DMA_RING_SIZE_BITS);
    channel_config_set_dreq(&sample_cfg, DREQ_FORCE);
    channel_config_set_chain_to(&sample_cfg, time_chan);
    dma_channel_configure(sample_chan, &sample_cfg, samples, &pio->rxf[sm], 1, false);

    dma_channel_start(sample_chan);
}

/**
 * @brief Initialize every sample line's state machine and its DMA channels. The SMs are left
 * disabled so they can be started in sync.
 *
 * @param pio
 * @param offset Program offset of adc_sample in the PIO's instruction memory
 * @param sclk_hz
 * @return Mask of the initialized state machines
 */
uint setup_sample_lines(PIO pio, uint offset, uint sclk_hz) {
    uint sm_mask = 0;
    for (uint i = 0; i < NUM_SAMPLE_LINES; i++) {
        const sample_line_config_t *line = &sample_lines[i];
        if (line->primary) {
            pio_adc_primary_init(pio, line->sm, offset, line->sclk, line->cs, line->sdo, sclk_hz);
        }
        else {
            pio_adc_secondary_init(pio, line->sm, offset, line->sclk, line->cs, line->sdo, sclk_hz);
        }
        setup_dma(pio, line->sm, dma_samples[i], dma_timestamps[i]);
        sm_mask |= 1u << line->sm;
    }
    return sm_mask;
}

int main() {
    watchdog_enable(5000, true);
    stdio_init_all();
    printf("%s\n", FULL_BUILD_TAG);

    PIO pio = pio0;
    uint sclk_hz = 32000000;  // 32 Mhz
    uint offset = pio_add_program(pio, &adc_sample_program);
    uint sm_mask = setup_sample_lines(pio, offset, sclk_hz);
    pio_enable_sm_mask_in_sync(pio, sm_mask);

    while (true) {
        watchdog_update();
        if (time_reached(print_sample_time)) {
            pio_set_sm_mask_enabled(pio, 0x0F, false);
            print_sample_time = make_timeout_time_ms(PRINT_SAMPLE_TIME_MS);
            for (uint line = 0; line < NUM_SAMPLE_LINES; line++) {
                for (int i = 1; i < DMA_RING_ENTRIES; i++) {
                    float volt = (dma_samples[line][i] / (ADC_MAX * 1.0)) * V_MAX;
                    printf("Sample line %u Voltage: %.2f, Time: %lu\n", line, volt, dma_timestamps[line][i]);
                }
            }
            pio_set_sm_mask_enabled(pio, 0x0F, true);
        }
    }

    return 0;
}
