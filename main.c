/**
 * main.c – YD-RP2040 SDR Streaming Firmware (rtl_tcp compatible)
 *
 * ┌────────────────────────────────────────────────────────────────────────┐
 * │ GPIO 26 (ADC ch0 = I) ──┐                                             │
 * │                          ├──► ADC round-robin FIFO                     │
 * │ GPIO 27 (ADC ch1 = Q) ──┘         │                                   │
 * │                               DMA (DREQ_ADC)                           │
 * │                                   │                                    │
 * │                           4-slot ring buffer                            │
 * │                          [I,Q,I,Q,I,Q, …]                              │
 * │                                   │                                    │
 * │                     main loop → USB Bulk IN → host                     │
 * └────────────────────────────────────────────────────────────────────────┘
 *
 * Wire-format : interleaved uint8 I/Q pairs, ADC centred at 128
 *               exactly matching rtl_tcp / rtl-sdr wire format.
 *
 * Sample rate : 500,000 sps total ÷ 2 channels = 250,000 I/Q sps
 *               → 250 kHz of usable bandwidth (Nyquist)
 *               → host reports 250,000 to rtl_tcp clients
 *
 * The host-side sdr_host.py implements the full rtl_tcp protocol so
 * GQRX, SDR++, SDRangel, CubicSDR, SDR# and GNU Radio all work with
 * the device string:  rtl_tcp=127.0.0.1:1234
 *
 * Hardware connections:
 *   GPIO 26 – ADC channel 0 (I input)   ← connect I from QSD / LPF
 *   GPIO 27 – ADC channel 1 (Q input)   ← connect Q from QSD / LPF
 *
 *   If you only have a single-ended input (no QSD front-end), wire
 *   GPIO 26 to your signal and leave GPIO 27 at VREF/2 (1.65 V).
 *   The result is a real-signal SDR with a mirrored spectrum, identical
 *   in capability to an RTL-SDR in direct-sampling mode.
 *
 * Build:
 *   export PICO_SDK_PATH=~/pico-sdk
 *   mkdir build && cd build
 *   cmake -DPICO_BOARD=vcc_gnd_yd_rp2040 ..
 *   make -j$(nproc)
 *   cp sdr_stream.uf2 /run/media/$USER/RPI-RP2/
 */

#include <string.h>
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "tusb.h"

// ── YD-RP2040 board pins (from vcc_gnd_yd_rp2040.h) ─────────────────────
#define PIN_WS2812    PICO_DEFAULT_WS2812_PIN   // GPIO 23 – neopixel
#define PIN_LED       PICO_DEFAULT_LED_PIN       // GPIO 25 – green LED

// ADC pin assignments – use both channels for true I/Q
#define PIN_ADC_I     26    // ADC channel 0 → I (in-phase)
#define PIN_ADC_Q     27    // ADC channel 1 → Q (quadrature)
#define ADC_CHAN_I     0
#define ADC_CHAN_Q     1

// ── Ring-buffer parameters ────────────────────────────────────────────────
//
// Each slot holds SAMPLE_BUFFER_SIZE bytes.  With round-robin I/Q, the
// buffer is already interleaved: [I0, Q0, I1, Q1, …]
//
// 4 slots × 2048 bytes each = ~8 kB total RAM
// Slot fill time: 2048 bytes ÷ 500,000 B/s ≈ 4.1 ms
// Total headroom: ~16.4 ms before DMA laps USB sender
//
#define SAMPLE_BUFFER_COUNT   4
#define SAMPLE_BUFFER_SIZE    2048   // must be even (I/Q pairs)

static uint8_t ring_buf[SAMPLE_BUFFER_COUNT][SAMPLE_BUFFER_SIZE];

// Unbounded indices – wrap via (idx % SAMPLE_BUFFER_COUNT).
// prod: written only in DMA ISR
// cons: written only in main loop
static volatile uint32_t prod     = 0;
static volatile uint32_t cons     = 0;
static volatile uint32_t overruns = 0;

static int dma_chan_adc = -1;

// ── DMA completion ISR ────────────────────────────────────────────────────
//
// Fires every ~4.1 ms when SAMPLE_BUFFER_SIZE bytes have been DMA'd from
// the ADC FIFO into the current ring slot.  Advances the producer pointer
// and immediately re-arms DMA into the next slot.
//
static void __isr adc_dma_isr(void) {
    dma_channel_acknowledge_irq0(dma_chan_adc);

    uint32_t p    = prod + 1;
    uint32_t used = p - cons;

    if (used > SAMPLE_BUFFER_COUNT) {
        // All slots full – discard oldest to keep DMA alive.
        overruns++;
        cons++;   // atomic on Cortex-M0+
    }

    prod = p;

    // Immediately re-arm into the next ring slot.
    dma_channel_set_write_addr(
        dma_chan_adc,
        ring_buf[prod % SAMPLE_BUFFER_COUNT],
        true
    );
}

// ── ADC + DMA initialisation ──────────────────────────────────────────────
static void adc_dma_init(void) {
    // Enable both ADC input pins.
    adc_gpio_init(PIN_ADC_I);
    adc_gpio_init(PIN_ADC_Q);

    adc_init();

    // Round-robin mode: sample ch0 (I) then ch1 (Q) alternately.
    // adc_set_round_robin() takes a bitmask of channels to rotate through.
    adc_set_round_robin((1u << ADC_CHAN_I) | (1u << ADC_CHAN_Q));

    // Start at channel 0 (I).
    adc_select_input(ADC_CHAN_I);

    // FIFO: enabled, DMA dreq, 1-entry threshold, no error bit, byte-shift.
    // byte_shift=true → right-shifts 12-bit result by 4 → 8-bit sample.
    // The 8-bit ADC output:  0x00 = 0 V,  0x80 = 1.65 V (= DC zero for
    // rtl_tcp purposes),  0xFF = 3.3 V.  This matches the rtl_tcp wire
    // format exactly: 128 = 0, 0 = −1, 255 = +1.
    adc_fifo_setup(true, true, 1, false, true);

    // Divisor 0 → 48 MHz / 96 cycles = 500,000 total conversions/s.
    // With 2 channels in round-robin that is 250,000 I/Q pairs/s.
    adc_set_clkdiv(0.0f);

    adc_fifo_drain();

    // ── DMA channel ──────────────────────────────────────────────────────
    dma_chan_adc = dma_claim_unused_channel(true);

    dma_channel_config cfg = dma_channel_get_default_config(dma_chan_adc);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_dreq(&cfg, DREQ_ADC);

    dma_channel_configure(
        dma_chan_adc,
        &cfg,
        ring_buf[0],
        &adc_hw->fifo,
        SAMPLE_BUFFER_SIZE,
        false
    );

    dma_channel_set_irq0_enabled(dma_chan_adc, true);
    irq_set_exclusive_handler(DMA_IRQ_0, adc_dma_isr);
    irq_set_enabled(DMA_IRQ_0, true);

    // Arm DMA, then start ADC free-running.
    dma_channel_start(dma_chan_adc);
    adc_run(true);
}

// ── USB write helper ──────────────────────────────────────────────────────
static bool usb_stream_buffer(const uint8_t *data, uint32_t len) {
    uint32_t sent = 0;
    while (sent < len) {
        if (!tud_vendor_mounted()) return false;
        uint32_t avail = tud_vendor_write_available();
        if (avail == 0) {
            tud_task();
            continue;
        }
        uint32_t chunk = (len - sent < avail) ? (len - sent) : avail;
        sent += tud_vendor_write(data + sent, chunk);
    }
    tud_vendor_flush();
    return true;
}

// ── main ──────────────────────────────────────────────────────────────────
int main(void) {
    // ── 1. Silence the WS2812 RGB LED on GPIO 23 ─────────────────────────
    //
    // The neopixel uses an 800 kHz NRZ signal.  Even when undriven, the pin
    // can float and couple HF edges through the PCB supply rail into the ADC.
    // Driving it LOW before any other init ensures a quiet GPIO state.
    //
    gpio_init(PIN_WS2812);
    gpio_set_dir(PIN_WS2812, GPIO_OUT);
    gpio_put(PIN_WS2812, 0);

    // ── 2. Status LED (GPIO 25) ───────────────────────────────────────────
    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);
    gpio_put(PIN_LED, 0);

    // ── 3. USB device stack ───────────────────────────────────────────────
    tusb_init();

    // ── 4. ADC round-robin + DMA ──────────────────────────────────────────
    adc_dma_init();

    // ── 5. Main streaming loop ────────────────────────────────────────────
    while (true) {
        tud_task();

        if (!tud_vendor_mounted()) continue;

        // Drain every completed DMA slot over USB in order.
        // The buffer is already in interleaved I/Q format because the ADC
        // hardware alternates between channels automatically.
        while (cons != prod) {
            const uint8_t *buf = ring_buf[cons % SAMPLE_BUFFER_COUNT];
            if (!usb_stream_buffer(buf, SAMPLE_BUFFER_SIZE)) break;
            cons++;
        }
    }
}

// ── TinyUSB callbacks ─────────────────────────────────────────────────────
void tud_mount_cb(void)                    { gpio_put(PIN_LED, 1); }
void tud_umount_cb(void)                   { gpio_put(PIN_LED, 0); }
void tud_suspend_cb(bool remote_wakeup_en) { (void)remote_wakeup_en; }
void tud_resume_cb(void)                   { gpio_put(PIN_LED, 1); }
