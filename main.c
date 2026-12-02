// CHUNK - 4-voice WAV player for Eurorack (Raspberry Pi Pico 2 + PCM5102A)
// https://polykit.rocks/chunk
// License: CC BY-NC-SA 4.0, see LICENSE.txt
//
// core0: triggers, gates, button, pots/CV, LEDs and the audio mixer
// core1: SD card. Keeps one sample slot per voice (head + tail of the WAV cached in RAM, file kept
//        open) and streams the rest of every playing voice, most-starved voice first.
//
// A trigger never waits for the SD card: core0 copies the cached head (or the reversed tail for REV)
// straight into the voice's ring buffer and the voice is audible in the next audio buffer. core1 then
// continues streaming from the file behind it.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pico/multicore.h"
#include "pico/mutex.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "pico/audio_i2s.h"
#include "ff.h"
#include "sd_card.h"

#define NUM_TRIGGERS 4

// ---------------------------------------------------------------- pins (CHUNK hardware, see TODO.md)
// TRIG1-4 inputs: 10k series + BAT48 clamps, active HIGH. The jack switch grounds the input when unplugged;
// with a cable in, the internal pull-down holds it low (only usable with the E9 workaround, see gpio_read_e9()).
const uint TRIGGER_PINS[NUM_TRIGGERS] = {10, 11, 12, 13};
const uint ADC_BANK_PIN = 26;     // ADC0, BANK pot + CV
const uint ADC_PITCH_L_PIN = 27;  // ADC1, PITCH A pot + CV
const uint ADC_PITCH_R_PIN = 28;  // ADC2, PITCH B pot + CV
// SD pins are configured inside sd_card.c
// I2S pins (PCM5102A: SCK tied to GND -> clock from BCK, FMT low -> I2S)
#define I2S_BCLK 0   // LRCLK must be BCLK + 1 (pico-extras audio_i2s)
#define I2S_LRCLK 1
#define I2S_DATA 2
// PCM5102A XSMT soft mute: low = muted (held low at reset by the internal pull-down)
#define DAC_XSMT_PIN 22
// Pico 2 on-board SMPS power-save pin: high = PWM mode, less ripple on 3V3 (DAC and ADC)
#define SMPS_PS_PIN 23
// trigger LEDs, 220R on the controls board. Index = voice: LED1..LED4 (LED1/LED3 swapped on the PCB)
const uint LED_PINS[NUM_TRIGGERS] = {8, 7, 6, 9};
#define LED_FLASH_MS 30
// ALT/MOUNT button: to GND, internal pull-up. Hold = ALT, hold > MOUNT_HOLD_MS = re-mount the SD card
#define BUTTON_PIN 20
#define BUTTON_DEBOUNCE_MS 20
#define MOUNT_HOLD_MS 2000
#define MOUNT_PREVIEW_MS 500   // LEDs start counting up towards MOUNT after this
// ACC / REV gate inputs (same protection as the triggers), sampled at the moment a trigger fires
#define GATE_ACC_PIN 4
#define GATE_REV_PIN 5
#define ACCENT_GAIN 2.0f       // +6 dB for accented hits
#define TRIG_LOCKOUT_US 1000   // per-input re-trigger lockout (rejects edge bounce)
#define TRIG_POLL_US 100       // trigger / gate inputs are polled from a timer IRQ at this interval
#define GATE_WINDOW_US 1000    // ACC / REV count for a hit if they are high at the trigger edge or up to this
                               // much later (a sequencer may set them a little after the trigger).
                               // Adds this much constant latency. Must not exceed TRIG_LOCKOUT_US.

// pots (+CV) on ADC0..2. Primary layer: BANK / PITCH A / PITCH B. ALT layer: START / DECAY A / DECAY B.
enum { POT_BANK = 0, POT_PITCH_A = 1, POT_PITCH_B = 2, NUM_POTS = 3 };   // = ADC input number
#define PICKUP_TOL 60          // ADC counts: a pot takes over its value once it gets this close / crosses it
#define ALT_EDIT_MIN 100       // ADC counts a pot must move while ALT is held to count as an ALT edit
#define DECAY_OFF 0.97f        // pot position above which DECAY is off (sample plays to its end)
#define DECAY_MIN_S 0.01f      // decay time constant range (exponential pot law)
#define DECAY_MAX_S 3.0f
#define ENV_STOP 0.0001f       // -80 dB: a decayed voice is stopped
#define NUM_BANKS 10
#define BANK_SETTLE_MS 60      // BANK must be stable this long before the new bank is loaded

// ---------------------------------------------------------------- audio / streaming
#define SAMPLE_RATE 44100
#define CHANNELS 2
#define FRAME_SIZE_BYTES (2 * CHANNELS) // 16-bit signed per channel
// Small buffers keep trigger-to-sound latency low: 64 frames = 1.45 ms. The producer pool and the
// I2S consumer hold PRODUCER_BUFFERS + CONSUMER_BUFFERS of them, about 5.8 ms worst case.
#define AUDIO_BUFFER_FRAMES 64
#define PRODUCER_BUFFERS 2
#define CONSUMER_BUFFERS 2

// Per voice: ring buffer for playback, plus the cached head / tail of the current bank's sample.
// The cache covers the first HEAD_SAMPLES (~0.28 s): short drum hits play entirely from RAM, longer
// samples get that much time for core1 to catch up from the card. 4 x 80 KB in total.
#define RING_SAMPLES 16384        // power of two (32 KB)
#define HEAD_SAMPLES 12288        // 24 KB
#define TAIL_SAMPLES 12288        // 24 KB, stored reversed (REV starts from here)
#define SD_CHUNK_BYTES 2048       // forward stream read size
#define SD_CHUNK_REV_BYTES 4096   // reverse stream read size (each read needs a backwards seek)
#define SD_CHUNK_MIN_SAMPLES 256  // don't bother reading into less free ring space than this

// WAV header (fallback when the RIFF walk fails)
#define WAV_HEADER_BYTES 44

typedef struct {
    // ---- sample slot: the current bank's file for this voice (written by core1 while !slot_ok)
    FIL file;                  // core1 only
    bool file_open;            // core1 only
    bool slot_ok;              // slot holds a valid sample; core0 may copy from head/tail
    uint32_t data_off;         // PCM data region in the file (bytes)
    uint32_t n;                // number of samples
    uint32_t head_len, tail_len;
    int16_t head[HEAD_SAMPLES];
    int16_t tail[TAIL_SAMPLES];

    // ---- playback (pos: core0, wr/stream: core1 + trigger on core0; all under mutex)
    int16_t ring[RING_SAMPLES];
    uint32_t wr;               // samples written into the ring since the trigger (monotonic)
    uint64_t pos;              // playback position since the trigger, 48.16 fixed point
    bool playing;
    uint32_t gen;              // trigger generation: core1 drops a chunk read for an older trigger
    uint32_t s_next;           // stream: forward = next byte to read, reverse = end of the unread part
    uint32_t s_left;           // stream: bytes still to read from the card
    bool s_rev;

    // per-hit settings, latched at trigger time
    float gain;                // 1.0 = normal, ACCENT_GAIN when ACC was high
    float env;                 // DECAY envelope, 1.0 at the trigger
    uint32_t step;             // playback speed, 16.16 fixed point (0x10000 = 1.0x)
    int delay;                 // frames of the next audio buffer before the hit starts (trigger timing)

    mutex_t mutex;
} voice_t;

static voice_t voices[NUM_TRIGGERS];

// FATFS
static FATFS fs;

// audio format and producer pool
static audio_format_t audio_format = {
    .format = AUDIO_BUFFER_FORMAT_PCM_S16,
    .sample_freq = SAMPLE_RATE,
    .channel_count = CHANNELS
};
static struct audio_buffer_format producer_format;
static struct audio_buffer_pool *producer_pool = NULL;

// SD access handshake: main core sets sd_pause, core1 closes its files and acknowledges with core1_paused
static volatile bool sd_pause = false;
static volatile bool core1_paused = false;
static volatile bool sd_ok = false;
// bank handshake: core0 requests, core1 loads the 4 slots
static volatile int bank_req = 1;
static volatile int bank_loaded = 0;   // 0 = nothing loaded (forces a reload, e.g. after MOUNT)

// UI state
static absolute_time_t led_off_at[NUM_TRIGGERS];
static bool alt_active = false;   // ALT layer (button held)

// controls: stored value per layer [0 = primary, 1 = ALT][pot], 0..4095, with knob pickup
static float pot_val[2][NUM_POTS];
static float pot_smooth[NUM_POTS];
static float pot_snap[NUM_POTS];      // pot position when ALT was pressed
static bool pot_picked[NUM_POTS];
static int pot_side[NUM_POTS];
static int pot_layer = 0;
static int alt_edit_pot = -1;         // last pot turned while ALT is held (LED bar shows its value)
static bool alt_edited = false;       // a pot was turned during this ALT press (cancels MOUNT)
static float decay_coef[2] = {1.0f, 1.0f};   // per-sample envelope factor, [0] voices 1+2, [1] voices 3+4

// forward
void core1_sd_reader(void);
static void voice_trigger(int v, float gain, bool reverse, float start, int delay);
static void inputs_init(void);
static void triggers_process(uint64_t t0, uint64_t t1);
static bool sd_mount(void);
static void do_mount(void);
static void ui_update(void);
static void leds_all(bool on);
static void leds_sweep(void);
static void controls_init(void);
static void controls_update(void);
static int controls_bank(void);
static float controls_start(void);
static void mix_and_submit(void);

// bank change feedback: the new bank number (1..10, as returned by controls_bank) is shown in binary on the LEDs (LED1 = 1, LED2 = 2,
// LED3 = 4, LED4 = 8) for BANK_SHOW_MS
#define BANK_SHOW_MS 800
static volatile int bank_show_val = 0;
static absolute_time_t bank_show_until;

/*
 * RP2350 erratum E9: a Bank 0 pad with its input buffer enabled latches at ~2 V once it has been
 * high, unless something pulls it down harder than ~8k. The trigger/gate inputs only see the source
 * through 10k, so they would stick high after the first pulse, and the internal pull-down could not
 * pull them back. Workaround: keep the input buffer off and enable it only for the moment of the read.
 * With the buffer off the internal pull-down works, so it holds an open input low (a patch cable with
 * nothing on the other end no longer floats into false triggers). A gate through the 10k series
 * resistor still reads high (~2.75 V against the ~50k pull-down).
 */
static inline bool gpio_read_e9(uint pin) {
    gpio_set_input_enabled(pin, true);
    busy_wait_at_least_cycles(30);          // let the input synchroniser settle
    bool v = gpio_get(pin);
    gpio_set_input_enabled(pin, false);
    return v;
}

// ================================================================== core0: trigger inputs
/*
 * Trigger and gate inputs. GPIO edge interrupts can't be used: with the E9 workaround the input
 * buffers are off between reads, so the pads never see an edge. Instead a hardware timer IRQ polls
 * all six inputs every TRIG_POLL_US and timestamps each rising trigger edge. ACC and REV are
 * collected from the edge until GATE_WINDOW_US later, then the hit is handed to the mixer. The mixer then starts the hit at the matching frame of the next audio buffer, so the
 * timing is accurate to the poll interval instead of the audio buffer (1.45 ms).
 */
typedef struct {
    uint64_t t;          // time of the rising edge (us)
    bool acc, rev;       // gate levels at that moment
} trig_event_t;

static volatile trig_event_t trig_ev[NUM_TRIGGERS];
static volatile uint32_t trig_ev_count[NUM_TRIGGERS];   // incremented by the IRQ per new event
static volatile uint32_t in_levels;                     // T1..T4, ACC, REV (bits 0..5), for debugging
static repeating_timer_t input_timer;

static bool input_poll(repeating_timer_t *rt) {
    (void)rt;
    static bool prev[NUM_TRIGGERS];
    static uint64_t last[NUM_TRIGGERS];
    static trig_event_t pend[NUM_TRIGGERS];   // hit whose ACC / REV window is still open
    static bool pending[NUM_TRIGGERS];
    uint64_t now = time_us_64();
    bool acc = gpio_read_e9(GATE_ACC_PIN);
    bool rev = gpio_read_e9(GATE_REV_PIN);
    uint32_t levels = (uint32_t)acc << 4 | (uint32_t)rev << 5;
    for (int i = 0; i < NUM_TRIGGERS; ++i) {
        // collect ACC / REV during the window, then hand the hit to the mixer
        if (pending[i]) {
            pend[i].acc |= acc;
            pend[i].rev |= rev;
            if (now - pend[i].t >= GATE_WINDOW_US) {
                trig_ev[i].t = pend[i].t;
                trig_ev[i].acc = pend[i].acc;
                trig_ev[i].rev = pend[i].rev;
                trig_ev_count[i]++;
                pending[i] = false;
            }
        }
        bool level = gpio_read_e9(TRIGGER_PINS[i]);
        levels |= (uint32_t)level << i;
        // active HIGH, rising edge only (a held gate plays the sample once)
        if (level && !prev[i] && now - last[i] > TRIG_LOCKOUT_US) {
            last[i] = now;
            pend[i].t = now;
            pend[i].acc = acc;
            pend[i].rev = rev;
            pending[i] = true;
        }
        prev[i] = level;
    }
    in_levels = levels;
    return true;
}

static void inputs_init(void) {
    // TRIG1-4, ACC, REV: the jack switch grounds them when unplugged, the pull-down holds an open cable low
    const uint pins[NUM_TRIGGERS + 2] = {TRIGGER_PINS[0], TRIGGER_PINS[1], TRIGGER_PINS[2], TRIGGER_PINS[3],
                                         GATE_ACC_PIN, GATE_REV_PIN};
    for (int i = 0; i < NUM_TRIGGERS + 2; ++i) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_IN);
        gpio_pull_down(pins[i]);
        gpio_set_input_enabled(pins[i], false);   // E9, see gpio_read_e9()
    }
    // negative interval: fixed period from start to start, independent of the callback's run time
    add_repeating_timer_us(-TRIG_POLL_US, input_poll, NULL, &input_timer);
}

/*
 * Start the voices triggered since the last audio buffer. t0..t1 is the time span since the previous
 * buffer was mixed; a hit due at t0 + x (edge + GATE_WINDOW_US) is placed x/(t1-t0) into the buffer
 * being mixed now (constant latency instead of up to one buffer of jitter).
 */
static void triggers_process(uint64_t t0, uint64_t t1) {
    static uint32_t seen[NUM_TRIGGERS];
    for (int i = 0; i < NUM_TRIGGERS; ++i) {
        if (trig_ev_count[i] == seen[i]) continue;
        uint32_t irq = save_and_disable_interrupts();   // the IRQ must not update the event mid-copy
        seen[i] = trig_ev_count[i];
        trig_event_t ev = {trig_ev[i].t, trig_ev[i].acc, trig_ev[i].rev};
        restore_interrupts(irq);

        int delay = 0;
        uint64_t due = ev.t + GATE_WINDOW_US;
        if (t1 > t0 && due > t0) {
            delay = (int)((due - t0) * AUDIO_BUFFER_FRAMES / (t1 - t0));
            if (delay > AUDIO_BUFFER_FRAMES - 1) delay = AUDIO_BUFFER_FRAMES - 1;
        }
        gpio_put(LED_PINS[i], 1);
        led_off_at[i] = make_timeout_time_ms(LED_FLASH_MS);
        voice_trigger(i, ev.acc ? ACCENT_GAIN : 1.0f, ev.rev, controls_start(), delay);
    }
}

static void print_greeting(void) {
    printf("CHUNK 4-voice WAV player v%s - polykit.rocks/chunk\n", CHUNK_VERSION);
}

int main() {
    stdio_init_all();

    // DAC muted until audio is running (avoids power-on pops)
    gpio_init(DAC_XSMT_PIN);
    gpio_set_dir(DAC_XSMT_PIN, GPIO_OUT);
    gpio_put(DAC_XSMT_PIN, 0);

    print_greeting();

    // SMPS in PWM mode: cleaner 3V3 for the DAC and the ADC
    gpio_init(SMPS_PS_PIN);
    gpio_set_dir(SMPS_PS_PIN, GPIO_OUT);
    gpio_put(SMPS_PS_PIN, 1);

    // LEDs
    for (int i = 0; i < NUM_TRIGGERS; ++i) {
        gpio_init(LED_PINS[i]);
        gpio_set_dir(LED_PINS[i], GPIO_OUT);
        gpio_set_drive_strength(LED_PINS[i], GPIO_DRIVE_STRENGTH_12MA);
        gpio_put(LED_PINS[i], 0);
        led_off_at[i] = get_absolute_time();
    }

    // ALT/MOUNT button: active low
    gpio_init(BUTTON_PIN);
    gpio_set_dir(BUTTON_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_PIN);

    // ADC setup (bank selector on ADC0, pitch controls on ADC1 and ADC2)
    adc_init();
    adc_gpio_init(ADC_BANK_PIN);
    adc_gpio_init(ADC_PITCH_L_PIN);
    adc_gpio_init(ADC_PITCH_R_PIN);
    controls_init();
    bank_req = controls_bank();

    // voices
    for (int i = 0; i < NUM_TRIGGERS; ++i) {
        voice_t *vc = &voices[i];
        vc->file_open = false;
        vc->slot_ok = false;
        vc->playing = false;
        vc->wr = 0;
        vc->pos = 0;
        vc->gen = 0;
        vc->s_left = 0;
        vc->gain = 1.0f;
        vc->env = 1.0f;
        vc->step = 0x10000;
        vc->delay = 0;
        mutex_init(&vc->mutex);
    }

    leds_sweep();

    // init sd card. Not fatal: without a card the module still runs (LEDs, gates), insert one and
    // hold ALT/MOUNT for 2 s to mount it.
    sd_ok = sd_mount();
    if (!sd_ok) {
        printf("No SD card / mount failed - hold ALT/MOUNT to retry\n");
        for (int k = 0; k < 3; ++k) { leds_all(true); sleep_ms(150); leds_all(false); sleep_ms(150); }
    }

    // start core1: loads the bank and streams
    multicore_launch_core1(core1_sd_reader);

    // audio: small producer + consumer buffers for low latency
    producer_format.format = &audio_format;
    producer_format.sample_stride = FRAME_SIZE_BYTES;
    producer_pool = audio_new_producer_pool(&producer_format, PRODUCER_BUFFERS, AUDIO_BUFFER_FRAMES);

    struct audio_i2s_config i2s_cfg = {
        .data_pin = I2S_DATA,
        .clock_pin_base = I2S_BCLK, // uses BCLK @ base and LRCLK at base+1
        .dma_channel = 0,
        .pio_sm = 0
    };
    audio_i2s_setup(&audio_format, &i2s_cfg);
    audio_i2s_connect_extra(producer_pool, false, CONSUMER_BUFFERS, AUDIO_BUFFER_FRAMES, NULL);
    audio_i2s_set_enabled(true);
    gpio_put(DAC_XSMT_PIN, 1);  // unmute the DAC now that I2S clocks are running

    // trigger / gate inputs: polled from a timer IRQ from now on
    inputs_init();

    printf("Audio started. Ready.\n");

    // main loop: one pass per audio buffer (1.45 ms). take_audio_buffer() blocks until a buffer is free,
    // which paces the loop. Triggers are handled in mix_and_submit(), at their exact position in the buffer.
    absolute_time_t last_ctl_update = get_absolute_time();

    while (1) {
        absolute_time_t now = get_absolute_time();

#if CHUNK_DEBUG
        // report trigger / gate input levels whenever they change
        {
            static uint32_t in_prev = 0xffffffff;
            uint32_t in = in_levels;
            if (in != in_prev) {
                DBG("in: T1 %d T2 %d T3 %d T4 %d ACC %d REV %d\n", (int)(in & 1), (int)((in >> 1) & 1),
                    (int)((in >> 2) & 1), (int)((in >> 3) & 1), (int)((in >> 4) & 1), (int)((in >> 5) & 1));
                in_prev = in;
            }
        }
#endif

        // USB serial: the startup messages are gone before a terminal is open, so greet every new connection
        static bool usb_was_connected = false;
        bool usb_connected = stdio_usb_connected();
        if (usb_connected && !usb_was_connected) {
            print_greeting();
            printf("SD card %s, bank %d\n", sd_ok ? "mounted" : "not mounted", bank_req);
        }
        usb_was_connected = usb_connected;

        // button (ALT / MOUNT) and LEDs
        ui_update();

        // pots / CV, both layers (every ~10ms)
        if (absolute_time_diff_us(last_ctl_update, now) > 10000) {
            controls_update();
            last_ctl_update = now;
        }

        mix_and_submit();
    }
    return 0;
}

// ================================================================== core0: trigger
/*
 * Start a voice. Runs on core0 and never touches the card: the part of the sample that is cached in
 * RAM (head, or reversed tail for REV) is copied into the ring right away, core1 streams the rest.
 * START skips into the sample (from the end when reversed).
 */
static void voice_trigger(int v, float gain, bool reverse, float start, int delay) {
    voice_t *vc = &voices[v];
    mutex_enter_blocking(&vc->mutex);
    vc->gen++;
    vc->wr = 0;
    vc->pos = 0;
    vc->s_left = 0;
    vc->playing = false;
    if (!vc->slot_ok || vc->n < 2) {
        mutex_exit(&vc->mutex);
        DBG("trig %d: no sample loaded (slot_ok %d, n %lu)\n", v + 1, vc->slot_ok, (unsigned long)vc->n);
        return;   // no sample for this voice in the current bank (or bank still loading)
    }

    uint32_t n = vc->n;
    uint32_t skip = (uint32_t)(start * (float)n);
    if (skip > n - 2) skip = n - 2;

    const int16_t *cache = reverse ? vc->tail : vc->head;
    uint32_t cache_len = reverse ? vc->tail_len : vc->head_len;
    uint32_t k = 0;
    if (skip < cache_len) {
        k = cache_len - skip;
        if (k > RING_SAMPLES) k = RING_SAMPLES;
        memcpy(vc->ring, cache + skip, k * sizeof(int16_t));
    }
    vc->wr = k;

    // the stream continues right behind the cached part
    uint32_t done = skip + k;                       // samples covered (from the start, or from the end)
    vc->s_rev = reverse;
    vc->s_left = (n - done) * 2;
    vc->s_next = reverse ? vc->data_off + (n - done) * 2   // end of the unread region
                         : vc->data_off + done * 2;        // next byte to read
    vc->gain = gain;
    vc->env = 1.0f;
    vc->delay = delay;
    vc->playing = true;
    mutex_exit(&vc->mutex);
    DBG("trig %d: gain %.1f%s start %.2f, %lu samples, %lu cached\n", v + 1, gain, reverse ? " REV" : "",
        start, (unsigned long)n, (unsigned long)k);
}

// ================================================================== core1: SD card
/*
 * Find the PCM data of a WAV file: walks the RIFF chunks (editors often put LIST/bext/cue chunks
 * before or after the audio). Falls back to the plain 44-byte header layout.
 */
static void wav_find_data(FIL *f, uint32_t *offset, uint32_t *size) {
    uint32_t fsize = f_size(f);
    *offset = WAV_HEADER_BYTES;
    *size = fsize > WAV_HEADER_BYTES ? fsize - WAV_HEADER_BYTES : 0;

    uint8_t h[12];
    UINT br;
    if (f_lseek(f, 0) != FR_OK || f_read(f, h, 12, &br) != FR_OK || br != 12) return;
    if (memcmp(h, "RIFF", 4) != 0 || memcmp(h + 8, "WAVE", 4) != 0) return;
    uint32_t pos = 12;
    while (pos + 8 <= fsize) {
        uint8_t c[8];
        if (f_lseek(f, pos) != FR_OK || f_read(f, c, 8, &br) != FR_OK || br != 8) return;
        uint32_t len = c[4] | (c[5] << 8) | (c[6] << 16) | ((uint32_t)c[7] << 24);
        if (memcmp(c, "data", 4) == 0) {
            *offset = pos + 8;
            *size = (len <= fsize - *offset) ? len : fsize - *offset;
            return;
        }
        pos += 8 + len + (len & 1);   // chunks are padded to even length
    }
}

static void reverse_samples(int16_t *s, uint32_t count) {
    if (count < 2) return;
    for (uint32_t a = 0, b = count - 1; a < b; ++a, --b) {
        int16_t t = s[a]; s[a] = s[b]; s[b] = t;
    }
}

static void close_slot(int v) {
    voice_t *vc = &voices[v];
    mutex_enter_blocking(&vc->mutex);
    vc->slot_ok = false;
    vc->s_left = 0;          // a playing voice finishes what is already in its ring
    mutex_exit(&vc->mutex);
    if (vc->file_open) {
        f_close(&vc->file);
        vc->file_open = false;
    }
}

/*
 * Load voice v's sample of the given bank: open the file (kept open for streaming), find the data,
 * read the head and the (reversed) tail into RAM.
 */
static void load_slot(int v, int bank) {
    voice_t *vc = &voices[v];
    close_slot(v);

    char path[48];
    snprintf(path, sizeof(path), "0:/samples/bank%d/t%d.wav", bank, v + 1);
    if (f_open(&vc->file, path, FA_READ) != FR_OK) {
        printf("bank %d voice %d: %s not found\n", bank, v + 1, path);
        return;
    }
    vc->file_open = true;

    uint32_t data_off, data_len;
    wav_find_data(&vc->file, &data_off, &data_len);
    uint32_t n = data_len / 2;
    uint32_t hl = n < HEAD_SAMPLES ? n : HEAD_SAMPLES;
    uint32_t tl = n < TAIL_SAMPLES ? n : TAIL_SAMPLES;
    UINT br = 0;

    // slot_ok is false here, so core0 does not read head/tail while they are being filled
    if (f_lseek(&vc->file, data_off) != FR_OK ||
        f_read(&vc->file, vc->head, hl * 2, &br) != FR_OK || br != hl * 2) return;
    if (f_lseek(&vc->file, data_off + (n - tl) * 2) != FR_OK ||
        f_read(&vc->file, vc->tail, tl * 2, &br) != FR_OK || br != tl * 2) return;
    reverse_samples(vc->tail, tl);

    mutex_enter_blocking(&vc->mutex);
    vc->data_off = data_off;
    vc->n = n;
    vc->head_len = hl;
    vc->tail_len = tl;
    vc->slot_ok = true;
    mutex_exit(&vc->mutex);
    printf("bank %d voice %d: %s, %lu samples%s\n", bank, v + 1, path, (unsigned long)n,
           n <= HEAD_SAMPLES ? " (in RAM)" : "");
}

/*
 * Stream one chunk for the voice that needs it most (least audio buffered). Returns false when no
 * voice needs data.
 */
static bool stream_one_chunk(void) {
    static int16_t tmp[SD_CHUNK_REV_BYTES / 2];
    int best = -1;
    uint32_t best_buffered = 0xFFFFFFFF;

    for (int v = 0; v < NUM_TRIGGERS; ++v) {
        voice_t *vc = &voices[v];
        mutex_enter_blocking(&vc->mutex);
        if (vc->playing && vc->s_left > 0 && vc->file_open) {
            uint32_t buffered = vc->wr - (uint32_t)(vc->pos >> 16);
            if (RING_SAMPLES - buffered >= SD_CHUNK_MIN_SAMPLES && buffered < best_buffered) {
                best = v;
                best_buffered = buffered;
            }
        }
        mutex_exit(&vc->mutex);
    }
    if (best < 0) return false;

    voice_t *vc = &voices[best];
    mutex_enter_blocking(&vc->mutex);
    uint32_t gen = vc->gen;
    uint32_t next = vc->s_next, left = vc->s_left;
    bool rev = vc->s_rev;
    uint32_t free_bytes = (RING_SAMPLES - (vc->wr - (uint32_t)(vc->pos >> 16))) * 2;
    mutex_exit(&vc->mutex);

    uint32_t nb = rev ? SD_CHUNK_REV_BYTES : SD_CHUNK_BYTES;
    if (nb > free_bytes) nb = free_bytes;
    if (nb > left) nb = left;
    nb &= ~1u;
    if (nb == 0) return false;

    uint32_t off = rev ? next - nb : next;
    UINT br = 0;
    if (f_tell(&vc->file) != off) f_lseek(&vc->file, off);
    FRESULT r = f_read(&vc->file, tmp, nb, &br);
    if (r != FR_OK || br != nb) {
        // read error: end this voice's stream, it plays out what it has
        mutex_enter_blocking(&vc->mutex);
        if (vc->gen == gen) vc->s_left = 0;
        mutex_exit(&vc->mutex);
        return true;
    }
    uint32_t cnt = nb / 2;
    if (rev) reverse_samples(tmp, cnt);

    mutex_enter_blocking(&vc->mutex);
    if (vc->gen == gen && vc->playing) {    // drop the chunk if the voice was re-triggered meanwhile
        uint32_t w = vc->wr & (RING_SAMPLES - 1);
        uint32_t first = RING_SAMPLES - w;
        if (first > cnt) first = cnt;
        memcpy(&vc->ring[w], tmp, first * 2);
        if (cnt > first) memcpy(vc->ring, tmp + first, (cnt - first) * 2);
        vc->wr += cnt;
        vc->s_next = rev ? next - nb : next + nb;
        vc->s_left = left - nb;
    }
    mutex_exit(&vc->mutex);
    return true;
}

void core1_sd_reader() {
    printf("Core1 SD reader started.\n");
    int load_next = 0;     // voice slot to load next while a bank change is in progress
    int loading_bank = 0;
    for (;;) {
        // MOUNT in progress: close everything, stay off the card until the main core is done
        if (sd_pause) {
            for (int v = 0; v < NUM_TRIGGERS; ++v) close_slot(v);
            bank_loaded = 0;
            loading_bank = 0;
            core1_paused = true;
            while (sd_pause) tight_loop_contents();
            core1_paused = false;
        }
        if (!sd_ok) {
            sleep_ms(5);
            continue;
        }

        // bank change: load one slot per pass, so playing voices keep streaming in between
        int want = bank_req;
        if (want != bank_loaded) {
            if (want != loading_bank) {
                loading_bank = want;
                load_next = 0;
            }
            load_slot(load_next, want);
            if (++load_next == NUM_TRIGGERS) bank_loaded = want;
            continue;
        }

        if (!stream_one_chunk()) sleep_us(200);
    }
}

// ================================================================== core0: mixer
/*
 * Mix one audio buffer: voices 1+2 -> left (OUT A), voices 3+4 -> right (OUT B).
 * Each voice is processed for the whole buffer under one mutex hold (core1 only needs the mutex
 * briefly to append a chunk). Linear interpolation for the pitch, DECAY envelope, accent gain.
 */
static void mix_and_submit(void) {
    struct audio_buffer *buf = take_audio_buffer(producer_pool, true);
    if (!buf) return;

    // triggers since the previous buffer, placed at their position within this one
    static uint64_t t_prev = 0;
    uint64_t t_now = time_us_64();
    triggers_process(t_prev, t_now);
    t_prev = t_now;

    int16_t *out = (int16_t *)buf->buffer->bytes;
    const int frames = AUDIO_BUFFER_FRAMES;
    int32_t mix[2][AUDIO_BUFFER_FRAMES];
    memset(mix, 0, sizeof(mix));

    for (int v = 0; v < NUM_TRIGGERS; ++v) {
        voice_t *vc = &voices[v];
        int ch = v < 2 ? 0 : 1;
        float coef = decay_coef[ch];
        mutex_enter_blocking(&vc->mutex);
        if (vc->playing) {
            int f0 = vc->delay;
            vc->delay = 0;
            for (int f = f0; f < frames; ++f) {
                uint32_t idx = (uint32_t)(vc->pos >> 16);
                if (idx + 1 >= vc->wr) {
                    // no data yet: either the stream is behind (wait) or the sample is over
                    if (vc->s_left == 0) vc->playing = false;
                    break;
                }
                int32_t s0 = vc->ring[idx & (RING_SAMPLES - 1)];
                int32_t s1 = vc->ring[(idx + 1) & (RING_SAMPLES - 1)];
                int32_t frac = (int32_t)(vc->pos & 0xFFFF);
                int32_t s = s0 + (((s1 - s0) * frac) >> 16);
                mix[ch][f] += (int32_t)((float)s * vc->gain * vc->env);
                vc->pos += vc->step;

                // DECAY envelope: exponential fade from the trigger, voice stops at -80 dB
                if (coef < 1.0f) {
                    vc->env *= coef;
                    if (vc->env < ENV_STOP) {
                        vc->playing = false;
                        vc->s_left = 0;
                        break;
                    }
                }
            }
        }
        mutex_exit(&vc->mutex);
    }

    for (int f = 0; f < frames; ++f) {
        for (int ch = 0; ch < 2; ++ch) {
            int32_t m = mix[ch][f];
            if (m > 32767) m = 32767;
            if (m < -32768) m = -32768;
            out[f * 2 + ch] = (int16_t)m;
        }
    }
    buf->sample_count = frames;
    give_audio_buffer(producer_pool, buf);
}

// ================================================================== SD mount / MOUNT
/*
 * Mount the SD card (FatFs). Only call while core1 is not using the card.
 */
static bool sd_mount(void) {
    sd_card_deinit();
    if (!sd_card_init()) {
        printf("SD card init failed\n");
        return false;
    }
    FRESULT r = f_mount(&fs, "0:", 1);
    if (r != FR_OK) {
        printf("FatFS mount failed (%d)\n", r);
        return false;
    }
    printf("SD card mounted\n");
    return true;
}

/*
 * MOUNT: mute, stop all voices, re-initialise and re-mount the card (card swap), reload the bank, unmute.
 * LEDs: all on while mounting; off = OK, 3 blinks = no card / mount failed.
 */
static void do_mount(void) {
    printf("MOUNT\n");
    gpio_put(DAC_XSMT_PIN, 0);
    leds_all(true);

    for (int i = 0; i < NUM_TRIGGERS; ++i) {
        mutex_enter_blocking(&voices[i].mutex);
        voices[i].playing = false;
        voices[i].s_left = 0;
        voices[i].gen++;
        mutex_exit(&voices[i].mutex);
    }

    // stop core1 and wait until it has closed its files
    sd_pause = true;
    while (!core1_paused) tight_loop_contents();

    f_mount(NULL, "0:", 0);   // unmount
    sd_ok = sd_mount();       // core1 reloads the bank once it resumes (bank_loaded was reset)

    sd_pause = false;
    leds_all(false);
    if (!sd_ok) {
        for (int k = 0; k < 3; ++k) { sleep_ms(150); leds_all(true); sleep_ms(150); leds_all(false); }
    }
    gpio_put(DAC_XSMT_PIN, 1);
}

// power-up animation: one Knight Rider sweep, left to right and back (different from the 3-blink error)
#define SWEEP_STEP_MS 90
static void leds_sweep(void) {
    static const int order[] = {0, 1, 2, 3, 2, 1, 0};   // LED1 (left) .. LED4 (right) .. LED1
    for (unsigned k = 0; k < sizeof(order) / sizeof(order[0]); ++k) {
        for (int i = 0; i < NUM_TRIGGERS; ++i) gpio_put(LED_PINS[i], i == order[k]);
        sleep_ms(SWEEP_STEP_MS);
    }
    leds_all(false);
}

static void leds_all(bool on) {
    for (int i = 0; i < NUM_TRIGGERS; ++i) gpio_put(LED_PINS[i], on);
}

// ================================================================== UI
/*
 * Button + LEDs, called once per audio buffer.
 * - LEDs flash LED_FLASH_MS on each trigger
 * - holding the button = ALT layer (alt_active); turning a knob shows its ALT value as a 1..4 bar
 * - holding without turning a knob: after MOUNT_PREVIEW_MS the LEDs fill up as a countdown, at
 *   MOUNT_HOLD_MS the card is re-mounted (once per press)
 */
static void ui_update(void) {
    static bool raw_prev = false, pressed = false, mount_done = false;
    static absolute_time_t raw_change, press_start;
    absolute_time_t now = get_absolute_time();

    bool raw = !gpio_get(BUTTON_PIN);
    if (raw != raw_prev) {
        raw_prev = raw;
        raw_change = now;
    }
    if (raw != pressed && absolute_time_diff_us(raw_change, now) > BUTTON_DEBOUNCE_MS * 1000) {
        pressed = raw;
        if (pressed) {
            press_start = now;
            mount_done = false;
            alt_edited = false;   // also reset by controls_update(); clear here so a stale flag can't cancel MOUNT
            alt_edit_pot = -1;
        }
    }
    alt_active = pressed;

    // ALT + knob: LEDs show the edited value as a 1..4 bar; turning a knob cancels MOUNT for this press.
    // More LEDs = longer sound: DECAY shows the decay time, START shows how much of the sample is left
    // to play (all on = from the beginning), using the same squared law as controls_start().
    if (pressed && alt_edited && alt_edit_pot >= 0) {
        float x = pot_val[1][alt_edit_pot] / 4095.0f;
        if (alt_edit_pot == POT_BANK) x = 1.0f - controls_start() / 0.9f;
        int n = 1 + (int)(x * 3.999f);
        for (int i = 0; i < NUM_TRIGGERS; ++i) gpio_put(LED_PINS[i], i < n);
        return;
    }

    int64_t held_ms = pressed ? absolute_time_diff_us(press_start, now) / 1000 : 0;
    if (pressed && !mount_done && held_ms >= MOUNT_HOLD_MS) {
        mount_done = true;
        do_mount();
        return;
    }

    if (pressed && !mount_done && held_ms >= MOUNT_PREVIEW_MS) {
        // countdown towards MOUNT: 1..4 LEDs
        int n = 1 + (int)((held_ms - MOUNT_PREVIEW_MS) * NUM_TRIGGERS / (MOUNT_HOLD_MS - MOUNT_PREVIEW_MS));
        for (int i = 0; i < NUM_TRIGGERS; ++i) gpio_put(LED_PINS[i], i < n);
        return;
    }

    if (bank_show_val && !pressed) {
        if (absolute_time_diff_us(now, bank_show_until) > 0) {
            for (int i = 0; i < NUM_TRIGGERS; ++i) gpio_put(LED_PINS[i], (bank_show_val >> i) & 1);
            return;
        }
        bank_show_val = 0;
        leds_all(false);
    }

    for (int i = 0; i < NUM_TRIGGERS; ++i) {
        if (absolute_time_diff_us(now, led_off_at[i]) <= 0) gpio_put(LED_PINS[i], 0);
    }
}

// ================================================================== controls
/*
 * Controls: three pots (with CV) and two layers.
 *   primary: BANK (ADC0), PITCH A (ADC1), PITCH B (ADC2)  - CV modulates these
 *   ALT:     START,       DECAY A,        DECAY B          - while the button is held
 * Knob pickup: when the layer changes, a pot keeps the stored value of the new layer until it is
 * turned to (or across) it, so nothing jumps when ALT is pressed or released.
 */
static void controls_init(void) {
    for (int p = 0; p < NUM_POTS; ++p) {
        adc_select_input(p);
        pot_smooth[p] = pot_val[0][p] = adc_read();
        pot_picked[p] = true;
    }
    pot_val[1][POT_BANK] = 4095.0f;        // START: from the beginning
    pot_val[1][POT_PITCH_A] = 4095.0f;     // DECAY A: off
    pot_val[1][POT_PITCH_B] = 4095.0f;     // DECAY B: off
}

static float decay_to_coef(float val) {
    float x = val / 4095.0f;
    if (x >= DECAY_OFF) return 1.0f;
    float tau = DECAY_MIN_S * powf(DECAY_MAX_S / DECAY_MIN_S, x / DECAY_OFF);
    return expf(-1.0f / (tau * SAMPLE_RATE));
}

static void controls_update(void) {
    int layer = alt_active ? 1 : 0;
    if (layer != pot_layer) {
        for (int p = 0; p < NUM_POTS; ++p) {
            float d = pot_smooth[p] - pot_val[layer][p];
            pot_picked[p] = fabsf(d) < PICKUP_TOL;
            pot_side[p] = d > 0 ? 1 : -1;
            pot_snap[p] = pot_smooth[p];
        }
        if (layer == 1) {
            alt_edited = false;
            alt_edit_pot = -1;
        }
        pot_layer = layer;
    }

    for (int p = 0; p < NUM_POTS; ++p) {
        adc_select_input(p);
        pot_smooth[p] += ((float)adc_read() - pot_smooth[p]) * 0.3f;

        if (layer == 1 && fabsf(pot_smooth[p] - pot_snap[p]) > ALT_EDIT_MIN) {
            alt_edited = true;
            alt_edit_pot = p;
        }
        if (!pot_picked[p]) {
            float d = pot_smooth[p] - pot_val[layer][p];
            if (fabsf(d) < PICKUP_TOL || (d > 0 ? 1 : -1) != pot_side[p]) pot_picked[p] = true;
        }
        if (pot_picked[p]) pot_val[layer][p] = pot_smooth[p];
    }

    // PITCH: 0.5x .. 2.0x, exponential (one octave each way), 1.0x at the centre
    uint32_t step_a = (uint32_t)(65536.0f * exp2f(pot_val[0][POT_PITCH_A] / 4095.0f * 2.0f - 1.0f));
    uint32_t step_b = (uint32_t)(65536.0f * exp2f(pot_val[0][POT_PITCH_B] / 4095.0f * 2.0f - 1.0f));
    for (int i = 0; i < NUM_TRIGGERS; i++) {
        mutex_enter_blocking(&voices[i].mutex);
        voices[i].step = i < 2 ? step_a : step_b;   // voices 1+2 -> OUT A, 3+4 -> OUT B
        mutex_exit(&voices[i].mutex);
    }

    // DECAY: applied live to the playing voices
    decay_coef[0] = decay_to_coef(pot_val[1][POT_PITCH_A]);
    decay_coef[1] = decay_to_coef(pot_val[1][POT_PITCH_B]);

    // BANK: load the new bank once the knob / CV has settled
    static int bank_cand = 0;
    static absolute_time_t bank_cand_since;
    int b = controls_bank();
    absolute_time_t now = get_absolute_time();
    if (b != bank_cand) {
        bank_cand = b;
        bank_cand_since = now;
    } else if (b != bank_req && absolute_time_diff_us(bank_cand_since, now) > BANK_SETTLE_MS * 1000) {
        bank_req = b;
        bank_show_val = b;
        bank_show_until = make_timeout_time_ms(BANK_SHOW_MS);
        printf("bank %d\n", b);
    }
}

// BANK 1..10 (primary layer value; frozen while ALT is held)
static int controls_bank(void) {
    int bank = (int)(pot_val[0][POT_BANK] * NUM_BANKS / 4096.0f) + 1;
    if (bank < 1) bank = 1;
    if (bank > NUM_BANKS) bank = NUM_BANKS;
    return bank;
}

// START 0..0.9 of the sample: fully CW = whole sample, fully CCW = only the last 10%.
// Squared law for finer control near the beginning (CW end).
static float controls_start(void) {
    float x = 1.0f - pot_val[1][POT_BANK] / 4095.0f;
    return 0.9f * x * x;
}
