// Core 1: microphones -> heading (mic_array + tdoa), results go to core 0 through a queue.
// Core 0: USB <-> UART0 bridge (GP0 TX, GP1 RX), plus a heading packet every 100 ms on
//         both UART0 TX and USB (format in link_packet.h). No text is printed anywhere.
#include <cmath>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#include "pico/util/queue.h"
#include "hardware/uart.h"
#include "beacon_template.h"
#include "../src/link_packet.h"
#include "../src/mic_array.h"
#include "tdoa.h"

// ---- Settings ---------------------------------------------------------------------------
// Which sound the speaker plays. Must match the file:
//   GapBeacon    -> friend's gap-beacon.wav (18-22 kHz, burst every 85.3 ms)
//   AudibleChirp -> python3 make_chirp.py audible
//   UltraChirp   -> python3 make_chirp.py ultra
enum class Profile { GapBeacon, AudibleChirp, UltraChirp };
constexpr Profile kProfile = Profile::GapBeacon;

constexpr bool  kUseCenterMic     = false;  // true only if MIC_D3 is wired (GP5)
constexpr bool  kMirror           = false;  // flip if left/right come out swapped
constexpr float kHeadingOffsetDeg = 0.0f;   // rotate if 0 deg isn't where you want it

constexpr uint     kLinkTxPin      = 0;     // UART0 TX -> device RX
constexpr uint     kLinkRxPin      = 1;     // UART0 RX <- device TX
constexpr uint     kLinkBaud       = 115200;
constexpr uint32_t kPacketPeriodMs = 100;   // 10 Hz
constexpr uint32_t kLockTimeoutMs  = 500;   // report "locked" only if heard this recently

// ---- Core 1: microphones ------------------------------------------------------------------
constexpr uint8_t kFault = 0xFF;            // MicEvent::status when the mic side failed

struct MicEvent {
    uint8_t  status;        // tdoa::Status, or kFault
    uint8_t  locked;
    float    azimuth_deg;   // smoothed
    float    instant_deg;
    float    quality;
    float    snr_db;
    uint32_t time_us;       // when it was published (shared timer, both cores)
    uint32_t compute_us;
};

static queue_t       g_events;              // core 1 -> core 0, multicore-safe
static tdoa::Locator g_locator;             // ~50 KB of buffers: static, never on a stack

static void core1_fault() {
    MicEvent ev{};
    ev.status  = kFault;
    ev.time_us = time_us_32();
    queue_try_add(&g_events, &ev);
    while (true) tight_loop_contents();
}

static void core1_main() {
    // 48828 Hz = 125 MHz / 2560 = 200 MHz / 4096, so the beacon table fits either clock.
    mic_array::Config mcfg;
    mcfg.sample_rate_hz = kProfile == Profile::UltraChirp ? 62500 : 48828;
    if (!mic_array::init(mcfg)) core1_fault();
    sleep_ms(300);                          // mic wake-up

    tdoa::Config tcfg;
    switch (kProfile) {
    case Profile::GapBeacon:
        tcfg.signal     = tdoa::Signal::GapBeacon;
        tcfg.period_ms  = beacon::kPeriodMs;   // 85.33 ms
        tcfg.holdoff_ms = 48;                  // just past the 42.7 ms burst
        break;
    case Profile::AudibleChirp:
        break;                                 // defaults: 2-10 kHz, 10 ms, every 100 ms
    case Profile::UltraChirp:
        tcfg.chirp_f0_hz = 18000.0f;
        tcfg.chirp_f1_hz = 22000.0f;
        tcfg.chirp_ms    = 8.0f;
        break;
    }
    tcfg.use_center_mic     = kUseCenterMic;
    tcfg.mirror             = kMirror;
    tcfg.heading_offset_deg = kHeadingOffsetDeg;
    if (!g_locator.begin(tcfg)) core1_fault();

    tdoa::Result r;
    while (true) {
        if (g_locator.poll(r)) {
            MicEvent ev{};
            ev.status      = static_cast<uint8_t>(r.status);
            ev.locked      = r.locked ? 1 : 0;
            ev.azimuth_deg = r.azimuth_deg;
            ev.instant_deg = r.instant_deg;
            ev.quality     = r.quality;
            ev.snr_db      = r.snr_db;
            ev.compute_us  = r.compute_us;
            ev.time_us     = time_us_32();
            queue_try_add(&g_events, &ev);     // if core 0 is behind, drop rather than stall
        }
        sleep_us(500);
    }
}

// ---- Core 0: UART TX ring (forwarded bytes and packets share it) --------------------------
static uint8_t  g_tx[1024];
static uint16_t g_tx_head = 0, g_tx_tail = 0;
constexpr uint16_t kTxMask = sizeof(g_tx) - 1;

static size_t tx_free() { return kTxMask - ((g_tx_head - g_tx_tail) & kTxMask); }

static void tx_push(const uint8_t* d, size_t n) {         // caller checks tx_free() first
    for (size_t i = 0; i < n; ++i) {
        g_tx[g_tx_head] = d[i];
        g_tx_head = (g_tx_head + 1) & kTxMask;
    }
}

static void tx_pump() {                                   // never blocks
    while (g_tx_tail != g_tx_head && uart_is_writable(uart0)) {
        uart_putc_raw(uart0, static_cast<char>(g_tx[g_tx_tail]));
        g_tx_tail = (g_tx_tail + 1) & kTxMask;
    }
}

static void usb_write(const uint8_t* d, size_t n) {       // raw, no CR/LF translation;
    stdio_usb.out_chars(reinterpret_cast<const char*>(d), static_cast<int>(n));   // dropped if no host
}

// ---- Core 0: latest heading -----------------------------------------------------------------
struct LinkState {
    bool     has_fix = false, fresh = false, locked = false, fault = false;
    float    heading = 0.0f, instant = 0.0f, quality = 0.0f, snr_db = 0.0f;
    uint32_t fix_us = 0, locked_us = 0, compute_us = 0;
};

static void apply(LinkState& st, const MicEvent& ev) {
    if (ev.status == kFault) { st.fault = true; return; }
    st.compute_us = ev.compute_us;
    st.locked     = ev.locked != 0;
    if (st.locked) st.locked_us = ev.time_us;
    if (ev.status == static_cast<uint8_t>(tdoa::Status::Ok)) {   // only good readings count
        st.has_fix = true;
        st.fresh   = true;
        st.heading = ev.azimuth_deg;
        st.instant = ev.instant_deg;
        st.quality = ev.quality;
        st.snr_db  = ev.snr_db;
        st.fix_us  = ev.time_us;
    }
}

static uint16_t to_cdeg(float deg) {
    long c = std::lround(deg * 100.0f) % 36000;
    if (c < 0) c += 36000;
    return static_cast<uint16_t>(c);
}

static void send_packet(LinkState& st, uint16_t seq) {
    const uint32_t now = time_us_32();
    link::Heading h{};
    h.seq   = seq;
    h.flags = (st.has_fix ? link::kHasFix : 0) | (st.fresh ? link::kNew : 0) |
              (st.fault ? link::kMicFault : 0) |
              (st.locked && (now - st.locked_us) < kLockTimeoutMs * 1000u ? link::kLocked : 0);
    if (st.has_fix) {                                    // no new data: repeat the last good one
        h.heading_cdeg = to_cdeg(st.heading);
        h.instant_cdeg = to_cdeg(st.instant);
        const float q = st.quality * 255.0f;
        h.quality      = static_cast<uint8_t>(q < 0.0f ? 0.0f : (q > 255.0f ? 255.0f : q));
        const float s  = st.snr_db;
        h.snr_db       = static_cast<uint8_t>(s < 0.0f ? 0.0f : (s > 255.0f ? 255.0f : s));
        const uint32_t age = (now - st.fix_us) / 1000u;
        h.age_ms       = static_cast<uint16_t>(age > 65534u ? 65534u : age);
    } else {
        h.age_ms = 0xFFFF;
    }
    h.compute_us = static_cast<uint16_t>(st.compute_us > 65535u ? 65535u : st.compute_us);
    st.fresh = false;

    uint8_t pkt[link::kHeadingPacketSize];
    link::encode(h, pkt);
    if (tx_free() >= sizeof(pkt)) tx_push(pkt, sizeof(pkt));   // whole packet or none
    usb_write(pkt, sizeof(pkt));
}

int main() {
    stdio_init_all();                                    // USB CDC only (UART stdio is off)

    uart_init(uart0, kLinkBaud);
    gpio_set_function(kLinkTxPin, GPIO_FUNC_UART);
    gpio_set_function(kLinkRxPin, GPIO_FUNC_UART);
    uart_set_hw_flow(uart0, false, false);
    uart_set_format(uart0, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(uart0, true);

    queue_init(&g_events, sizeof(MicEvent), 16);
    multicore_launch_core1(core1_main);

    LinkState st;
    uint16_t  seq = 0;
    absolute_time_t next = make_timeout_time_ms(kPacketPeriodMs);
    uint8_t buf[64];

    while (true) {
        // USB -> UART. Only read what fits, so USB flow control holds back the rest.
        if (tx_free() >= sizeof(buf)) {
            size_t n = 0;
            while (n < sizeof(buf)) {
                const int c = getchar_timeout_us(0);
                if (c < 0) break;
                buf[n++] = static_cast<uint8_t>(c);
            }
            if (n) tx_push(buf, n);
        }

        // UART -> USB
        size_t n = 0;
        while (n < sizeof(buf) && uart_is_readable(uart0)) buf[n++] = static_cast<uint8_t>(uart_getc(uart0));
        if (n) usb_write(buf, n);

        // Results from core 1
        MicEvent ev;
        while (queue_try_remove(&g_events, &ev)) apply(st, ev);

        // Heading packet at 10 Hz (last good data if nothing new)
        if (time_reached(next)) {
            next = delayed_by_ms(next, kPacketPeriodMs);
            if (time_reached(next)) next = make_timeout_time_ms(kPacketPeriodMs);   // fell behind
            send_packet(st, seq++);
        }

        tx_pump();
    }
}
