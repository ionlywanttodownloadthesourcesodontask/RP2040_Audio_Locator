#include "../src/mic_array.h"

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pio_instructions.h"

namespace mic_array {
namespace {

constexpr uint     kWordsPerFrame = 8;   // 64 bit clocks * 4 lines / 32 bits
constexpr uint     kRingWords     = kRingFrames * kWordsPerFrame;   // 8192 words
constexpr uint     kRingSizeBits  = 15;  // 2^15 bytes = 32 KB, DMA write wrap
constexpr uint32_t kDmaCount      = 0xFFFFFFFFu;  // ~3 h of capture before it stops
static_assert((1u << kRingSizeBits) == kRingWords * sizeof(uint32_t), "ring size mismatch");

alignas(1u << kRingSizeBits) uint32_t g_ring[kRingWords];

PIO      g_pio         = pio0;
uint     g_sm          = 0;
int      g_dma         = -1;
uint32_t g_sample_rate = 0;
uint16_t g_program[8];

uint32_t words_written() {
    uint32_t remaining = dma_channel_hw_addr(g_dma)->transfer_count;
    __compiler_memory_barrier();   // don't let ring reads move before this
    return kDmaCount - remaining;
}

// Each FIFO word holds 8 consecutive bit clocks x 4 lines, MSB-first:
// bits 31..28 = clock 0 (D3 D2 D1 D0), ..., bits 3..0 = clock 7.
// Pull out one line's 8 bits -> a byte, MSB = earliest clock.
inline uint32_t gather_line(uint32_t w, uint line) {
    uint32_t x = (w >> line) & 0x11111111u;
    x = (x | (x >> 3))  & 0x03030303u;
    x = (x | (x >> 6))  & 0x000F000Fu;
    x = (x | (x >> 12)) & 0x000000FFu;
    return x;
}

// One half-frame (32 clocks) = 4 words -> one 32-bit slot for the given line.
inline uint32_t raw_slot(const uint32_t* half, uint line) {
    return (gather_line(half[0], line) << 24) | (gather_line(half[1], line) << 16) |
           (gather_line(half[2], line) << 8)  |  gather_line(half[3], line);
}

// I2S: MSB arrives one clock after WS changes, so bit 31 belongs to the previous
// slot. 24-bit sample sits at bits 30..7. Shift up then arithmetic-shift down.
inline int32_t to_sample(uint32_t raw) {
    return static_cast<int32_t>(raw << 1) >> 8;
}

inline const uint32_t* frame_ptr(uint32_t frame) {
    return &g_ring[(frame % kRingFrames) * kWordsPerFrame];
}

}  // namespace

bool init(const Config& cfg) {
    if (g_dma >= 0) return true;

    // Bit clock = 64 * fs, PIO does 2 instructions per bit clock -> SM clock = 128 * fs.
    const uint32_t sys_hz = clock_get_hz(clk_sys);
    const uint32_t fs     = cfg.sample_rate_hz;
    uint32_t div = (sys_hz + fs * 64u) / (fs * 128u);
    if (div < 1) div = 1;
    while (sys_hz / (2u * div) > 4000000u) ++div;          // mic max SCK 4 MHz
    if (sys_hz / (2u * div) < 1000000u) return false;      // mic min SCK 1 MHz
    g_sample_rate = sys_hz / (128u * div);

    // PIO program. Side-set (2 bits, mandatory): bit0 = SCK, bit1 = WS.
    //   0: set x, 30      side 0b00   ; SCK falling, WS low  (left half starts)
    //   1: in pins, 4     side 0b01   ; SCK rising: sample D0..D3   <- left loop
    //   2: jmp x-- 1      side 0b00   ; SCK falling
    //   3: in pins, 4     side 0b01   ; 32nd left sample
    //   4: set x, 30      side 0b10   ; SCK falling, WS high (right half starts)
    //   5: in pins, 4     side 0b11   ;                             <- right loop
    //   6: jmp x-- 5      side 0b10
    //   7: in pins, 4     side 0b11   ; 32nd right sample, wrap to 0
    constexpr uint kSS = 2;
    auto ss = [](uint v) { return pio_encode_sideset(kSS, v); };
    g_program[0] = pio_encode_set(pio_x, 30)  | ss(0b00);
    g_program[1] = pio_encode_in(pio_pins, 4) | ss(0b01);
    g_program[2] = pio_encode_jmp_x_dec(1)    | ss(0b00);
    g_program[3] = pio_encode_in(pio_pins, 4) | ss(0b01);
    g_program[4] = pio_encode_set(pio_x, 30)  | ss(0b10);
    g_program[5] = pio_encode_in(pio_pins, 4) | ss(0b11);
    g_program[6] = pio_encode_jmp_x_dec(5)    | ss(0b10);
    g_program[7] = pio_encode_in(pio_pins, 4) | ss(0b11);
    const pio_program_t prog = {g_program, 8, -1};   // jmp targets get relocated on load

    if (!pio_can_add_program(g_pio, &prog)) return false;
    const uint offset = pio_add_program(g_pio, &prog);
    const int sm = pio_claim_unused_sm(g_pio, false);
    if (sm < 0) return false;
    g_sm = static_cast<uint>(sm);

    // Pins
    for (uint i = 0; i < kNumLines; ++i) {
        pio_gpio_init(g_pio, cfg.pin_data0 + i);
        gpio_pull_down(cfg.pin_data0 + i);   // lines are tri-stated part of each frame
    }
    pio_gpio_init(g_pio, cfg.pin_sck);
    pio_gpio_init(g_pio, cfg.pin_sck + 1);
    pio_sm_set_consecutive_pindirs(g_pio, g_sm, cfg.pin_data0, kNumLines, false);
    pio_sm_set_consecutive_pindirs(g_pio, g_sm, cfg.pin_sck, 2, true);

    // State machine
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, offset + 0, offset + 7);
    sm_config_set_sideset(&c, kSS, false, false);
    sm_config_set_sideset_pins(&c, cfg.pin_sck);
    sm_config_set_in_pins(&c, cfg.pin_data0);
    sm_config_set_in_shift(&c, false, true, 32);   // shift left (MSB first), autopush per 8 clocks
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, static_cast<float>(div));
    pio_sm_init(g_pio, g_sm, offset, &c);

    // DMA: RX FIFO -> 32 KB ring, write address wraps. Armed before the SM starts,
    // so word 0 of the ring is word 0 of a frame, and alignment holds forever.
    const int ch = dma_claim_unused_channel(false);
    if (ch < 0) return false;
    dma_channel_config dc = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, false);
    channel_config_set_write_increment(&dc, true);
    channel_config_set_ring(&dc, true, kRingSizeBits);
    channel_config_set_dreq(&dc, pio_get_dreq(g_pio, g_sm, false));
    dma_channel_configure(ch, &dc, g_ring, &g_pio->rxf[g_sm], kDmaCount, true);
    g_dma = ch;

    pio_sm_set_enabled(g_pio, g_sm, true);
    return true;
}

uint32_t sample_rate() { return g_sample_rate; }

uint32_t frames_captured() {
    return g_dma < 0 ? 0 : words_written() / kWordsPerFrame;
}

bool read_frames(uint32_t first_frame, size_t n_frames, int32_t* const out[kNumSlots]) {
    if (g_dma < 0 || n_frames == 0 || n_frames >= kRingFrames) return false;

    const uint32_t done = words_written() / kWordsPerFrame;
    // Newest complete frame may still have a word in flight -> need one spare frame.
    if (static_cast<int32_t>(done - (first_frame + n_frames)) < 1) return false;
    if (static_cast<int32_t>(done - first_frame) >= static_cast<int32_t>(kRingFrames)) return false;

    // Read oldest-first in chunks. After each chunk, confirm the DMA hadn't yet reached
    // the oldest frame of that chunk. We read much faster than the DMA writes, so only
    // a long stall (IRQ storm, RTOS preemption) can fail this.
    constexpr size_t kChunk = 32;
    for (size_t i0 = 0; i0 < n_frames; i0 += kChunk) {
        const size_t i1 = (i0 + kChunk < n_frames) ? i0 + kChunk : n_frames;
        for (size_t i = i0; i < i1; ++i) {
            const uint32_t* f = frame_ptr(first_frame + static_cast<uint32_t>(i));
            for (uint s = 0; s < kNumSlots; ++s) {
                if (!out[s]) continue;
                out[s][i] = to_sample(raw_slot(f + (s & 1u) * 4u, s >> 1));
            }
        }
        const uint32_t head = words_written() / kWordsPerFrame;
        if (static_cast<int32_t>(head - (first_frame + static_cast<uint32_t>(i0))) >=
            static_cast<int32_t>(kRingFrames))
            return false;
    }
    return true;
}

bool read_latest(int32_t* const out[kNumSlots], size_t n_frames) {
    if (g_dma < 0 || n_frames == 0 || n_frames > kMaxReadFrames) return false;
    const uint32_t done = words_written() / kWordsPerFrame;
    if (done < n_frames + 1) return false;
    return read_frames(done - 1 - n_frames, n_frames, out);
}

bool read_latest_raw(uint32_t out[kNumSlots]) {
    if (g_dma < 0) return false;
    const uint32_t done = words_written() / kWordsPerFrame;
    if (done < 2) return false;
    const uint32_t* f = frame_ptr(done - 2);
    for (uint s = 0; s < kNumSlots; ++s) out[s] = raw_slot(f + (s & 1u) * 4u, s >> 1);
    return true;
}

}  // namespace mic_array