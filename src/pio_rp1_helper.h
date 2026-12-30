#ifndef PIO_RP1_HELPER_H
#define PIO_RP1_HELPER_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The RP1 PIO runs from clk_sys, which is fixed at 200 MHz. */
#define PIO_RP1_CLOCK_HZ 200000000.0

/* The phase modulator streams the carrier itself, so it is limited by how
 * fast userspace can push words through the driver's DMA rather than by the
 * PIO. Measured on RP1 B0 with 32 KB buffers: 5.89 Mword/s = 188 Mbit/s.
 * Keep ~15% margin, because an underrun is a gap in the carrier. */
#define PIO_RP1_MAX_SERIAL_HZ 160000000.0
#define PIO_RP1_SERIAL_WORDS 524288u

// RP1 每个 DMA 块最多 262144 次传输。超过一个块的奇数个字均分后会出现半字。
static inline int pio_rp1_pad_tail(size_t words)
{
	return words > 262144u && (words & 1u);
}

typedef struct {
	int fd;
	int ok;
	uint32_t pin_mask;
	unsigned frame_words;
	int stream;
} pio_rp1_t;

// 限制在一个驱动缓冲区内，避免跨缓冲区时只提交部分数据。
static inline int pio_rp1_valid_batch(unsigned frame_words, size_t count)
{
	return frame_words >= 1 && frame_words <= 3 && count && !pio_rp1_pad_tail(count) &&
		count <= (frame_words == 1 ? PIO_RP1_SERIAL_WORDS : 256u) && count % frame_words == 0;
}

/* Add the 22-instruction waveform program to SM0 and configure the
 * driver-managed DMA (1024-byte x 4 bounce buffers) for GPIO4. */
int pio_rp1_setup(pio_rp1_t *h);

/* AM variant: 30-instruction program taking (P, X, A) triples; A == 0
 * keeps the pin silent for the same sample duration (OOK envelope). */
int pio_rp1_setup_am(pio_rp1_t *h);

void pio_rp1_enable(pio_rp1_t *h);
int pio_rp1_disable(pio_rp1_t *h);

/* DMA 提交后调用 pio_rp1_drain 等待末帧。 */
int pio_rp1_feed(pio_rp1_t *h, const uint32_t *words, size_t count);

// 等待已提交的样本，不额外插入载波。
int pio_rp1_drain(pio_rp1_t *h, uint64_t max_sample_ns);

int pio_rp1_close(pio_rp1_t *h);
/* Phase (PSK) modulator: a bit-serial output that shifts one bit per PIO
 * cycle, so a repeating N-bit pattern makes the carrier and rotating that
 * pattern shifts its phase. `serial_hz` is carrier * phases.
 * Returns the serial rate actually programmed, or < 0 on failure. */
double pio_rp1_setup_phase(pio_rp1_t *h, double serial_hz, int gpio);
typedef struct {
	unsigned steps, repeats;
	uint8_t delay[12];
} pio_repeat_t;

double pio_rp1_setup_dvb(pio_rp1_t *h, double serial_hz, int gpio, const pio_repeat_t *pattern);

#ifdef __cplusplus
}
#endif

#endif

