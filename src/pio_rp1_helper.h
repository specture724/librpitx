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

typedef struct {
	int fd;
	int ok;
} pio_rp1_t;

/* Add the 16-instruction waveform program to SM0 and configure the
 * driver-managed DMA (1024-byte x 4 bounce buffers) for GPIO4. */
int pio_rp1_setup(pio_rp1_t *h);

/* AM variant: 28-instruction program taking (P, X, A) triples; A == 0
 * keeps the pin silent for the same sample duration (OOK envelope). */
int pio_rp1_setup_am(pio_rp1_t *h);

void pio_rp1_enable(pio_rp1_t *h);
void pio_rp1_disable(pio_rp1_t *h);

/* Blocking DMA feed of `count` 32-bit words to SM0 TX FIFO. */
int pio_rp1_feed(pio_rp1_t *h, const uint32_t *words, size_t count);

/* Feed a couple of harmless words so the DMA channel stops cleanly. */
void pio_rp1_drain(pio_rp1_t *h);

void pio_rp1_close(pio_rp1_t *h);
/* Phase (PSK) modulator: a bit-serial output that shifts one bit per PIO
 * cycle, so a repeating N-bit pattern makes the carrier and rotating that
 * pattern shifts its phase. `serial_hz` is carrier * phases.
 * Returns the serial rate actually programmed, or < 0 on failure. */
double pio_rp1_setup_phase(pio_rp1_t *h, double serial_hz, int gpio);

#ifdef __cplusplus
}
#endif

#endif

