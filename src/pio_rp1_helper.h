#ifndef PIO_RP1_HELPER_H
#define PIO_RP1_HELPER_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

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

#ifdef __cplusplus
}
#endif

#endif
