#include "piofmdmasync.h"
#include "pio_rp1_helper.h"
#include <errno.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <math.h>

#define PIO_CLK  200000000.0
#define CHUNK_WORDS 256   /* 1024 bytes */
#define PIO_CEILING (PIO_CLK / 8.0)   /* P=1 -> carrier = CLK/(2*(1+3)) */

/* instantaneous frequency (Hz) -> (P, X) period words */
static void freq_to_px(double fi, uint32_t SR, uint32_t *P, uint32_t *X)
{
	double half = PIO_CLK / (2.0 * fi);
	if (half < 4.0)
		half = 4.0;               /* keep P >= 1 */
	*P = (uint32_t)lround(half) - 3;
	if (*P < 1)
		*P = 1;
	/* the waveform program runs X+1 half-periods per sample */
	double x = PIO_CLK / (SR * ((double)*P + 3)) - 1.0;
	if (x < 2.0)
		x = 2.0;                  /* a 1-half-period sample never toggles */
	*X = (uint32_t)x;
	if (*X < 2)
		*X = 2;
}

piofmdmasync::piofmdmasync(uint64_t TuneFrequency, uint32_t SR, int Channel,
			   uint32_t FifoSize, bool UsePwm)
	: tunefreq(TuneFrequency), SampleRate(SR), warned(false),
	  pend(NULL), pending_words(0), chunk(NULL), enabled(false)
{
	(void)Channel; (void)FifoSize; (void)UsePwm;
	pio_rp1_t h = { .fd = -1, .ok = 0 };
	if (pio_rp1_setup(&h) < 0) {
		fprintf(stderr, "piofmdmasync: Pi 5 PIO backend init failed\n");
		return;
	}
	hdl = h;
	pend = (uint32_t *)malloc(CHUNK_WORDS * 2 * sizeof(uint32_t));
	chunk = (uint32_t *)malloc(CHUNK_WORDS * sizeof(uint32_t));
	if (!pend || !chunk) {
		fprintf(stderr, "piofmdmasync: out of memory\n");
		pio_rp1_close(&hdl);
		return;
	}
	fprintf(stderr, "piofmdmasync: Pi 5 PIO FM backend ready "
		"(carrier %.0f Hz, sample rate %u Hz, ceiling %.0f Hz)\n",
		(double)tunefreq, SampleRate, PIO_CEILING);
}

piofmdmasync::~piofmdmasync()
{
	if (!hdl.ok)
		return;
	flush();
	pio_rp1_drain(&hdl);
	pio_rp1_disable(&hdl);
	pio_rp1_close(&hdl);
	free(pend);
	free(chunk);
}

void piofmdmasync::enable_sm()
{
	pio_rp1_enable(&hdl);
	enabled = true;
}

void piofmdmasync::feed_words(const uint32_t *words, size_t count)
{
	if (pio_rp1_feed(&hdl, words, count) < 0)
		fprintf(stderr, "piofmdmasync: DMA feed failed\n");
}

void piofmdmasync::flush()
{
	if (pending_words == 0)
		return;
	memcpy(chunk, pend, pending_words * sizeof(uint32_t));
	feed_words(chunk, pending_words);
	pending_words = 0;
}

void piofmdmasync::SetFrequencySample(uint32_t Index, float Frequency)
{
	(void)Index;
	if (!hdl.ok)
		return;
	if (!enabled)
		enable_sm();
	double fi = (double)tunefreq + Frequency;
	uint32_t P, X;
	freq_to_px(fi, SampleRate, &P, &X);
	pend[pending_words++] = P;
	pend[pending_words++] = X;
	if (pending_words >= CHUNK_WORDS)
		flush();
}

void piofmdmasync::SetFrequencySamples(float *sample, size_t Size)
{
	if (!hdl.ok) {
		fprintf(stderr, "piofmdmasync: PIO backend not initialised, "
			"dropping samples\n");
		return;
	}
	if (!enabled)
		enable_sm();
	for (size_t i = 0; i < Size; i++) {
		double fi = (double)tunefreq + sample[i];
		if (fi > PIO_CEILING && !warned) {
			fprintf(stderr, "piofmdmasync: carrier %.0f Hz above the "
				"PIO ceiling (%.0f Hz); output clamped\n",
				fi, PIO_CEILING);
			warned = true;
		}
		uint32_t P, X;
		freq_to_px(fi, SampleRate, &P, &X);
		pend[pending_words++] = P;
		pend[pending_words++] = X;
		if (pending_words >= CHUNK_WORDS)
			flush();
	}
}
