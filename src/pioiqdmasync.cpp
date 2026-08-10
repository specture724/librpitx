#include "pioiqdmasync.h"
#include <errno.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <math.h>

#define PIO_CLK  200000000.0
#define IQ_CHUNK_WORDS 252   /* 84 triples = 1008 bytes, fits a 1024 buf */
#define PIO_CEILING (PIO_CLK / 8.0)
#define IQ_MODE 0
#define FREQ_A_MODE 1

static void freq_to_pxa(double fi, uint32_t SR, int amp_on,
			uint32_t *P, uint32_t *X, uint32_t *A)
{
	double half = PIO_CLK / (2.0 * fi);
	if (half < 4.0)
		half = 4.0;
	*P = (uint32_t)lround(half) - 3;
	if (*P < 1)
		*P = 1;
	/* the AM program runs X+1 half-periods per sample */
	double x = PIO_CLK / (SR * ((double)*P + 3)) - 1.0;
	if (x < 2.0)
		x = 2.0;
	*X = (uint32_t)x;
	if (*X < 2)
		*X = 2;
	*A = amp_on ? 1 : 0;
}

pioiqdmasync::pioiqdmasync(uint64_t TuneFrequency, uint32_t SR, int Channel,
			   uint32_t FifoSize, int Mode)
	: tunefreq(TuneFrequency), SampleRate(SR), mydsp(SR), warned(false),
	  pend(NULL), pending_words(0), chunk(NULL), enabled(false),
	  ModeIQ(Mode)
{
	(void)Channel; (void)FifoSize;
	pio_rp1_t h = { .fd = -1, .ok = 0 };
	if (pio_rp1_setup_am(&h) < 0) {
		fprintf(stderr, "pioiqdmasync: Pi 5 PIO IQ backend init failed\n");
		return;
	}
	hdl = h;
	pend = (uint32_t *)malloc(IQ_CHUNK_WORDS * 2 * sizeof(uint32_t));
	chunk = (uint32_t *)malloc(IQ_CHUNK_WORDS * sizeof(uint32_t));
	if (!pend || !chunk) {
		fprintf(stderr, "pioiqdmasync: out of memory\n");
		pio_rp1_close(&hdl);
		return;
	}
	fprintf(stderr, "pioiqdmasync: Pi 5 PIO IQ backend ready "
		"(carrier %.0f Hz, sample rate %u Hz, ceiling %.0f Hz)\n",
		(double)tunefreq, SampleRate, PIO_CEILING);
}

pioiqdmasync::~pioiqdmasync()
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

void pioiqdmasync::Setppm(double ppm)
{
	(void)ppm; /* the PIO clock is a fixed crystal, no PLL ppm trim */
}

void pioiqdmasync::enable_sm()
{
	pio_rp1_enable(&hdl);
	enabled = true;
}

void pioiqdmasync::feed_words(const uint32_t *words, size_t count)
{
	if (pio_rp1_feed(&hdl, words, count) < 0)
		fprintf(stderr, "pioiqdmasync: DMA feed failed\n");
}

void pioiqdmasync::flush()
{
	if (pending_words == 0)
		return;
	memcpy(chunk, pend, pending_words * sizeof(uint32_t));
	feed_words(chunk, pending_words);
	pending_words = 0;
}

void pioiqdmasync::push_sample(std::complex<float> sample, int Harmonic)
{
	if (!hdl.ok)
		return;
	if (!enabled)
		enable_sm();
	mydsp.pushsample(sample);
	double fi = (double)tunefreq + mydsp.frequency / Harmonic;
	if (fi > PIO_CEILING && !warned) {
		fprintf(stderr, "pioiqdmasync: carrier %.0f Hz above the PIO "
			"ceiling (%.0f Hz); output clamped\n", fi, PIO_CEILING);
		warned = true;
	}
	int amp_on = (fabsf(mydsp.amplitude) >= 0.125f);
	uint32_t P, X, A;
	freq_to_pxa(fi, SampleRate, amp_on, &P, &X, &A);
	pend[pending_words++] = P;
	pend[pending_words++] = X;
	pend[pending_words++] = A;
	if (pending_words >= IQ_CHUNK_WORDS)
		flush();
}

void pioiqdmasync::SetIQSample(uint32_t Index, std::complex<float> sample,
			       int Harmonic)
{
	(void)Index;
	push_sample(sample, Harmonic);
}

void pioiqdmasync::SetFreqAmplitudeSample(uint32_t Index,
					  std::complex<float> sample,
					  int Harmonic)
{
	(void)Index;
	if (!hdl.ok)
		return;
	if (!enabled)
		enable_sm();
	double fi = (double)tunefreq + sample.real() / Harmonic;
	if (fi > PIO_CEILING && !warned) {
		fprintf(stderr, "pioiqdmasync: carrier %.0f Hz above the PIO "
			"ceiling (%.0f Hz); output clamped\n", fi, PIO_CEILING);
		warned = true;
	}
	int amp_on = (roundf(sample.imag()) >= 1.0f);
	uint32_t P, X, A;
	freq_to_pxa(fi, SampleRate, amp_on, &P, &X, &A);
	pend[pending_words++] = P;
	pend[pending_words++] = X;
	pend[pending_words++] = A;
	if (pending_words >= IQ_CHUNK_WORDS)
		flush();
}

void pioiqdmasync::SetIQSamples(std::complex<float> *sample, size_t Size,
				int Harmonic)
{
	if (!hdl.ok) {
		fprintf(stderr, "pioiqdmasync: PIO backend not initialised, "
			"dropping samples\n");
		return;
	}
	for (size_t i = 0; i < Size; i++) {
		if (ModeIQ == IQ_MODE)
			push_sample(sample[i], Harmonic);
		else
			SetFreqAmplitudeSample((uint32_t)i, sample[i], Harmonic);
	}
}

// Retune between bursts. The PIO derives the carrier from the sample stream
// itself, so there is no synthesiser to reprogram - just move the centre.
void pioiqdmasync::Retune(double Frequency, uint32_t SR)
{
	flush();
	tunefreq = (uint64_t)Frequency;
	SampleRate = SR ? SR : SampleRate;
}
