#include "piophasedmasync.h"
#include "util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* 16 KB of words, matching the DMA buffer size the helper configures. */
#define PHASE_CHUNK_WORDS 8192   /* 32 KB, the size the helper configures */

piophasedmasync::piophasedmasync(uint64_t TuneFrequency, uint32_t SampleRateIn,
				 int NumberOfPhase, int Channel,
				 uint32_t FifoSize)
	: tunefreq(TuneFrequency), SampleRate(SampleRateIn),
	  NumbPhase(NumberOfPhase), serialrate(0), bits_per_symbol(0),
	  bit_debt(0), nco_acc(0), nco_inc(0), phase_step(0), bitword(0),
	  bitcount(0), chunk(NULL), chunk_words(PHASE_CHUNK_WORDS),
	  chunk_fill(0), enabled(false), warned(false)
{
	(void)Channel; (void)FifoSize;
	hdl.fd = -1; hdl.ok = 0;

	if (NumbPhase != 2 && NumbPhase != 4 && NumbPhase != 8 &&
	    NumbPhase != 16 && NumbPhase != 32) {
		fprintf(stderr, "piophasedmasync: %d is not a legal number of "
			"phases (2/4/8/16/32)\n", NumbPhase);
		return;
	}

	if ((double)TuneFrequency > PIOPHASE_MAX_CARRIER(NumbPhase)) {
		fprintf(stderr, "piophasedmasync: %.3f MHz is above the %.3f MHz "
			"ceiling (%d serial bits per carrier cycle at the "
			"sustainable rate); use a higher harmonic\n",
			(double)TuneFrequency / 1e6,
			PIOPHASE_MAX_CARRIER(NumbPhase) / 1e6, PIOPHASE_OVERSAMPLE);
		return;
	}

	/* Fastest integer division of the PIO clock we can actually keep fed. */
	double want_serial = PIO_RP1_MAX_SERIAL_HZ;
	serialrate = pio_rp1_setup_phase(&hdl, want_serial, 4);
	if (serialrate <= 0 || !hdl.ok) {
		fprintf(stderr, "piophasedmasync: PIO phase backend init failed\n");
		return;
	}

	/* Carrier by phase accumulation: inc = carrier/serial in 0.32 fixed
	 * point, so the resolution is serial/2^32 and any frequency is exact to
	 * well under a hertz. A phase step is 2^32/NumbPhase. */
	nco_inc = (uint32_t)llround((double)TuneFrequency / serialrate *
				    4294967296.0);
	phase_step = (uint32_t)(4294967296.0 / (double)NumbPhase);

	bits_per_symbol = serialrate / (double)SampleRate;
	if (bits_per_symbol < (double)PIOPHASE_OVERSAMPLE) {
		fprintf(stderr, "piophasedmasync: %u symbols/s leaves only %.1f "
			"serial bits per symbol; lower the symbol rate\n",
			SampleRate, bits_per_symbol);
	}

	chunk = (uint32_t *)malloc(chunk_words * sizeof(uint32_t));
	if (!chunk) {
		fprintf(stderr, "piophasedmasync: out of memory\n");
		pio_rp1_close(&hdl);
		return;
	}

	dbg_printf(0, "piophasedmasync: carrier %.6f MHz (%d phases, %.3f Mbit/s "
		      "serial, NCO step %.4f Hz), %u symbols/s, %.1f bits/symbol\n",
		   serialrate * (double)nco_inc / 4294967296.0 / 1e6, NumbPhase,
		   serialrate / 1e6, serialrate / 4294967296.0,
		   SampleRate, bits_per_symbol);
}

piophasedmasync::~piophasedmasync()
{
	if (!hdl.ok)
		return;
	flush();
	pio_rp1_disable(&hdl);
	pio_rp1_close(&hdl);
	free(chunk);
}

void piophasedmasync::enable_sm()
{
	pio_rp1_enable(&hdl);
	enabled = true;
}

/* MSB first, matching the PIO's out-shift direction. */
void piophasedmasync::push_bit(uint32_t bit)
{
	bitword = (bitword << 1) | (bit & 1);
	if (++bitcount == 32) {
		emit(bitword);
		bitword = 0;
		bitcount = 0;
	}
}

void piophasedmasync::emit(uint32_t word)
{
	chunk[chunk_fill++] = word;
	if (chunk_fill >= chunk_words)
		flush();
}

void piophasedmasync::flush()
{
	if (chunk_fill == 0)
		return;
	if (pio_rp1_feed(&hdl, chunk, chunk_fill) < 0 && !warned) {
		fprintf(stderr, "piophasedmasync: DMA feed failed (carrier "
			"underrun)\n");
		warned = true;
	}
	chunk_fill = 0;
}

void piophasedmasync::SetPhaseSamples(int *sample, size_t Size)
{
	if (!hdl.ok) {
		if (!warned) {
			fprintf(stderr, "piophasedmasync: backend not initialised, "
				"dropping samples\n");
			warned = true;
		}
		return;
	}
	if (!enabled)
		enable_sm();

	for (size_t i = 0; i < Size; i++) {
		int ph = sample[i];
		if (ph < 0 || ph >= NumbPhase)
			ph = 0;
		uint32_t offset = (uint32_t)ph * phase_step;

		/* whole serial bits for this symbol, carrying the remainder so
		 * the average symbol length stays exact */
		bit_debt += bits_per_symbol;
		long n = (long)bit_debt;
		bit_debt -= (double)n;

		/* The accumulator runs continuously so the carrier stays
		 * coherent; the symbol only adds a phase offset. */
		for (long k = 0; k < n; k++) {
			nco_acc += nco_inc;
			push_bit((nco_acc + offset) >> 31);
		}
	}
}

int piophasedmasync::stop()
{
	if (!hdl.ok)
		return 0;
	flush();
	pio_rp1_disable(&hdl);
	return 0;
}
