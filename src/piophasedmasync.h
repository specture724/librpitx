#ifndef DEF_PIOPHASEDMASYNC
#define DEF_PIOPHASEDMASYNC

#include "stdint.h"
#include <cstddef>
#include "pio_rp1_helper.h"
#include "phasebasesender.h"

/*
 * Raspberry Pi 5 (RP1) phase modulator, for DVB-S.
 *
 * The BCM2835 phasedmasync clocks a serialiser at carrier*phases and shifts
 * out a repeating pattern, so rotating the pattern one bit is one phase step.
 * That ties the carrier to the serialiser clock, and on the RP1 the PIO clock
 * divider has only 8 fractional bits - 0.3% error, multiplied by whatever
 * harmonic is in use, which is hundreds of kHz at UHF.
 *
 * So instead the serialiser runs at an exactly known integer division of the
 * 200 MHz PIO clock, and the carrier is synthesised bit by bit with a 32-bit
 * phase accumulator. Frequency resolution becomes serial/2^32 (~0.02 Hz) and
 * a phase step is just an offset added to the accumulator, so the phases stay
 * exact for any number of them. Generating the bits costs about 3 Gbit/s of
 * CPU against the ~100 Mbit/s needed.
 *
 * Unlike the other RP1 backends this one streams the carrier itself, so it is
 * limited by DMA throughput rather than by the PIO, and uses 32 KB buffers.
 * As on the BCM2835, UHF is reached on an odd harmonic of the square wave.
 */
#define PIOPHASE_OVERSAMPLE 4     /* serial bits per carrier cycle, minimum */
#define PIOPHASE_MAX_CARRIER(phases) \
	((PIO_RP1_CLOCK_HZ / 2.0) / (double)PIOPHASE_OVERSAMPLE)

class piophasedmasync : public phasebasesender
{
	private:
	pio_rp1_t hdl;
	uint64_t tunefreq;
	uint32_t SampleRate;
	int NumbPhase;
	double serialrate;          /* exact bits/s out of the PIO */
	double bits_per_symbol;     /* usually fractional */
	double bit_debt;            /* carries the fraction between symbols */
	uint32_t nco_acc;           /* carrier phase accumulator */
	uint32_t nco_inc;           /* carrier increment per serial bit */
	uint32_t phase_step;        /* 2^32 / NumbPhase */
	uint32_t bitword;           /* word being assembled */
	int bitcount;
	uint32_t *chunk;
	size_t chunk_words, chunk_fill;
	bool enabled;
	bool warned;

	void enable_sm();
	void push_bit(uint32_t bit);
	void emit(uint32_t word);
	void flush();
	public:
	piophasedmasync(uint64_t TuneFrequency, uint32_t SampleRateIn,
			int NumberOfPhase, int Channel, uint32_t FifoSize);
	~piophasedmasync();
	void SetPhaseSamples(int *sample, size_t Size);
	int stop();
};

#endif
