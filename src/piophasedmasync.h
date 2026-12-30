#ifndef DEF_PIOPHASEDMASYNC
#define DEF_PIOPHASEDMASYNC

#include "stdint.h"
#include <cstddef>
#include "piosender.h"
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
 * So instead the serialiser runs at an exactly known division of the
 * 200 MHz PIO clock, and the carrier is synthesised bit by bit with a 32-bit
 * phase accumulator. Frequency resolution becomes serial/2^32 (~0.02 Hz) and
 * a phase step is just an offset added to the accumulator, so the phases stay
 * exact for any number of them. Generating the bits costs about 3 Gbit/s of
 * CPU against the ~100 Mbit/s needed.
 *
 * 每次向 TX0 提交最多 65536 个字，跨缓冲区保留位数余数与载波相位。
 * As on the BCM2835, UHF is reached on an odd harmonic of the square wave.
 */
#define PIOPHASE_OVERSAMPLE 4     /* serial bits per carrier cycle, minimum */
#define PIOPHASE_MAX_CARRIER(phases) \
	((PIO_RP1_CLOCK_HZ / 2.0) / (double)PIOPHASE_OVERSAMPLE)

// 每个载波周期和符号至少输出四位，选择满足条件的最大分频值。
inline unsigned phase_divider_x2(uint64_t hz, uint32_t rate)
{
	const double limit = 2 * PIO_RP1_CLOCK_HZ / PIOPHASE_OVERSAMPLE;
	const uint64_t peak = hz > rate ? hz : rate;
	return peak <= limit / 6 ? 6 : peak <= limit / 5 ? 5 : 4;
}

class piophasedmasync : public rp1::PioSender<phasebasesender, 65536>
{
	private:
	uint64_t tunefreq;
	uint32_t SampleRate;
	int NumbPhase;
	double serialrate;          /* exact bits/s out of the PIO */
	double bits_per_symbol;     /* usually fractional */
	uint32_t nco_inc;           /* carrier increment per serial bit */
	uint32_t phase_step;        /* 2^32 / NumbPhase */
	public:
	piophasedmasync(uint64_t TuneFrequency, uint32_t SampleRateIn,
			int NumberOfPhase, int Channel, uint32_t FifoSize);
	void SetPhaseSamples(int *sample, size_t Size);
};

#endif
