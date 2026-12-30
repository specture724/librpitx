#ifndef DEF_PIOPHASEDMASYNC
#define DEF_PIOPHASEDMASYNC

#include "stdint.h"
#include <cstddef>
#include <initializer_list>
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

// 整周期的 QPSK 符号可直接重复一组波形，每次重复都从相同相位开始。
inline pio_repeat_t phase_pattern(uint64_t hz, uint32_t rate)
{
	const unsigned clock = PIO_RP1_CLOCK_HZ;
	pio_repeat_t p = {};
	if (rate < 250000 || rate > 1000000 || !hz || hz > clock / 8 || clock % rate || hz % rate) return p;
	for (unsigned cycles : {1u, 3u}) {
		if ((clock * cycles) % hz) continue;
		const unsigned ticks = clock * cycles / hz;
		if (clock / rate % ticks || ticks % 4 || ticks < 12 * cycles || ticks < 24) continue;
		unsigned repeat = clock / rate / ticks;
		if (repeat > 32) continue;
		p.steps = 4 * cycles;
		p.repeats = repeat;
		// 末位包含一次计数器跳转和四个周期的相位选择。
		const unsigned shift = cycles % 4 == 3 ? cycles : 3 * cycles;
		const unsigned tail = (ticks + p.steps - 1) / p.steps;
		unsigned start = 0;
		for (unsigned i = 1; i <= p.steps; ++i) {
			unsigned end = i == p.steps ? ticks : ticks * i / p.steps;
			// 同步移动相隔四分之一波形的两条边，保持 I/Q 等幅正交。
			if (tail < 6 && (i == p.steps - 1 || i == p.steps - 1 - shift))
				end -= 6 - tail;
			if (end <= start || end - start > 16) return {};
			p.delay[i-1] = end - start;
			start = end;
		}
		return p;
	}
	return {};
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
	bool repeating = false;
	public:
	piophasedmasync(uint64_t TuneFrequency, uint32_t SampleRateIn,
			int NumberOfPhase, int Channel, uint32_t FifoSize);
	void SetPhaseSamples(int *sample, size_t Size);
};

#endif
