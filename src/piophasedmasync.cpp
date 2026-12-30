#include "piophasedmasync.h"
#include "tx0.h"
#include "util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

piophasedmasync::piophasedmasync(uint64_t TuneFrequency, uint32_t SampleRateIn,
				 int NumberOfPhase, int Channel,
				 uint32_t FifoSize)
	: tunefreq(TuneFrequency), SampleRate(SampleRateIn),
	  NumbPhase(NumberOfPhase), serialrate(0), bits_per_symbol(0),
	  nco_inc(0), phase_step(0)
{
	(void)Channel; (void)FifoSize;
	if (!SampleRate || !TuneFrequency || SampleRate > PIOPHASE_MAX_CARRIER(NumbPhase)) {
		fprintf(stderr, "piophasedmasync: invalid carrier or sample rate\n");
		return;
	}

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

	// 为 DMA 响应留出时间，分频余数由位计数器逐符号累计。
	divider_x2 = phase_divider_x2(TuneFrequency, SampleRate);
	double want_serial = 2 * PIO_RP1_CLOCK_HZ / divider_x2;
	pio_repeat_t pattern = NumbPhase == 4 ? phase_pattern(tunefreq, SampleRate) : pio_repeat_t{};
	repeating = pattern.steps != 0;
	if (repeating) want_serial = PIO_RP1_CLOCK_HZ;
	serialrate = pio_rp1_setup_dvb(&hdl, want_serial, 4, &pattern);
	if (serialrate != want_serial || !hdl.ok) {
		fprintf(stderr, "piophasedmasync: PIO phase backend init failed\n");
		return;
	}

	if (repeating) {
		limit = RPITX_TX0_PACKED_BYTES / sizeof(uint32_t);
		dbg_printf(0, "QPSK: %u steps x %u repeats, %u symbols/s, 8 symbols/word\n",
			   pattern.steps, pattern.repeats, SampleRate);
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
		pio_rp1_close(&hdl);
		return;
	}

	dbg_printf(0, "piophasedmasync: carrier %.6f MHz (%d phases, %.3f Mbit/s "
		      "serial, NCO step %.4f Hz), %u symbols/s, %.1f bits/symbol\n",
		   serialrate * (double)nco_inc / 4294967296.0 / 1e6, NumbPhase,
		   serialrate / 1e6, serialrate / 4294967296.0,
		   SampleRate, bits_per_symbol);
}

void piophasedmasync::SetPhaseSamples(int *sample, size_t Size)
{
	if (Size && !sample) return fail("missing phase samples");

	for (size_t i = 0; hdl.ok && i < Size; i++) {
		if (repeating) {
			// 最高位决定极性，低三位跳转到 I 或 Q，尾部填零时静音。
			unsigned index = unsigned(sample[i]) & 3;
			uint32_t word;
			for (unsigned bit : {index >> 1, 0u, 1u, index & 1})
				if (bits.push(bit, word)) emit(word, 8000000000ULL / SampleRate);
			continue;
		}
		// 相位数量均为二的幂，32 位无符号乘法自动将相位按整周回绕。
		uint32_t offset = uint32_t(sample[i]) * phase_step;
		serial(nco_inc, offset, SampleRate);
	}
}
