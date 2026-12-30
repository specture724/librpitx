#include "pioamdmasync.h"

pioamdmasync::pioamdmasync(uint64_t hz, uint32_t rate, int, uint32_t)
	: tunefreq(hz), SampleRate(rate)
{
	if (!setup(hz, rate, rp1::Wave::Off))
		fail("AM initialization failed");
}

void pioamdmasync::SetAmSample(uint32_t, float amplitude)
{
	if (!std::isfinite(amplitude)) return fail("invalid AM amplitude");
	encode(tunefreq, SampleRate, std::fabs(amplitude) > 0.01f ?
	       rp1::Wave::On : rp1::Wave::Off, std::fabs(amplitude));
}

void pioamdmasync::SetAmSamples(float *sample, size_t size)
{
	if (size && !sample) return fail("missing AM samples");
	for (size_t i = 0; hdl.ok && i < size; ++i)
		SetAmSample(i, sample[i]);
}
