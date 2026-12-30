#include "piofmdmasync.h"

piofmdmasync::piofmdmasync(uint64_t hz, uint32_t rate, int, uint32_t, bool)
	: tunefreq(hz), SampleRate(rate)
{
	if (!setup(hz, rate, rp1::Wave::FM))
		fail("FM initialization failed");
}

void piofmdmasync::SetFrequencySample(uint32_t, float deviation)
{
	encode(double(tunefreq) + deviation, SampleRate, rp1::Wave::FM);
}

void piofmdmasync::SetFrequencySamples(float *sample, size_t size)
{
	if (size && !sample) return fail("missing FM samples");
	for (size_t i = 0; hdl.ok && i < size; ++i)
		SetFrequencySample(i, sample[i]);
}
