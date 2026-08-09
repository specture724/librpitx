#ifndef DEF_IQBASESENDER
#define DEF_IQBASESENDER

#include "stdint.h"
#include <cstddef>
#include <complex>

/* Common interface for the IQ backends: the classic BCM2835 PLL/DMA
 * path (iqdmasync) and the Raspberry Pi 5 RP1 PIO path (pioiqdmasync). */
class iqbasesender
{
	public:
	virtual ~iqbasesender() {}
	virtual void Setppm(double ppm) = 0;
	virtual void SetIQSample(uint32_t Index, std::complex<float> sample,
				 int Harmonic) = 0;
	virtual void SetFreqAmplitudeSample(uint32_t Index,
					    std::complex<float> sample,
					    int Harmonic) = 0;
	virtual void SetIQSamples(std::complex<float> *sample, size_t Size,
				  int Harmonic) = 0;
};

#endif
