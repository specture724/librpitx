#ifndef DEF_AMBASESENDER
#define DEF_AMBASESENDER

#include "stdint.h"
#include <cstddef>

/* Common interface for the AM (RFA mode) backends: the classic BCM2835
 * PADS/DMA path (amdmasync) and the Raspberry Pi 5 RP1 PIO path
 * (pioamdmasync). */
class ambasesender
{
	public:
	virtual ~ambasesender() {}
	virtual void SetAmSample(uint32_t Index, float Amplitude) = 0;
	virtual void SetAmSamples(float *sample, size_t Size) = 0;
};

#endif
