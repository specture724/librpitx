#ifndef DEF_FMBASESENDER
#define DEF_FMBASESENDER

#include "stdint.h"
#include <cstddef>

/* Common interface for the FM (RF mode) backends: the classic BCM2835
 * PLL+DMA path (ngfmdmasync) and the Raspberry Pi 5 RP1 PIO path
 * (piofmdmasync). */
class fmbasesender
{
	public:
	virtual ~fmbasesender() {}
	virtual void SetFrequencySample(uint32_t Index, float Frequency) = 0;
	virtual void SetFrequencySamples(float *sample, size_t Size) = 0;
};

#endif
