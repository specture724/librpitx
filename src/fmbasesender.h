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
	virtual bool ok() const { return true; }
	virtual void Setppm(double ppm) = 0;
	virtual void SetFrequencySample(uint32_t Index, float Frequency) = 0;
	virtual void SetFrequencySamples(float *sample, size_t Size) = 0;

	/* The BCM2835 path hands out slots in its DMA ring and the tools drive
	 * it with GetBufferAvailable()/GetUserMemIndex(). The RP1 backends have
	 * no ring - they consume samples as they arrive and block for pacing -
	 * so they report a fixed chunk and ignore the index, which keeps the
	 * tools' existing loops working unchanged on both boards. */
	virtual int GetBufferAvailable() { return 1024; }
	virtual int GetUserMemIndex() { return 0; }
	virtual int stop() { return 0; }
};

#endif
