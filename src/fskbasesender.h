#ifndef DEF_FSKBASESENDER
#define DEF_FSKBASESENDER

#include "stdint.h"
#include <cstddef>

/* Common interface for the FSK burst backends: the classic BCM2835
 * PLL+DMA path (fskburst) and the Raspberry Pi 5 pll_video retuning path
 * (pllfskburst).
 *
 * A symbol is a tone index: the carrier sits at
 * TuneFrequency + Deviation * Symbols[i]. SetSymbols() blocks until the
 * burst has been sent. */
class fskbasesender
{
	public:
	virtual ~fskbasesender() {}
	virtual bool ok() const { return true; }
	virtual void Setppm(double ppm) = 0;
	virtual void SetSymbols(unsigned char *Symbols, uint32_t Size) = 0;
	/* Re-centre after a ppm correction (pift8 does this). */
	virtual void SetCenterFrequency(uint64_t Frequency, int Bandwidth) = 0;
	/* The BCM path stops its DMA here; the burst backends block until the
	 * message has been sent, so there is nothing left to stop. */
	virtual int stop() { return 0; }
};

#endif
