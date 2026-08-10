#ifndef DEF_FSKBURST
#define DEF_FSKBURST

#include "stdint.h"
#include "dma.h"
#include "gpio.h"
#include "fskbasesender.h"

class fskburst:public fskbasesender,public bufferdma,public clkgpio,public pwmgpio,public pcmgpio
{
	protected:
	float freqdeviation;
	uint32_t Originfsel;
	bool syncwithpwm;
	dma_cb_t *lastcbp;
	size_t SR_upsample=0;
	size_t Ramp=0;
	public:
	fskburst(uint64_t TuneFrequency,float SymbolRate,float Deviation,int Channel,uint32_t FifoSize,size_t upsample=1,float RatioRamp=0);
	~fskburst();
	void SetDmaAlgo();
	
	void Setppm(double ppm) { clkgpio::Setppm(ppm); }
	void SetCenterFrequency(uint64_t Frequency, int Bandwidth)
		{ clkgpio::SetCenterFrequency(Frequency, Bandwidth); }
	int stop() { return dma::stop(); }
	void SetSymbols(unsigned char *Symbols,uint32_t Size);
}; 

#endif
