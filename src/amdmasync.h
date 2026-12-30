#ifndef DEF_AMDMASYNC
#define DEF_AMDMASYNC

#include "stdint.h"
#include "stdio.h"
#include "dma.h"
#include "gpio.h"
#include "ambasesender.h"

class amdmasync:public ambasesender,public bufferdma,public clkgpio,public pwmgpio,public pcmgpio
{
	protected:
	uint64_t tunefreq;
	bool syncwithpwm;
	uint32_t Originfsel;
	uint32_t SampleRate;
	public:
	amdmasync(uint64_t TuneFrequency,uint32_t SR,int Channel,uint32_t FifoSize);
	~amdmasync();
	void Setppm(double ppm) override
	{
		clkgpio::Setppm(ppm);
		clkgpio::SetFrequency(0);
	}
	int stop() override { return dma::stop(); }
	void SetDmaAlgo();
		
	void SetAmSample(uint32_t Index,float Amplitude);
	void SetAmSamples(float *sample,size_t Size);
}; 

#endif
