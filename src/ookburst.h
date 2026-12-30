#ifndef DEF_OOKBURST
#define DEF_OOKBURST

#include "stdint.h"
#include "dma.h"
#include "gpio.h"
#include "ookbasesender.h"

class ookburst:public ookbasesender,public bufferdma,public clkgpio,public pwmgpio,public pcmgpio
{
	protected:
	float timegranularity; //ns
	uint32_t Originfsel;
	bool syncwithpwm;
	dma_cb_t *lastcbp;
	size_t SR_upsample=1;
	size_t Ramp=0.0;
	public:
	ookburst(uint64_t TuneFrequency,float SymbolRate,int Channel,uint32_t FifoSize, size_t upsample=1,float RatioRamp=0.0);
	~ookburst();
	int stop() override { return dma::stop(); }
	void SetDmaAlgo();
	
	void SetSymbols(unsigned char *Symbols,uint32_t Size);
}; 

class ookbursttiming:public ooktimingbasesender,public ookburst
{
	protected:
	unsigned char *ookrenderbuffer=nullptr;
	size_t m_MaxMessage=0;
	public:
	ookbursttiming(uint64_t TuneFrequency,size_t MaxMessageDuration);
	~ookbursttiming();
	bool ok() const override { return ookburst::ok(); }
	int stop() override { return ookburst::stop(); }
	void SendMessage(SampleOOKTiming *TabSymbols,size_t Size);
};

#endif
