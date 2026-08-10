#ifndef DEF_IQDMASYNC
#define DEF_IQDMASYNC

#include "stdint.h"
#include "dma.h"
#include "gpio.h"
#include "dsp.h"
#include "iqbasesender.h"

#define MODE_IQ 0
#define MODE_FREQ_A 1

class iqdmasync:public iqbasesender,public bufferdma,public clkgpio,public pwmgpio,public pcmgpio
{
      
	protected:
	uint64_t tunefreq;
	bool syncwithpwm;
	dsp mydsp;
	uint32_t	Originfsel; //Save the original FSEL GPIO
	uint32_t SampleRate;
	public:
	int ModeIQ=MODE_IQ;
	iqdmasync(uint64_t TuneFrequency,uint32_t SR,int Channel,uint32_t FifoSize,int Mode);
	~iqdmasync();
	void SetDmaAlgo();
	void Setppm(double ppm) { clkgpio::Setppm(ppm); }
	
	void SetPhase(bool inversed);
	void SetMode(int Mode) { ModeIQ = Mode; }
	int GetMode() { return ModeIQ; }
	void Retune(double Frequency, uint32_t SampleRate)
	{
		clkgpio::disableclk(4);
		clkgpio::SetAdvancedPllMode(true);
		clkgpio::SetCenterFrequency(Frequency, SampleRate);
		clkgpio::SetFrequency(0);
		clkgpio::enableclk(4);
	}
	int stop() { return dma::stop(); }
	void SetIQSample(uint32_t Index,std::complex<float> sample,int Harmonic);
	void SetFreqAmplitudeSample(uint32_t Index,std::complex<float> sample,int Harmonic);
	void SetIQSamples(std::complex<float> *sample,size_t Size,int Harmonic);
}; 

#endif
