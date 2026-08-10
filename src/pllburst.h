#ifndef DEF_PLLBURST
#define DEF_PLLBURST

#include "stdint.h"
#include <cstddef>
#include "gpio.h"
#include "ookbasesender.h"
#include "fskbasesender.h"
#include "fmbasesender.h"
#include "ambasesender.h"
#include "iqbasesender.h"
#include "dsp.h"
#include <complex>
#include <time.h>

/*
 * Raspberry Pi 5 (RP1) burst backends for the narrowband, low-symbol-rate
 * modes: morse, sendook, pocsag, FT8, corel8.
 *
 * These do not use the PIO. The PIO can only make a square wave up to
 * ~25 MHz, whereas these modes want VHF/UHF; so the carrier comes from the
 * clkgpio synthesiser (pll_video above 200 MHz, GP0 below) and the symbols
 * are applied to it directly:
 *
 *   OOK - the pad's OD bit gates the output buffer (one register write)
 *   FSK - fbdiv_frac is rewritten inside the current VCO integer (one write)
 *
 * There is no DMA into the RP1 clock block, so symbol timing is paced by the
 * CPU against CLOCK_MONOTONIC. A register write costs ~161 ns and the modes
 * above run at 4-2400 baud, so the pacing has plenty of margin; the residual
 * jitter is scheduling noise, which SCHED_FIFO keeps down to a few us.
 */
class pllburstbase : public clkgpio
{
	protected:
	uint64_t tunefreq;
	double subsamplerate;      // symbol rate * upsample
	size_t upsample;
	size_t ramp;
	int sched_saved_policy;
	bool sched_raised;

	void RaisePriority();
	void RestorePriority();
	/* Absolute-deadline pacing: sleeps most of the way, then spins. */
	static void WaitUntil(struct timespec *deadline);
	static void AddNanos(struct timespec *t, double ns);

	pllburstbase(uint64_t TuneFrequency, double SymbolRate, size_t Upsample,
		     float RatioRamp);
	~pllburstbase();
};

class pllookburst : public ookbasesender, public pllburstbase
{
	public:
	pllookburst(uint64_t TuneFrequency, float SymbolRate, size_t Upsample = 1,
		    float RatioRamp = 0.0);
	~pllookburst();
	void SetSymbols(unsigned char *Symbols, uint32_t Size);
};

/* 1 us resolution rather than the BCM path's 10 us, since durations are
 * timed directly instead of being rendered into a symbol stream. */
class pllooktiming : public ooktimingbasesender, public pllburstbase
{
	public:
	pllooktiming(uint64_t TuneFrequency, size_t MaxMessageDuration);
	~pllooktiming();
	void SendMessage(SampleOOKTiming *TabSymbols, size_t Size);
};

/*
 * FM for carriers above the PIO's ~25 MHz ceiling.
 *
 * The FM tools feed samples at a nominal 100 kHz even though the underlying
 * signal is far slower (an RTTY symbol is 22 ms, an SSTV pixel a few hundred
 * us), so identical consecutive samples are coalesced and only a change costs
 * a register write. Pacing is still against the sample clock, so the total
 * duration stays exact.
 */
class pllfmsender : public fmbasesender, public pllburstbase
{
	private:
	double samplerate;
	double pending_freq;      // frequency of the run being accumulated
	double pending_ns;        // how long that run has lasted
	bool run_open;
	bool started;
	bool warned_fast;
	struct timespec deadline;

	void Flush();
	void PushSample(double Frequency);
	public:
	pllfmsender(uint64_t TuneFrequency, uint32_t SampleRate);
	~pllfmsender();
	void SetFrequencySample(uint32_t Index, float Frequency);
	void SetFrequencySamples(float *sample, size_t Size);
};

class pllfskburst : public fskbasesender, public pllburstbase
{
	private:
	double freqdeviation;
	bool warned_slow;

	void Retune(double Frequency);
	public:
	pllfskburst(uint64_t TuneFrequency, float SymbolRate, float Deviation,
		    size_t Upsample = 1, float RatioRamp = 0.0);
	~pllfskburst();
	void Setppm(double ppm);
	void SetSymbols(unsigned char *Symbols, uint32_t Size);
	void SetCenterFrequency(uint64_t Frequency, int Bandwidth);
};

/* AM above the PIO ceiling. pll_video can only gate the carrier, so this is
 * an OOK envelope - which is exactly what the beacon modes (opera) want. */
class pllamsender : public ambasesender, public pllburstbase
{
	private:
	double samplerate;
	bool pending_on;
	double pending_ns;
	bool run_open;
	bool started;
	struct timespec deadline;

	void Flush();
	void PushSample(float Amplitude);
	public:
	pllamsender(uint64_t TuneFrequency, uint32_t SampleRate);
	~pllamsender();
	void SetAmSample(uint32_t Index, float Amplitude);
	void SetAmSamples(float *sample, size_t Size);
};

/* IQ above the PIO ceiling: the same polar decomposition the PIO backend
 * uses (phase derivative -> frequency, envelope -> on/off), but applied to
 * pll_video so it reaches VHF/UHF. Amplitude is still one bit. */
class plliqsender : public iqbasesender, public pllburstbase
{
	private:
	double samplerate;
	dsp mydsp;
	int ModeIQ;
	bool started;
	struct timespec deadline;

	void PushSample(double Frequency, bool on);
	public:
	plliqsender(uint64_t TuneFrequency, uint32_t SampleRate, int Mode);
	~plliqsender();
	void Setppm(double ppm);
	void SetIQSample(uint32_t Index, std::complex<float> sample, int Harmonic);
	void SetFreqAmplitudeSample(uint32_t Index, std::complex<float> sample,
				    int Harmonic);
	void SetIQSamples(std::complex<float> *sample, size_t Size, int Harmonic);
	void SetMode(int Mode) { ModeIQ = Mode; }
	int GetMode() { return ModeIQ; }
	void Retune(double Frequency, uint32_t SampleRate);
};

#endif
