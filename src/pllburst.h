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
#include <sched.h>

/*
 * Raspberry Pi 5 (RP1) burst backends for the narrowband, low-symbol-rate
 * modes: morse, sendook, pocsag, FT8, corel8.
 *
 * These do not use the PIO. The PIO can only make a square wave up to
 * 20 MHz, whereas these modes want VHF/UHF; so the carrier comes from the
 * clkgpio synthesiser (pll_video) and the symbols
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
	struct sched_param saved_param = {};
	bool ready = false;
	bool completed = false;
	double residual_ns = 0;
	bool StartClock();
	bool Fail(const char *reason);
	bool Begin(timespec &deadline);
	bool Hold(timespec &deadline, double ns);
	void Envelope(timespec &deadline, double rate, unsigned level);

	void RaisePriority();
	void RestorePriority();
	/* Absolute-deadline pacing: sleeps most of the way, then spins. */
	bool WaitUntil(struct timespec *deadline);

	pllburstbase(uint64_t TuneFrequency, double SymbolRate, size_t Upsample,
		     float RatioRamp);
	~pllburstbase();
};

template<class Base>
class PllSender : public Base, public pllburstbase
{
protected:
	using pllburstbase::pllburstbase;
	PllSender(const PllSender &) = delete;
	PllSender &operator=(const PllSender &) = delete;
	virtual void Flush() {}

public:
	void Setppm(double ppm)
	{
		if (!ready) return;
		if (!(std::fabs(ppm) <= 500000)) { Fail("invalid PLL ppm"); return; }
		clkgpio::Setppm(ppm);
		if (clkgpio::SetCenterFrequency(tunefreq, 0) < 0) Fail("PLL correction failed");
	}
	bool ok() const override { return ready || completed; }
	int stop() override
	{
		if (ready) Flush();
		if (ready) {
			disableclk(4);
			RestorePriority();
			completed = ready;
			ready = false;
		}
		return completed ? 0 : -1;
	}
	~PllSender() override { stop(); }
};

class pllookburst : public PllSender<ookbasesender>
{
	public:
	pllookburst(uint64_t TuneFrequency, float SymbolRate, size_t Upsample = 1,
		    float RatioRamp = 0.0);
	void SetSymbols(unsigned char *Symbols, uint32_t Size);
};

/* 1 us resolution rather than the BCM path's 10 us, since durations are
 * timed directly instead of being rendered into a symbol stream. */
class pllooktiming : public PllSender<ooktimingbasesender>
{
	public:
	pllooktiming(uint64_t TuneFrequency, size_t MaxMessageDuration);
	void SendMessage(SampleOOKTiming *TabSymbols, size_t Size);
};

/*
 * FM for carriers above the PIO's 20 MHz ceiling.
 *
 * The FM tools feed samples at a nominal 100 kHz even though the underlying
 * signal is far slower (an RTTY symbol is 22 ms, an SSTV pixel a few hundred
 * us), so identical consecutive samples are coalesced and only a change costs
 * a register write. Pacing is still against the sample clock, so the total
 * duration stays exact.
 */
class pllfmsender : public PllSender<fmbasesender>
{
	private:
	double samplerate;
	double pending_freq;      // frequency of the run being accumulated
	double pending_ns;        // how long that run has lasted
	bool run_open;
	bool started;
	bool warned_fast;
	struct timespec deadline;

	void Flush() override;
	void PushSample(double Frequency);
	public:
	pllfmsender(uint64_t TuneFrequency, uint32_t SampleRate);
	~pllfmsender();
	void SetFrequencySample(uint32_t Index, float Frequency);
	void SetFrequencySamples(float *sample, size_t Size);
};

class pllfskburst : public PllSender<fskbasesender>
{
	private:
	double freqdeviation;
	bool warned_slow;

	bool Retune(double Frequency);
	public:
	pllfskburst(uint64_t TuneFrequency, float SymbolRate, float Deviation,
		    size_t Upsample = 1, float RatioRamp = 0.0);
	void Setppm(double ppm);
	void SetSymbols(unsigned char *Symbols, uint32_t Size);
	void SetCenterFrequency(uint64_t Frequency, int Bandwidth);
};

// PLL 保持锁定，输出占空比控制带内幅度。
class pllamsender : public PllSender<ambasesender>
{
	private:
	double samplerate;
	bool started;
	struct timespec deadline;

	void PushSample(float Amplitude);
	public:
	pllamsender(uint64_t TuneFrequency, uint32_t SampleRate);
	~pllamsender();
	void SetAmSample(uint32_t Index, float Amplitude);
	void SetAmSamples(float *sample, size_t Size);
};

// PLL 路径按相位差调频，按占空比调幅。
class plliqsender : public PllSender<iqbasesender>
{
	private:
	double samplerate;
	dsp mydsp;
	int ModeIQ;
	bool started;
	struct timespec deadline;

	void PushSample(double Frequency, unsigned level);
	public:
	plliqsender(uint64_t TuneFrequency, uint32_t SampleRate, int Mode);
	void Setppm(double ppm);
	void SetIQSample(uint32_t Index, std::complex<float> sample, int Harmonic);
	void SetFreqAmplitudeSample(uint32_t Index, std::complex<float> sample,
				    int Harmonic);
	void SetIQSamples(std::complex<float> *sample, size_t Size, int Harmonic);
	void SetMode(int Mode) {
		if (!ready) return;
		if (Mode != 0 && Mode != 1) Fail("invalid IQ mode");
		else ModeIQ = Mode;
	}
	int GetMode() { return ModeIQ; }
	void Retune(double Frequency, uint32_t SampleRate);
};

#endif
