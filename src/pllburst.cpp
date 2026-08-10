#include "pllburst.h"
#include "util.h"
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sched.h>
#include <errno.h>
#include <unistd.h>
#include <math.h>

#define NS_PER_S 1000000000.0
/* Sleep up to this far from the deadline, then spin for the rest. Long enough
 * to cover the wakeup latency of clock_nanosleep, short enough not to burn a
 * core for the whole symbol. */
#define SPIN_MARGIN_NS 60000
/* Longest run of identical samples that may be coalesced before it has to be
 * played out. Without a cap, a held tone would be accumulated for the whole
 * message and the Set*Samples() calls would return instantly instead of
 * pacing - the tools rely on those calls blocking. 10 ms still collapses a
 * 22 ms RTTY symbol from ~2200 register writes to three. */
#define MAX_RUN_NS 10000000.0

void pllburstbase::AddNanos(struct timespec *t, double ns)
{
	double total = (double)t->tv_nsec + ns;
	time_t secs = (time_t)floor(total / NS_PER_S);
	t->tv_sec += secs;
	t->tv_nsec = (long)llround(total - (double)secs * NS_PER_S);
	if (t->tv_nsec >= 1000000000L)
	{
		t->tv_nsec -= 1000000000L;
		t->tv_sec += 1;
	}
}

void pllburstbase::WaitUntil(struct timespec *deadline)
{
	struct timespec sleep_to = *deadline;
	if (sleep_to.tv_nsec >= SPIN_MARGIN_NS)
	{
		sleep_to.tv_nsec -= SPIN_MARGIN_NS;
	}
	else
	{
		sleep_to.tv_sec -= 1;
		sleep_to.tv_nsec += 1000000000L - SPIN_MARGIN_NS;
	}
	clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &sleep_to, NULL);

	struct timespec now;
	do
	{
		clock_gettime(CLOCK_MONOTONIC, &now);
	} while (now.tv_sec < deadline->tv_sec ||
		 (now.tv_sec == deadline->tv_sec && now.tv_nsec < deadline->tv_nsec));
}

void pllburstbase::RaisePriority()
{
	struct sched_param sp;
	memset(&sp, 0, sizeof(sp));
	sched_saved_policy = sched_getscheduler(0);
	sp.sched_priority = 50;
	if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0)
	{
		sched_raised = true;
	}
	else
	{
		dbg_printf(1, "pllburst: no SCHED_FIFO (%s), symbol timing will be "
			      "noisier\n", strerror(errno));
	}
}

void pllburstbase::RestorePriority()
{
	if (!sched_raised)
		return;
	struct sched_param sp;
	memset(&sp, 0, sizeof(sp));
	sched_setscheduler(0, sched_saved_policy < 0 ? SCHED_OTHER : sched_saved_policy, &sp);
	sched_raised = false;
}

pllburstbase::pllburstbase(uint64_t TuneFrequency, double SymbolRate,
			   size_t Upsample, float RatioRamp)
	: tunefreq(TuneFrequency), upsample(Upsample ? Upsample : 1),
	  sched_saved_policy(-1), sched_raised(false)
{
	subsamplerate = SymbolRate * (double)upsample;
	ramp = (size_t)((double)upsample * RatioRamp);
	if (ramp > upsample)
		ramp = upsample;
}

pllburstbase::~pllburstbase()
{
	RestorePriority();
}

//****************************** OOK ******************************

pllookburst::pllookburst(uint64_t TuneFrequency, float SymbolRate,
			 size_t Upsample, float RatioRamp)
	: pllburstbase(TuneFrequency, SymbolRate, Upsample, RatioRamp)
{
	clkgpio::SetAdvancedPllMode(true);
	clkgpio::SetCenterFrequency(TuneFrequency, 0);
	clkgpio::SetFrequency(0);
	clkgpio::enableclk(4);        // redirected to GPIO6 in the high band
	clkgpio::KeyRP1Carrier(false);
	dbg_printf(1, "pllookburst: %.0f Hz carrier, %.3f symbols/s\n",
		   (double)TuneFrequency, subsamplerate / (double)upsample);
}

pllookburst::~pllookburst()
{
	clkgpio::KeyRP1Carrier(false);
	clkgpio::disableclk(4);
}

void pllookburst::SetSymbols(unsigned char *Symbols, uint32_t Size)
{
	if (Size == 0)
		return;

	/* One symbol lasts `upsample` sub-samples; OOK has nothing to ramp, so
	 * emit one keying event per symbol and hold it for the whole period. */
	double symbol_ns = NS_PER_S * (double)upsample / subsamplerate;

	RaisePriority();
	struct timespec deadline;
	clock_gettime(CLOCK_MONOTONIC, &deadline);

	for (uint32_t i = 0; i < Size; i++)
	{
		clkgpio::KeyRP1Carrier(Symbols[i] != 0);
		AddNanos(&deadline, symbol_ns);
		WaitUntil(&deadline);
	}
	clkgpio::KeyRP1Carrier(false);
	RestorePriority();
}

//************************** OOK (timed) **************************

pllooktiming::pllooktiming(uint64_t TuneFrequency, size_t MaxMessageDuration)
	: pllburstbase(TuneFrequency, 1e5, 1, 0.0)
{
	(void)MaxMessageDuration;   // durations are timed directly, nothing to render
	clkgpio::SetAdvancedPllMode(true);
	clkgpio::SetCenterFrequency(TuneFrequency, 0);
	clkgpio::SetFrequency(0);
	clkgpio::enableclk(4);
	clkgpio::KeyRP1Carrier(false);
	dbg_printf(1, "pllooktiming: %.0f Hz carrier\n", (double)TuneFrequency);
}

pllooktiming::~pllooktiming()
{
	clkgpio::KeyRP1Carrier(false);
	clkgpio::disableclk(4);
}

void pllooktiming::SendMessage(SampleOOKTiming *TabSymbols, size_t Size)
{
	if (Size == 0)
		return;

	RaisePriority();
	struct timespec deadline;
	clock_gettime(CLOCK_MONOTONIC, &deadline);

	for (size_t i = 0; i < Size; i++)
	{
		clkgpio::KeyRP1Carrier(TabSymbols[i].value != 0);
		AddNanos(&deadline, 1000.0 * (double)TabSymbols[i].duration);
		WaitUntil(&deadline);
	}
	clkgpio::KeyRP1Carrier(false);
	RestorePriority();
}

//****************************** FSK ******************************

pllfskburst::pllfskburst(uint64_t TuneFrequency, float SymbolRate,
			 float Deviation, size_t Upsample, float RatioRamp)
	: pllburstbase(TuneFrequency, SymbolRate, Upsample, RatioRamp),
	  freqdeviation(Deviation), warned_slow(false)
{
	clkgpio::SetAdvancedPllMode(true);
	// Keep the delta-sigma modulator alive even if the plan comes out
	// integer-N, otherwise the fbdiv_frac writes below do nothing.
	clkgpio::SetRP1ModulationMode(true);
	clkgpio::SetCenterFrequency(TuneFrequency, Deviation * 10);
	clkgpio::SetFrequency(0);
	clkgpio::enableclk(4);
	clkgpio::KeyRP1Carrier(false);
	dbg_printf(1, "pllfskburst: %.0f Hz carrier, %.3f symbols/s, "
		      "deviation %.3f Hz, upsample %zu, ramp %zu\n",
		   (double)TuneFrequency, subsamplerate / (double)upsample,
		   (double)Deviation, upsample, ramp);
}

pllfskburst::~pllfskburst()
{
	clkgpio::KeyRP1Carrier(false);
	clkgpio::disableclk(4);
}

void pllfskburst::Setppm(double ppm)
{
	clkgpio::Setppm(ppm);
}

void pllfskburst::Retune(double Frequency)
{
	// One register write while the PLL stays locked. Only if the target has
	// walked outside the current VCO integer do we pay for a full retune -
	// which for these deviations essentially never happens.
	if (clkgpio::SetRP1FrequencyFast(Frequency))
		return;
	if (!warned_slow)
	{
		dbg_printf(1, "pllfskburst: deviation crosses a VCO step, falling "
			      "back to full retunes\n");
		warned_slow = true;
	}
	clkgpio::SetFrequency(Frequency - (double)tunefreq);
}

void pllfskburst::SetSymbols(unsigned char *Symbols, uint32_t Size)
{
	if (Size == 0)
		return;

	double sub_ns = NS_PER_S / subsamplerate;

	RaisePriority();
	struct timespec deadline;
	clock_gettime(CLOCK_MONOTONIC, &deadline);

	clkgpio::KeyRP1Carrier(true);
	for (uint32_t i = 0; i < Size; i++)
	{
		double f0 = (double)tunefreq + (double)freqdeviation * Symbols[i];
		double f1 = (i + 1 < Size)
				    ? (double)tunefreq + (double)freqdeviation * Symbols[i + 1]
				    : f0;

		for (size_t j = 0; j < upsample; j++)
		{
			// flat for the body of the symbol, then interpolate into
			// the next one over the ramp tail (same shape as the
			// BCM2835 path, which FT8/corel8 rely on)
			double f = f0;
			if (ramp && j >= upsample - ramp)
				f = f0 + (f1 - f0) * (double)(j - (upsample - ramp)) /
					 (double)ramp;
			Retune(f);
			AddNanos(&deadline, sub_ns);
			WaitUntil(&deadline);
		}
	}
	clkgpio::KeyRP1Carrier(false);
	RestorePriority();
}

//****************************** FM (paced) ******************************

pllfmsender::pllfmsender(uint64_t TuneFrequency, uint32_t SampleRate)
	: pllburstbase(TuneFrequency, SampleRate, 1, 0.0),
	  samplerate(SampleRate ? SampleRate : 1), pending_freq(0), pending_ns(0),
	  run_open(false), started(false), warned_fast(false)
{
	clkgpio::SetAdvancedPllMode(true);
	clkgpio::SetRP1ModulationMode(true);
	clkgpio::SetCenterFrequency(TuneFrequency, SampleRate);
	clkgpio::SetFrequency(0);
	clkgpio::enableclk(4);
	dbg_printf(1, "pllfmsender: %.0f Hz carrier, %.0f samples/s "
		      "(runs of equal samples are coalesced)\n",
		   (double)TuneFrequency, samplerate);
}

pllfmsender::~pllfmsender()
{
	Flush();
	clkgpio::KeyRP1Carrier(false);
	clkgpio::disableclk(4);
}

// Emit the run accumulated so far: one retune, then hold for its whole length.
void pllfmsender::Flush()
{
	if (!run_open)
		return;
	if (!clkgpio::SetRP1FrequencyFast(pending_freq))
		clkgpio::SetFrequency(pending_freq - (double)tunefreq);
	AddNanos(&deadline, pending_ns);
	WaitUntil(&deadline);
	run_open = false;
	pending_ns = 0;
}

void pllfmsender::PushSample(double Frequency)
{
	if (!started)
	{
		RaisePriority();
		clock_gettime(CLOCK_MONOTONIC, &deadline);
		clkgpio::KeyRP1Carrier(true);
		started = true;
	}

	double sample_ns = NS_PER_S / samplerate;

	if (run_open && Frequency == pending_freq)
	{
		pending_ns += sample_ns;   // same tone, just extend the run
		if (pending_ns >= MAX_RUN_NS)
			Flush();
		return;
	}
	Flush();
	pending_freq = Frequency;
	pending_ns = sample_ns;
	run_open = true;

	if (!warned_fast && sample_ns < 3000.0)
	{
		dbg_printf(1, "pllfmsender: %.0f Hz sample rate leaves %.1f us per "
			      "change; timing will be jittery if the signal is not "
			      "mostly constant\n", samplerate, sample_ns / 1000.0);
		warned_fast = true;
	}
}

void pllfmsender::SetFrequencySample(uint32_t Index, float Frequency)
{
	(void)Index;
	PushSample((double)tunefreq + Frequency);
}

void pllfmsender::SetFrequencySamples(float *sample, size_t Size)
{
	for (size_t i = 0; i < Size; i++)
		PushSample((double)tunefreq + sample[i]);
}

void pllfskburst::SetCenterFrequency(uint64_t Frequency, int Bandwidth)
{
	tunefreq = Frequency;
	clkgpio::SetCenterFrequency(Frequency, Bandwidth);
	clkgpio::SetFrequency(0);
}

//****************************** AM (keyed) ******************************

pllamsender::pllamsender(uint64_t TuneFrequency, uint32_t SampleRate)
	: pllburstbase(TuneFrequency, SampleRate, 1, 0.0),
	  samplerate(SampleRate ? SampleRate : 1), pending_on(false),
	  pending_ns(0), run_open(false), started(false)
{
	clkgpio::SetAdvancedPllMode(true);
	clkgpio::SetCenterFrequency(TuneFrequency, 0);
	clkgpio::SetFrequency(0);
	clkgpio::enableclk(4);
	clkgpio::KeyRP1Carrier(false);
	dbg_printf(1, "pllamsender: %.0f Hz carrier, %.0f samples/s (OOK envelope)\n",
		   (double)TuneFrequency, samplerate);
}

pllamsender::~pllamsender()
{
	Flush();
	clkgpio::KeyRP1Carrier(false);
	clkgpio::disableclk(4);
}

void pllamsender::Flush()
{
	if (!run_open)
		return;
	clkgpio::KeyRP1Carrier(pending_on);
	AddNanos(&deadline, pending_ns);
	WaitUntil(&deadline);
	run_open = false;
	pending_ns = 0;
}

void pllamsender::PushSample(float Amplitude)
{
	if (!started)
	{
		RaisePriority();
		clock_gettime(CLOCK_MONOTONIC, &deadline);
		started = true;
	}
	bool on = (fabsf(Amplitude) > 0.01f);
	double sample_ns = NS_PER_S / samplerate;

	if (run_open && on == pending_on)
	{
		pending_ns += sample_ns;
		if (pending_ns >= MAX_RUN_NS)
			Flush();
		return;
	}
	Flush();
	pending_on = on;
	pending_ns = sample_ns;
	run_open = true;
}

void pllamsender::SetAmSample(uint32_t Index, float Amplitude)
{
	(void)Index;
	PushSample(Amplitude);
}

void pllamsender::SetAmSamples(float *sample, size_t Size)
{
	for (size_t i = 0; i < Size; i++)
		PushSample(sample[i]);
}

//****************************** IQ (polar) ******************************

plliqsender::plliqsender(uint64_t TuneFrequency, uint32_t SampleRate, int Mode)
	: pllburstbase(TuneFrequency, SampleRate, 1, 0.0),
	  samplerate(SampleRate ? SampleRate : 1), mydsp(SampleRate),
	  ModeIQ(Mode), started(false)
{
	clkgpio::SetAdvancedPllMode(true);
	clkgpio::SetRP1ModulationMode(true);
	clkgpio::SetCenterFrequency(TuneFrequency, SampleRate);
	clkgpio::SetFrequency(0);
	clkgpio::enableclk(4);
	clkgpio::KeyRP1Carrier(false);
	dbg_printf(1, "plliqsender: %.0f Hz carrier, %.0f samples/s, mode %d "
		      "(polar: PLL frequency + keyed envelope)\n",
		   (double)TuneFrequency, samplerate, ModeIQ);
}

plliqsender::~plliqsender()
{
	clkgpio::KeyRP1Carrier(false);
	clkgpio::disableclk(4);
}

void plliqsender::Setppm(double ppm)
{
	clkgpio::Setppm(ppm);
}

void plliqsender::Retune(double Frequency, uint32_t SR)
{
	tunefreq = (uint64_t)Frequency;
	if (SR)
		samplerate = SR;
	clkgpio::SetCenterFrequency((uint64_t)Frequency, (int)samplerate);
	clkgpio::SetFrequency(0);
}

void plliqsender::PushSample(double Frequency, bool on)
{
	if (!started)
	{
		RaisePriority();
		clock_gettime(CLOCK_MONOTONIC, &deadline);
		started = true;
	}
	if (!clkgpio::SetRP1FrequencyFast(Frequency))
		clkgpio::SetFrequency(Frequency - (double)tunefreq);
	clkgpio::KeyRP1Carrier(on);
	AddNanos(&deadline, NS_PER_S / samplerate);
	WaitUntil(&deadline);
}

void plliqsender::SetIQSample(uint32_t Index, std::complex<float> sample,
			      int Harmonic)
{
	(void)Index;
	mydsp.pushsample(sample);
	PushSample((double)tunefreq + mydsp.frequency / Harmonic,
		   fabs(mydsp.amplitude) >= 0.125);
}

void plliqsender::SetFreqAmplitudeSample(uint32_t Index,
					 std::complex<float> sample,
					 int Harmonic)
{
	(void)Index;
	PushSample((double)tunefreq + sample.real() / Harmonic,
		   roundf(sample.imag()) >= 1.0f);
}

void plliqsender::SetIQSamples(std::complex<float> *sample, size_t Size,
			       int Harmonic)
{
	for (size_t i = 0; i < Size; i++)
	{
		if (ModeIQ == 0)
			SetIQSample((uint32_t)i, sample[i], Harmonic);
		else
			SetFreqAmplitudeSample((uint32_t)i, sample[i], Harmonic);
	}
}
