#include "pllburst.h"
#include "rp1plan.h"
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

bool pllburstbase::Fail(const char *reason)
{
	ready = false;
	if (pi_is_rp1)
		disableclk(4);
	RestorePriority();
	fprintf(stderr, "pllburst: %s\n", reason);
	return false;
}

bool pllburstbase::StartClock()
{
	if (!tunefreq || tunefreq > RP1_PLL_VCO_MAX ||
	    !std::isfinite(subsamplerate) || subsamplerate <= 0 ||
	    subsamplerate > NS_PER_S || NS_PER_S / subsamplerate > 9e18)
		return Fail("invalid frequency or rate");
	if (!InitRP1Sender())
		return Fail("RP1 registers unavailable");
	SetAdvancedPllMode(true);
	SetRP1ModulationMode(true);
	KeyRP1Carrier(false);
	if (clkgpio::SetCenterFrequency(tunefreq, 0) < 0)
		return Fail("clock setup failed");
	enableclk(4);
	if (rp1_pad_saved_gpio < 0)
		return Fail("clock output unavailable");
	ready = true;
	return true;
}

bool pllburstbase::Begin(timespec &deadline)
{
	if (!ready) return false;
	RaisePriority();
	residual_ns = 0;
	if (clock_gettime(CLOCK_MONOTONIC, &deadline))
		return Fail(strerror(errno));
	return true;
}

bool pllburstbase::Hold(timespec &deadline, double ns)
{
	if (!rp1::advance(deadline, ns, residual_ns))
		return Fail("invalid duration");
	return WaitUntil(&deadline);
}

bool pllburstbase::WaitUntil(struct timespec *deadline)
{
	struct timespec now;
	if (clock_gettime(CLOCK_MONOTONIC, &now))
		return Fail(strerror(errno));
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
	// 短采样周期已进入忙等区间，避免为过期的时间点调用内核。
	if (now.tv_sec < sleep_to.tv_sec ||
	    (now.tv_sec == sleep_to.tv_sec && now.tv_nsec < sleep_to.tv_nsec))
	{
		int error;
		do {
			error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &sleep_to, NULL);
		} while (error == EINTR);
		if (error) return Fail(strerror(error));
	}
	while (now.tv_sec < deadline->tv_sec ||
	       (now.tv_sec == deadline->tv_sec && now.tv_nsec < deadline->tv_nsec))
	{
		if (clock_gettime(CLOCK_MONOTONIC, &now))
			return Fail(strerror(errno));
	}
	return true;
}

void pllburstbase::RaisePriority()
{
	if (sched_raised) return;
	struct sched_param sp;
	memset(&sp, 0, sizeof(sp));
	sched_saved_policy = sched_getscheduler(0);
	if (sched_saved_policy < 0 || sched_getparam(0, &saved_param))
		return;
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
	if (sched_setscheduler(0, sched_saved_policy, &saved_param))
	{
		perror("pllburst: restore scheduler");
		if (ready) disableclk(4);
		ready = false;
		return;
	}
	sched_raised = false;
}

pllburstbase::pllburstbase(uint64_t TuneFrequency, double SymbolRate,
			   size_t Upsample, float RatioRamp)
	: clkgpio(Deferred{}), tunefreq(TuneFrequency), upsample(Upsample ? Upsample : 1),
	  sched_saved_policy(-1), sched_raised(false)
{
	subsamplerate = SymbolRate * (double)upsample;
	ramp = !(RatioRamp > 0) ? 0 : RatioRamp >= 1 ? upsample :
		(size_t)((double)upsample * RatioRamp);
}

pllburstbase::~pllburstbase()
{
	RestorePriority();
}

//****************************** OOK ******************************

pllookburst::pllookburst(uint64_t TuneFrequency, float SymbolRate,
			 size_t Upsample, float RatioRamp)
	: PllSender(TuneFrequency, SymbolRate, Upsample, RatioRamp)
{
	if (!StartClock()) return;
	dbg_printf(1, "pllookburst: %.0f Hz carrier, %.3f symbols/s\n",
		   (double)TuneFrequency, subsamplerate / (double)upsample);
}

void pllookburst::SetSymbols(unsigned char *Symbols, uint32_t Size)
{
	if (!ready || Size == 0)
		return;
	if (!Symbols) { Fail("missing OOK symbols"); return; }

	/* One symbol lasts `upsample` sub-samples; OOK has nothing to ramp, so
	 * emit one keying event per symbol and hold it for the whole period. */
	double symbol_ns = NS_PER_S * (double)upsample / subsamplerate;

	struct timespec deadline;
	if (!Begin(deadline)) return;

	for (uint32_t i = 0; i < Size; i++)
	{
		clkgpio::KeyRP1Carrier(Symbols[i] != 0);
		if (!Hold(deadline, symbol_ns)) return;
	}
	clkgpio::KeyRP1Carrier(false);
	RestorePriority();
}

//************************** OOK (timed) **************************

pllooktiming::pllooktiming(uint64_t TuneFrequency, size_t MaxMessageDuration)
	: PllSender(TuneFrequency, 1e5, 1, 0.0)
{
	(void)MaxMessageDuration;   // durations are timed directly, nothing to render
	if (!StartClock()) return;
	dbg_printf(1, "pllooktiming: %.0f Hz carrier\n", (double)TuneFrequency);
}

void pllooktiming::SendMessage(SampleOOKTiming *TabSymbols, size_t Size)
{
	if (!ready || Size == 0)
		return;
	if (!TabSymbols) { Fail("missing timed OOK symbols"); return; }

	struct timespec deadline;
	if (!Begin(deadline)) return;

	for (size_t i = 0; i < Size; i++)
	{
		clkgpio::KeyRP1Carrier(TabSymbols[i].value != 0);
		if (!Hold(deadline, 1000.0 * TabSymbols[i].duration)) return;
	}
	clkgpio::KeyRP1Carrier(false);
	RestorePriority();
}

//****************************** FSK ******************************

pllfskburst::pllfskburst(uint64_t TuneFrequency, float SymbolRate,
			 float Deviation, size_t Upsample, float RatioRamp)
	: PllSender(TuneFrequency, SymbolRate, Upsample, RatioRamp),
	  freqdeviation(Deviation), warned_slow(false)
{
	if (!std::isfinite(Deviation)) { Fail("invalid FSK deviation"); return; }
	if (!StartClock()) return;
	dbg_printf(1, "pllfskburst: %.0f Hz carrier, %.3f symbols/s, "
		      "deviation %.3f Hz, upsample %zu, ramp %zu\n",
		   (double)TuneFrequency, subsamplerate / (double)upsample,
		   (double)Deviation, upsample, ramp);
}

void pllfskburst::Setppm(double ppm)
{
	if (!ready) return;
	if (!(fabs(ppm) <= 500000)) { Fail("invalid FSK ppm"); return; }
	clkgpio::Setppm(ppm);
}

bool pllfskburst::Retune(double Frequency)
{
	// One register write while the PLL stays locked. Only if the target has
	// walked outside the current VCO integer do we pay for a full retune -
	// which for these deviations essentially never happens.
	if (clkgpio::SetRP1FrequencyFast(Frequency))
		return true;
	if (!warned_slow)
	{
		dbg_printf(1, "pllfskburst: deviation crosses a VCO step, falling "
			      "back to full retunes\n");
		warned_slow = true;
	}
	return clkgpio::SetFrequency(Frequency - (double)tunefreq) == 0 || Fail("FSK retune failed");
}

void pllfskburst::SetSymbols(unsigned char *Symbols, uint32_t Size)
{
	if (!ready || Size == 0)
		return;
	if (!Symbols) { Fail("missing FSK symbols"); return; }

	double sub_ns = NS_PER_S / subsamplerate;

	struct timespec deadline;
	if (!Begin(deadline)) return;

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
			if (!Retune(f) || !Hold(deadline, sub_ns)) return;
		}
	}
	clkgpio::KeyRP1Carrier(false);
	RestorePriority();
}

//****************************** FM (paced) ******************************

pllfmsender::pllfmsender(uint64_t TuneFrequency, uint32_t SampleRate)
	: PllSender(TuneFrequency, SampleRate, 1, 0.0),
	  samplerate(SampleRate ? SampleRate : 1), pending_freq(0), pending_ns(0),
	  run_open(false), started(false), warned_fast(false)
{
	if (!StartClock()) return;
	dbg_printf(1, "pllfmsender: %.0f Hz carrier, %.0f samples/s "
		      "(runs of equal samples are coalesced)\n",
		   (double)TuneFrequency, samplerate);
}

pllfmsender::~pllfmsender()
{
	stop();
}

// Emit the run accumulated so far: one retune, then hold for its whole length.
void pllfmsender::Flush()
{
	if (!ready || !run_open)
		return;
	if (!clkgpio::SetRP1FrequencyFast(pending_freq) &&
	    clkgpio::SetFrequency(pending_freq - (double)tunefreq) < 0)
	{
		Fail("FM retune failed");
		return;
	}
	// 首批可能一直缓存在调用方结束前，首次实际输出时才开始计时。
	if (!started) {
		if (!Begin(deadline)) return;
		started = true;
	}
	clkgpio::KeyRP1Carrier(true);
	Hold(deadline, pending_ns);
	run_open = false;
	pending_ns = 0;
}

void pllfmsender::PushSample(double Frequency)
{
	if (!ready) return;
	if (!std::isfinite(Frequency) || Frequency <= 0 || Frequency > RP1_PLL_VCO_MAX)
	{
		Fail("invalid FM frequency");
		return;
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
	if (!ready) return;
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
	if (ready && Size && !sample) { Fail("missing FM samples"); return; }
	for (size_t i = 0; ready && i < Size; i++)
		PushSample((double)tunefreq + sample[i]);
}

void pllfskburst::SetCenterFrequency(uint64_t Frequency, int Bandwidth)
{
	if (!ready) return;
	if (clkgpio::SetCenterFrequency(Frequency, Bandwidth) < 0)
		Fail("FSK center frequency failed");
	else
		tunefreq = Frequency;
}

// 将导通区间放在采样周期中央。低采样率时细分周期，保持开关频率在音频带外。
void pllburstbase::Envelope(timespec &deadline, double rate, unsigned level)
{
	double ns = NS_PER_S / rate;
	if (!level || level == 8) {
		if (rp1_keyed != (level != 0)) KeyRP1Carrier(level != 0);
		Hold(deadline, ns);
		return;
	}
	unsigned cycles = unsigned(std::ceil(48000.0 / rate));
	double period = ns / cycles;
	double on = period * level / 8;
	double side = (period - on) / 2;
	if (rp1_keyed) KeyRP1Carrier(false);
	for (unsigned i = 0; ready && i < cycles; ++i) {
		if (!Hold(deadline, side)) return;
		KeyRP1Carrier(true);
		if (!Hold(deadline, on)) return;
		KeyRP1Carrier(false);
		if (!Hold(deadline, side)) return;
	}
}

pllamsender::pllamsender(uint64_t TuneFrequency, uint32_t SampleRate)
	: PllSender(TuneFrequency, SampleRate, 1, 0.0),
	  samplerate(SampleRate), started(false)
{
	if (!StartClock()) return;
	dbg_printf(1, "pllamsender: %.0f Hz carrier, %.0f samples/s (PWM)\n",
		   (double)TuneFrequency, samplerate);
}

pllamsender::~pllamsender()
{
	stop();
}

void pllamsender::PushSample(float Amplitude)
{
	if (!ready) return;
	if (!std::isfinite(Amplitude)) { Fail("invalid AM amplitude"); return; }
	if (!started) {
		if (!Begin(deadline)) return;
		started = true;
	}
	Envelope(deadline, samplerate, rp1::am_level(Amplitude));
}

void pllamsender::SetAmSample(uint32_t Index, float Amplitude)
{
	(void)Index;
	PushSample(Amplitude);
}

void pllamsender::SetAmSamples(float *sample, size_t Size)
{
	if (ready && Size && !sample) { Fail("missing AM samples"); return; }
	for (size_t i = 0; ready && i < Size; i++)
		PushSample(sample[i]);
}

//****************************** IQ (polar) ******************************

plliqsender::plliqsender(uint64_t TuneFrequency, uint32_t SampleRate, int Mode)
	: PllSender(TuneFrequency, SampleRate, 1, 0.0),
	  samplerate(SampleRate ? SampleRate : 1), mydsp(SampleRate),
	  ModeIQ(Mode), started(false)
{
	if (Mode != 0 && Mode != 1) { Fail("invalid IQ mode"); return; }
	if (!StartClock()) return;
	dbg_printf(1, "plliqsender: %.0f Hz carrier, %.0f samples/s, mode %d "
		      "(polar: PLL frequency + PWM)\n",
		   (double)TuneFrequency, samplerate, ModeIQ);
}

void plliqsender::Setppm(double ppm)
{
	if (!ready) return;
	if (!(fabs(ppm) <= 500000)) { Fail("invalid IQ ppm"); return; }
	clkgpio::Setppm(ppm);
}

void plliqsender::Retune(double Frequency, uint32_t SR)
{
	if (!ready) return;
	KeyRP1Carrier(false);
	if (!std::isfinite(Frequency) || Frequency < 1 || Frequency > RP1_PLL_VCO_MAX ||
	    SR > NS_PER_S || clkgpio::SetCenterFrequency((uint64_t)Frequency, 0) < 0)
	{
		Fail("IQ center frequency failed");
		return;
	}
	tunefreq = (uint64_t)Frequency;
	if (SR)
		samplerate = SR;
	mydsp = dsp(samplerate);
	started = false;
	RestorePriority();
}

void plliqsender::PushSample(double Frequency, unsigned level)
{
	if (!ready) return;
	if (!std::isfinite(Frequency) || Frequency <= 0 || Frequency > RP1_PLL_VCO_MAX)
	{
		Fail("invalid IQ frequency");
		return;
	}
	if (!started)
	{
		if (!Begin(deadline)) return;
		started = true;
	}
	if (level)
	{
		if (!SetRP1FrequencyFast(Frequency) && SetFrequency(Frequency - (double)tunefreq) < 0)
		{
			Fail("IQ retune failed");
			return;
		}
	}
	Envelope(deadline, samplerate, level);
}

void plliqsender::SetIQSample(uint32_t Index, std::complex<float> sample,
			      int Harmonic)
{
	(void)Index;
	if (!ready) return;
	if (Harmonic <= 0 || !std::isfinite(sample.real()) || !std::isfinite(sample.imag()))
	{
		Fail("invalid IQ sample");
		return;
	}
	mydsp.pushsample(sample);
	if (!std::isfinite(mydsp.amplitude)) { Fail("invalid IQ envelope"); return; }
	PushSample((double)tunefreq + mydsp.frequency / Harmonic,
		   rp1::iq_level(mydsp.amplitude));
}

void plliqsender::SetFreqAmplitudeSample(uint32_t Index,
					 std::complex<float> sample,
					 int Harmonic)
{
	(void)Index;
	if (!ready) return;
	if (Harmonic <= 0 || !std::isfinite(sample.real()) || !std::isfinite(sample.imag()))
		Fail("invalid frequency/amplitude sample");
	else
		PushSample((double)tunefreq + sample.real() / Harmonic,
			   rp1::spectrum_level(sample.imag()));
}

void plliqsender::SetIQSamples(std::complex<float> *sample, size_t Size,
			       int Harmonic)
{
	if (ready && Size && !sample) { Fail("missing IQ samples"); return; }
	for (size_t i = 0; ready && i < Size; i++)
	{
		if (ModeIQ == 0)
			SetIQSample((uint32_t)i, sample[i], Harmonic);
		else
			SetFreqAmplitudeSample((uint32_t)i, sample[i], Harmonic);
	}
}
