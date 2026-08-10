#ifndef DEF_PIOIQDMASYNC
#define DEF_PIOIQDMASYNC

#include "stdint.h"
#include <cstddef>
#include <complex>
#include "pio_rp1_helper.h"
#include "iqbasesender.h"
#include "dsp.h"

/* Raspberry Pi 5 (RP1) IQ backend for rpitx's IQ / IQFLOAT modes.
 *
 * Like the original, the complex baseband is converted to polar form:
 * the phase derivative gives the instantaneous frequency deviation
 * (carrier period P per sample) and the envelope gives the OOK
 * amplitude (A). The 28-instruction PIO program feeds (P, X, A)
 * triples, so IQ = FM carrier + OOK envelope (usable up to ~1 MHz). */
class pioiqdmasync:public iqbasesender
{
	private:
	uint64_t tunefreq;
	uint32_t SampleRate;
	pio_rp1_t hdl;
	dsp mydsp;
	bool warned;
	uint32_t *pend;
	size_t pending_words;
	uint32_t *chunk;
	bool enabled;
	int ModeIQ;

	void enable_sm();
	void feed_words(const uint32_t *words, size_t count);
	void flush();
	void push_sample(std::complex<float> sample, int Harmonic);
	public:
	pioiqdmasync(uint64_t TuneFrequency, uint32_t SR, int Channel,
		     uint32_t FifoSize, int Mode);
	~pioiqdmasync();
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
