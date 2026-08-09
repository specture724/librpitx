#ifndef DEF_PIOAMDMASYNC
#define DEF_PIOAMDMASYNC

#include "stdint.h"
#include <cstddef>
#include "pio_rp1_helper.h"
#include "ambasesender.h"

/* Raspberry Pi 5 (RP1) AM backend for rpitx's RFA mode.
 *
 * A 28-instruction PIO program takes (P, X, A) sample triples:
 * A != 0 -> carrier square wave for one sample period,
 * A == 0 -> pin low for the same period (OOK envelope, like rpitx's
 * PADS-based AM on the BCM2835). The carrier is a fixed square wave
 * (P = half-period count), so the output frequency is quantized in
 * steps of ~PIO_CLK/(2*(P+3)^2) - usable up to ~1 MHz for AM. */
class pioamdmasync:public ambasesender
{
	private:
	uint64_t tunefreq;
	uint32_t SampleRate;
	pio_rp1_t hdl;
	bool warned;
	uint32_t *pend;
	size_t pending_words;
	uint32_t *chunk;
	bool enabled;

	void enable_sm();
	void feed_words(const uint32_t *words, size_t count);
	void flush();
	public:
	pioamdmasync(uint64_t TuneFrequency, uint32_t SR, int Channel,
		     uint32_t FifoSize);
	~pioamdmasync();
	void SetAmSample(uint32_t Index, float Amplitude);
	void SetAmSamples(float *sample, size_t Size);
};

#endif
