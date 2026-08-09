#ifndef DEF_PIOFMDMASYNC
#define DEF_PIOFMDMASYNC

#include "stdint.h"
#include <cstddef>
#include "pio_rp1_helper.h"
#include "fmbasesender.h"

/*
 * Raspberry Pi 5 (RP1) FM backend for rpitx's RF mode.
 *
 * ngfmdmasync drives the old BCM2835 PLL+DMA hardware which does not
 * exist on the RP1. This class replaces it with the RP1 PIO path:
 * a 16-instruction PIO program on SM0 generates a variable-period
 * square wave on GPIO4; frequency samples (deviation in Hz) are
 * converted to (P, X) period words and fed through the rp1-pio
 * driver's DMA (/dev/pio0, paced by the PIO TX DREQ).
 *
 * Constraints of the current program:
 *   - carrier = PIO_CLK / (2 * (P+3)), P >= 1  -> ceiling ~25 MHz
 *   - X >= 2  -> sample rate must stay <= carrier
 *   - integer half-periods give coarse steps at HF (fine below ~1 MHz)
 */
class piofmdmasync:public fmbasesender
{
	private:
	uint64_t tunefreq;
	uint32_t SampleRate;
	pio_rp1_t hdl;
	bool warned;
	uint32_t *pend;      // pending (P,X) words waiting for a full chunk
	size_t pending_words;
	uint32_t *chunk;     // 1024-byte feed chunk
	bool enabled;

	void enable_sm();
	void feed_words(const uint32_t *words, size_t count);
	void flush();
	public:
	piofmdmasync(uint64_t TuneFrequency, uint32_t SR, int Channel,
		     uint32_t FifoSize, bool UsePwm=false);
	~piofmdmasync();
	void SetFrequencySample(uint32_t Index, float Frequency);
	void SetFrequencySamples(float *sample, size_t Size);
};

#endif
