#ifndef DEF_OOKBASESENDER
#define DEF_OOKBASESENDER

#include "stdint.h"
#include <cstddef>

/* Common interface for the OOK backends: the classic BCM2835 DMA path
 * (ookburst) and the Raspberry Pi 5 carrier-keying path (pllookburst).
 *
 * Symbols are one per symbol period: 0 keys the carrier off, anything
 * else keys it on. SetSymbols() blocks until the burst has been sent. */
class ookbasesender
{
	public:
	virtual ~ookbasesender() {}
	virtual bool ok() const { return true; }
	virtual int stop() { return 0; }
	virtual void SetSymbols(unsigned char *Symbols, uint32_t Size) = 0;
};

/* Timed variant: value/duration pairs with 10 us granularity, which is
 * what the remote-control replay tools (sendook) speak. */
class ooktimingbasesender
{
	public:
	typedef struct SampleOOKTiming
	{
		unsigned char value;
		size_t duration;   /* microseconds */
	} SampleOOKTiming;

	virtual ~ooktimingbasesender() {}
	virtual bool ok() const { return true; }
	virtual int stop() { return 0; }
	virtual void SendMessage(SampleOOKTiming *TabSymbols, size_t Size) = 0;
};

#endif
