#ifndef DEF_PHASEBASESENDER
#define DEF_PHASEBASESENDER

#include "stdint.h"
#include <cstddef>

/* Common interface for the phase (PSK) backends: the BCM2835 PWM serialiser
 * path (phasedmasync) and the Raspberry Pi 5 PIO path (piophasedmasync).
 *
 * Samples are phase indices in 0..NumberOfPhase-1. */
class phasebasesender
{
	public:
	virtual ~phasebasesender() {}
	virtual bool ok() const { return true; }
	virtual void SetPhaseSamples(int *sample, size_t Size) = 0;
	virtual int stop() { return 0; }
};

#endif
