#include "pioiqdmasync.h"

pioiqdmasync::pioiqdmasync(uint64_t hz, uint32_t rate, int, uint32_t, int mode)
	: tunefreq(hz), SampleRate(rate), mydsp(rate), ModeIQ(mode)
{
	if ((mode != 0 && mode != 1) ||
	    !setup(hz, rate, rp1::Wave::Off))
		fail("IQ initialization failed");
}

void pioiqdmasync::Setppm(double ppm)
{
	if (ppm != 0) fail("fixed PIO clock does not support ppm trim");
}

void pioiqdmasync::SetIQSample(uint32_t, std::complex<float> sample, int harmonic)
{
	if (!hdl.ok) return;
	if (harmonic <= 0 || !std::isfinite(sample.real()) || !std::isfinite(sample.imag()))
		return fail("invalid IQ sample");
	mydsp.pushsample(sample);
	if (!std::isfinite(mydsp.amplitude)) return fail("invalid IQ envelope");
	encode(double(tunefreq) + mydsp.frequency / harmonic, SampleRate,
	       rp1::Wave::On, rp1::iq_level(mydsp.amplitude));
}

void pioiqdmasync::SetFreqAmplitudeSample(uint32_t, std::complex<float> sample,
					 int harmonic)
{
	if (harmonic <= 0 || !std::isfinite(sample.imag()))
		return fail("invalid frequency/amplitude sample");
	encode(double(tunefreq) + double(sample.real()) / harmonic, SampleRate,
	       rp1::Wave::On, rp1::spectrum_level(sample.imag()));
}

void pioiqdmasync::SetIQSamples(std::complex<float> *sample, size_t size, int harmonic)
{
	if (size && !sample) return fail("missing IQ samples");
	for (size_t i = 0; hdl.ok && i < size; ++i) {
		if (ModeIQ == 0)
			SetIQSample(i, sample[i], harmonic);
		else
			SetFreqAmplitudeSample(i, sample[i], harmonic);
	}
}

void pioiqdmasync::Retune(double hz, uint32_t rate)
{
	if (!hdl.ok) return;
	if (!rate) rate = SampleRate;
	if (!(hz >= 1 && hz <= RPITX_PIO_MAX_CARRIER) || rate > RPITX_PIO_MAX_CARRIER ||
	    rp1::use_serial(hz) != rp1::use_serial(tunefreq))
		return fail("invalid IQ retune");
	flush();
	if (!hdl.ok) return;
	tunefreq = uint64_t(hz);
	SampleRate = rate;
	mydsp = dsp(rate);
	reset_rate();
}
