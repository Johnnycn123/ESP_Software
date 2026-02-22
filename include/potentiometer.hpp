#ifndef POTENTIOMETER_HPP
#define POTENTIMETER_HPP


class Potentiometer
{

private:
    AnalogIn inputSignal;
    float VDD, currentSampleNorm, currentSampleVolts;

public:
    Potentiometer(PinName pin, float v) : inputSignal(pin), VDD(v) {}
    float amplitudeVolts(void)
    {
        return (inputSignal.read()*VDD);
    }

    float amplitudeNorm(void)
    {
        return inputSignal.read();
    }

    void sample(void)
    {
        currentSampleNorm = inputSignal.read();
        currentSampleVolts = currentSampleNorm*VDD;
    }

    const float getCurrentSampleNorm(void)
    {
        return currentSampleNorm;
    }

    const float getCurrentSampleVolts(void)
    {
        return currentSampleVolts;
    }
};


class SamplingPotentiometer : public Potentiometer {
    private:
        float samplingFrequency, samplingPeriod;
        Ticker sampler;
    public:
        SamplingPotentiometer(PinName p, float v, float fs) : Potentiometer(p, v), samplingFrequency(fs), samplingPeriod(1.0f/fs) {
            sampler.attach(callback(this, &SamplingPotentiometer::sample), samplingPeriod);
        }
};


#endif
