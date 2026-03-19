#include <cmath>
#include "daisy_seed.h"
#include "daisysp.h"
using namespace daisy;
using namespace daisysp;

class CalibratedAnalog
{
public:
    CalibratedAnalog() : minVal(65535), maxVal(0), locked(false) {}

    CalibratedAnalog(uint16_t initialMin, uint16_t initialMax)
        : minVal(initialMin), maxVal(initialMax), locked(true) {}

    float Process(uint16_t rawVal)
    {
        uint16_t raw = rawVal;

        if(!locked)  // Only auto-calibrate if not locked
        {
            if(raw < minVal) minVal = raw;
            if(raw > maxVal) maxVal = raw;
        }

        float norm = (float)(raw - minVal) / fmaxf((maxVal - minVal), 1.0f);
        norm = fclamp(norm, 0.0f, 1.0f);
        norm = 1.0f - norm;  // Invert the value

        return norm;
    }

    void Unlock() { locked = false; }
    void Lock() { locked = true; }

    void Reset(uint16_t defaultMin = 0, uint16_t defaultMax = 65535)
    {
        minVal = defaultMin;
        maxVal = defaultMax;
        locked = true;
    }

private:
    uint16_t minVal;
    uint16_t maxVal;
    bool locked;
};
