#pragma once
#include "daisysp.h"
#include "daisy.h"
using namespace daisysp;
using namespace daisy;

struct Rungler {
    Oscillator osc1;
    Oscillator osc2;
    Svf masterFilter1;

    float lastClockState;
    int clockNumber;
    int clockCount;
    int cutoffMult;
    int mode;

    // Params
    float osc1Freq, osc2Freq, feedback1, feedback2, amp, cutoffKick, cutoff, resonance, filterFM;
    uint8_t shiftRegister, lastSRbit;
    bool isInitialized;

    float target_morph_x = 0.f;
    float target_morph_y = 0.f;
    float smoothed_morph_x = 0.f;
    float smoothed_morph_y = 0.f;
    const float morph_smooth_rate = 0.03f; 
    bool enableSwitching = true;
    bool lfoEnabled = false;
    bool interceptShift = false;
    float kickAmount = 2000.f; 

    void Init(float samplerate) {
        osc1.Init(samplerate);
        osc1.SetWaveform(Oscillator::WAVE_TRI);
        osc1.SetFreq(100.0f);
        osc1.SetAmp(1.0f);
        
        osc2.Init(samplerate);
        osc2.SetWaveform(Oscillator::WAVE_TRI);
        osc2.SetFreq(50.0f);
        osc2.SetAmp(1.0f);
        
        masterFilter1.Init(samplerate);
        masterFilter1.SetFreq(2000.0f);
        masterFilter1.SetRes(0.8f);

        shiftRegister = 0b00110010;
        lastClockState = 0.0f;
        clockNumber = 4;
        clockCount = 0;
        amp = 1;

        osc1Freq = 100.0f;
        osc2Freq = 10.0f;
        feedback1 = 0.5f;
        feedback2 = 0.5f;

        mode = 1;

        isInitialized = true;
    }

    float Process() {
        //init check
        if (!isInitialized) 
        {
            return 0.f;
        }

        // generate oscillator outputs sample per sample
        float osc1Out = osc1.Process();
        float osc2Out = osc2.Process();
        
        // derive clock signal from osc2
        float clockSignal = osc2Out > 0.0f ? 1.0f : 0.0f;

        // on rising edge of clock signal
        if (clockSignal > lastClockState) 
        {
            clockCount++;
            // wrap clock count back to zero and update shift register
            if (clockCount == clockNumber) 
            {
                clockCount = 0;

                // get current oscillator output bit. 1 if positive, 0 if negative.
                bool osc1Bit = osc1Out > 0.0f;

                // shift register operation
                bool lastBit = (shiftRegister & 0x01) != 0;

                // XOR the current oscillator bit with the last bit of the shift register
                bool newBit = osc1Bit ^ lastBit;

                if (interceptShift)
                {
                    newBit = !newBit;
                    shiftRegister = 0b11101011;
                }
                
                // shift the register and insert the new bit to the left most position of the 8-bit register based on XOR result 
                shiftRegister = (shiftRegister >> 1) | (newBit ? 0x80 : 0x00);         
            }
        }
        // update last clock state
        lastClockState = clockSignal;

         // normalize output of shift register
        float runglerOut1 = shiftRegister / 255.0f;

        // last three/four bits for second output
        uint8_t lastFour = shiftRegister & 0x0F;
        float runglerOut2 = lastFour / 15.f;

        // transient detection 
        uint8_t srEdge = (shiftRegister ^ lastSRbit) & 0x80; 
        lastSRbit = shiftRegister;

        if(srEdge)
        {
            cutoffKick = 1.0f; // trigger kick
        }
        cutoffKick *= 0.9999f; // decay kick
        
        // exponential frequency modulation
        float feedbackScale1 = 4.0f;
        float feedbackScale2 = 3.0f;
        float modOsc1Freq = osc1Freq * powf(2.0f, feedback1 * feedbackScale1 * (runglerOut1 - 0.5f));
        float modOsc2Freq = osc2Freq * powf(2.0f, feedback2 * feedbackScale2 * (runglerOut2 - 0.5f));        
        osc1.SetFreq(modOsc1Freq);
        osc2.SetFreq(modOsc2Freq);

        float low1   = masterFilter1.Low();
        float high1  = masterFilter1.High();
        float band1  = masterFilter1.Band();
        float notch1 = masterFilter1.Peak();  

        float baseCutoff = modOsc2Freq * cutoffMult;
        float combinedCutoff = baseCutoff + (cutoffKick * kickAmount);
        combinedCutoff = fclamp(combinedCutoff, 20.f, 18000.f);

        switch (mode)
        {
        case 0:
            masterFilter1.SetFreq(combinedCutoff); 
            break;
        case 1:
            masterFilter1.SetFreq(cutoff);
            masterFilter1.SetRes(resonance);
            break;
        default:
            masterFilter1.SetFreq(cutoff);
            masterFilter1.SetRes(resonance);
            break;
        }
        
        float mixSig = (osc1Out * 0.3f) + (osc2Out * 0.3f);
        masterFilter1.Process(mixSig);
        
        if (!enableSwitching) 
        {
            target_morph_x = 1.f;
            target_morph_y = 0.f;
        }
  
        smoothed_morph_x += (target_morph_x - smoothed_morph_x) * morph_smooth_rate;
        smoothed_morph_y += (target_morph_y - smoothed_morph_y) * morph_smooth_rate;

        float pair_low_high = low1  * (1.f - smoothed_morph_x) + high1  * smoothed_morph_x;
        float pair_band_notch = band1 * (1.f - smoothed_morph_x) + notch1 * smoothed_morph_x;
        float morphed = pair_low_high * (1.f - smoothed_morph_y) + pair_band_notch * smoothed_morph_y;

        switch (mode)
        {
        case 0:
            return morphed * amp; break;
        case 1:
            return low1 * amp; break;        
        default:
            return low1 * amp; break;
        }
    }
    
    void setAmp (float a) {
        amp = a;
    }
    void SetOsc1Freq(float freq) { 
        osc1Freq = freq;
    }
    void SetOsc2Freq(float freq) { 
        osc2Freq = freq;
    } 
    void SetFeedback1(float fb1) { 
        feedback1 = fclamp(fb1, 0.0f, 2.0f);
    }
    void SetFeedback2(float fb2) { 
        feedback2 = fclamp(fb2, 0.0f, 2.0f); 
    }

    void SetMorphX(float mx) {
        target_morph_x = fclamp(mx, 0.f, 1.f);
    }

    void SetMorphY(float my) {
        target_morph_y = fclamp(my, 0.f, 1.f);
    }

    void SetIntercept(bool i) {
        interceptShift = i;
    }

    void SetCutoffMultiplier(int mult) {
        cutoffMult = fclamp(mult, 0, 7);
    } 

    void SetFilterCutoff(float c) {
        cutoff = fclamp(c, 20.f, 20000.f);
    }

    void SetFilterResonance(float r) {
        resonance = fclamp(r, 0, 0.7f);
    }

    void SetFilterFM (float fm) {
        filterFM = fclamp(fm, 0, 5);
    }
    
    void SetClockNumber(int cnum) { 
        int newClockNumber = fclamp(cnum, 1, 16); 
        
        if (newClockNumber != clockNumber) 
        {
            clockNumber = newClockNumber;
            clockCount = 0; 
        }
    }

    void SetFilterMode(int m) {
        mode = fclamp (m, 0, 1);
    }

    void SetWaveform(uint8_t wf) {
        osc1.SetWaveform(wf);
        osc2.SetWaveform(wf);
        if (wf == Oscillator::WAVE_SQUARE) {
            osc1.SetAmp(0.4f);
            osc2.SetAmp(0.4f);
        }
        else{
            osc1.SetAmp(1.0f);
            osc2.SetAmp(1.0f);
        }
    }
};