# RunglerSynth

## Author

<!-- Insert Your Name Here -->

# Joystick L - OSC 1 & 2 Frequency
# Joystick R - Filter Control
# Pot 1 - OSC Feedback
# R1 Rungler Intercept
# Up/Down Rungler Clock Number 1-16
# Left/Right Filter FM Multiplier 0-7
# PS Button Filter Mode (1. Resonant Lowpass 2. Morphing Filter)




<!-- Describe your example here -->


        uint8_t mode = shiftRegister & 0x03;
        if (mode != prevMode && prevMode != -1)
        {
            crossfadePhase = 0.f;           
        }

        prevMode = mode;
        float oldOut = 0.f;
        float newOut = 0.f;

        switch (mode) {
            case 0:  newOut = masterFilter.Low();   break;
            case 1:  newOut = masterFilter.Band();  break;
            case 2:  newOut = masterFilter.High();  break;
            default: newOut = masterFilter.Low() + masterFilter.Band(); break;
        }

        if (crossfadePhase < 1.f)
        {
            switch (prevMode) {   
                case 0:  oldOut = masterFilter.Low();   break;
                case 1:  oldOut = masterFilter.Band();  break;
                case 2:  oldOut = masterFilter.High();  break;
                default: oldOut = masterFilter.Low() + masterFilter.Band(); break;
            }

            float mix = oldOut * (1.f - crossfadePhase) + newOut * crossfadePhase;
            mixSig = mix;
            crossfadePhase += 1.f / crossfadeTimeSamples;
            if (crossfadePhase >= 1.f) crossfadePhase = 1.f;
        }
        else
        {
            mixSig = newOut;
        }