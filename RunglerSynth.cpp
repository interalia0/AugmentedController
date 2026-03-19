#include "daisysp.h"
#include "daisy_pod.h"
#include "Rungler.h"
#include "daisy_seed.h"
#include "CalibratedAnalog.h"

using namespace daisy::seed;
using namespace daisysp;
using namespace daisy;

Pin analogPins[] = {A0, A1, A2, A3, A4, A5, A6, A7 };  

enum AnalogInput {LEFT_STICK_X, LEFT_STICK_Y, RIGHT_STICK_X, RIGHT_STICK_Y, L2, R2, POT1, POT2, NUM_ADC_CHANNELS };

Pin digitalPins[] = {D0, D1, D2, D3, D4, D5, D6, D7, D8, D9, D10, D11, D12, D13, D14};

enum DigitalInput { LEFT_STICK_BUTTON, RIGHT_STICK_BUTTON, DPAD_LEFT, DPAD_UP, DPAD_RIGHT, DPAD_DOWN, SQUARE, TRIANGLE, CIRCLE, CROSS, L1, R1, SHARE, PS_BUTTON, OPTIONS, NUM_DIGITAL_PINS };

Rungler benjolin;
Parameter params[NUM_ADC_CHANNELS];
AnalogControl aControl[NUM_ADC_CHANNELS];
DaisySeed   hw; 
AdEnv env;
Overdrive od;

int dPadLRval;
int dPadUDval;
bool dpadLeftPrev  = false;
bool dpadRightPrev = false;
bool dpadUpPrev    = false;
bool dpadDownPrev  = false;
int PSButtonVal = 1;
bool PSButtonPrev = false;
bool squarePrev = false;
bool trianglePrev = false;
bool circlePrev = false;
bool crossPrev = false;
uint8_t currentWaveform = Oscillator::WAVE_TRI;

float minF = 40.0f;
float maxF = 10000.0f;
CalibratedAnalog calL2(29000, 38000);
CalibratedAnalog calR2(3000, 26000);

float outputAmp = 1.0f;
float rmsEnv = 0.0f;

void ProcessControls();
int dPadUDControls(); 
int dPadLRControls();   
void triggerControls();      
int PSButtonControl();        
uint8_t ShapeButtonControl();                                                                                                                                                                                                                                                                    

AdcChannelConfig adcConfig [NUM_ADC_CHANNELS];
GPIO digitalIn [NUM_DIGITAL_PINS];

static void AudioCallback(AudioHandle::InputBuffer  in, AudioHandle::OutputBuffer out, size_t size)
{
    ProcessControls();
    
    for(size_t i = 0; i < size; i++)
    {
        float sig = benjolin.Process();
        sig *= 0.7f;
        float driven = od.Process(sig);

        float absSig = fabsf(driven);
        rmsEnv += 0.001f * (absSig - rmsEnv);  

        float target = 0.25f;                 
        float gainComp = target / (rmsEnv + 0.0001f);

        driven *= gainComp;

        float env_out = env.Process();
        driven *= env_out;
        driven *= outputAmp;

        out[0][i] = driven;
        out[1][i] = driven;
    }
}

void InitHardwareInputs()
{
	for (int i = 0; i < NUM_DIGITAL_PINS; i++) 
	{
    	digitalIn[i].Init(digitalPins[i], GPIO::Mode::INPUT, GPIO::Pull::PULLUP);
  	}

	
	for (int i = 0; i < NUM_ADC_CHANNELS; i++)
	{
		adcConfig[i].InitSingle(analogPins[i]);
	}
}

void InitBenjolin(float samplerate)
{
	for (int i = 0; i < NUM_ADC_CHANNELS; i++)
	{
		auto adcPtr = hw.adc.GetPtr(i);
		aControl[i].Init(adcPtr, samplerate);
	} 

	params[LEFT_STICK_X].Init(aControl[LEFT_STICK_X], 0.5f, 500.0f, Parameter::LOGARITHMIC);    
	params[LEFT_STICK_Y].Init(aControl[LEFT_STICK_Y], 0.5f, 400.0f, Parameter::LOGARITHMIC);    
	params[RIGHT_STICK_X].Init(aControl[RIGHT_STICK_X], 0.0f, 1.0f, Parameter::LINEAR);         
	params[RIGHT_STICK_Y].Init(aControl[RIGHT_STICK_Y], 0.0f, 1.0f, Parameter::LINEAR);
	params[POT1].Init(aControl[POT1], 0.0f, 2.0f, Parameter::LINEAR);
    params[POT2].Init(aControl[POT2], 0.0f, 1.0f, Parameter::LINEAR);      

    benjolin.Init(samplerate);

    env.Init(samplerate);
    env.SetTime(ADENV_SEG_ATTACK, 0.001f);
    env.SetTime(ADENV_SEG_DECAY, 0.01f);
    od.Init();
}

int main(void)
{
    float samplerate;

	hw.Configure();
    hw.Init();
    hw.SetAudioBlockSize(4);
    samplerate = hw.AudioSampleRate();
	
	InitHardwareInputs();

    hw.StartLog();
    hw.adc.Init(adcConfig, NUM_ADC_CHANNELS);
    hw.adc.Start();

    InitBenjolin(samplerate);
    hw.StartAudio(AudioCallback);
}

void ProcessControls()
{
    for (int i = 0; i < NUM_ADC_CHANNELS; i++)
    {
        aControl[i].Process();
    }

    if (PSButtonVal == 0)
    {
        benjolin.SetMorphX(params[RIGHT_STICK_X].Process());
        benjolin.SetMorphY(params[RIGHT_STICK_Y].Process());
    }

    if (PSButtonVal == 1)
    {
        float f_min = 20.0f;
        float f_max = 19000.0f;
        float octaves = log2f(f_max / f_min);
        float cutoff = f_min * powf(2.0f, params[RIGHT_STICK_Y].Process() * octaves);
        benjolin.SetFilterCutoff(cutoff);
        benjolin.SetFilterResonance(params[RIGHT_STICK_X].Process());
    }
    
    benjolin.SetOsc1Freq(params[LEFT_STICK_X].Process());
    benjolin.SetOsc2Freq(params[LEFT_STICK_Y].Process());
    benjolin.SetFeedback1(params[POT1].Process()); 
    benjolin.SetFeedback2(params[POT1].Process());
    benjolin.SetClockNumber(dPadUDControls());
    benjolin.SetCutoffMultiplier(dPadLRControls());
    benjolin.SetFilterMode(PSButtonControl());
    benjolin.SetWaveform(ShapeButtonControl());
    triggerControls();

    float L2val = calL2.Process(hw.adc.Get(L2));
    float L2map = fmap(L2val, 0.001f, 4.0f);
    env.SetTime(ADENV_SEG_ATTACK, L2map);

    float R2val = calR2.Process(hw.adc.Get(R2));
    float drive = fmap(R2val, 0.25f, 0.85f, Mapping::LINEAR);
    od.SetDrive(drive);
    
    outputAmp = 1.f - params[POT2].Process();
}
 
int dPadLRControls()
{
    bool dpadLeftState  = !digitalIn[DPAD_LEFT].Read();
    bool dpadRightState = !digitalIn[DPAD_RIGHT].Read();

    if(dpadLeftState && !dpadLeftPrev)
    {
        dPadLRval--;
    }

    if(dpadRightState && !dpadRightPrev)
    {
        dPadLRval++;
    }

    dpadLeftPrev  = dpadLeftState;
    dpadRightPrev = dpadRightState;

    return dPadLRval;
}

int dPadUDControls()
{
    bool dPadUpState  = !digitalIn[DPAD_UP].Read();
    bool dpadDownState = !digitalIn[DPAD_DOWN].Read();

    if(dPadUpState && !dpadUpPrev)
    {
        dPadUDval--;
    }

    if(dpadDownState && !dpadDownPrev)
    {
        dPadUDval++;
    }

    dpadUpPrev  = dPadUpState;
    dpadDownPrev = dpadDownState;

    return dPadUDval;
}

void triggerControls() 
{
    bool L1State = !digitalIn[L1].Read();
    bool R1State = !digitalIn[R1].Read();

    if (L1State)
    {
        env.Trigger();
    }

    if (R1State)
    {
        benjolin.SetIntercept(true);
    }
    else
    {
        benjolin.SetIntercept(false);
    }
}

int PSButtonControl()
{
    bool button_state = !digitalIn[PS_BUTTON].Read();

    if (button_state && !PSButtonPrev)
    {
        PSButtonVal = !PSButtonVal;
    }

    PSButtonPrev = button_state;
    return PSButtonVal;
}

uint8_t ShapeButtonControl()
{

    bool squareState   = !digitalIn[SQUARE].Read();
    bool triangleState = !digitalIn[TRIANGLE].Read();
    bool circleState   = !digitalIn[CIRCLE].Read();

    if (squareState && !squarePrev)
    {
        currentWaveform = Oscillator::WAVE_SQUARE;
    }
    else if (triangleState && !trianglePrev)
    {
        currentWaveform = Oscillator::WAVE_TRI;
    }
    else if (circleState && !circlePrev)
    {
        currentWaveform = Oscillator::WAVE_SIN;
    } 

    squarePrev = squareState;
    trianglePrev = triangleState;
    circlePrev = circleState;

    return currentWaveform;
}