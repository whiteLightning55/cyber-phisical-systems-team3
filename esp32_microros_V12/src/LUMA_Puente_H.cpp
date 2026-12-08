#include "LUMA_Puente_H.h"

LUMA_Puente_H::LUMA_Puente_H()
{
}

LUMA_Puente_H::~LUMA_Puente_H()
{
}

void LUMA_Puente_H::setup(uint8_t pines[2], uint8_t channels[2], TimerConfig *timer, float threshold, float digital_duty)
{
    in[0].setup(pines[0], channels[0], timer);
    in[1].setup(pines[1], channels[1], timer);
    _th[0] = (100 - threshold) / 100.0f;
    _th[1] = threshold;
    _digitalDuty = digital_duty;
}

void LUMA_Puente_H::setDuty(float dutyCycle)
{
    float dutyTh = _th[0] * (fabs(dutyCycle) + _th[1]);
    if (dutyCycle < 0)
    {
        if(dutyTh > 100){
        dutyTh = 100;
        }
        in[0].setDuty(dutyTh);
        in[1].setDuty(0);
    }
    else
    {
        if(dutyTh > 100){
        dutyTh = 100;
    }
        in[0].setDuty(0);
        in[1].setDuty(dutyTh);
    }
}

void LUMA_Puente_H::setDigitalDuty(int direction)
{
    if (direction == 1)
    {
        in[0].setDuty(_digitalDuty + _th[1]);
        in[1].setDuty(0);
    }
    else if (direction == -1)
    {
        in[1].setDuty(_digitalDuty + _th[1]);
        in[0].setDuty(0);
    } else{
        in[1].setDuty(0);
        in[0].setDuty(0);
    }
}
