#ifndef MOTORPWM_H
#define MOTORPWM_H

#include <driver/gpio.h>
#include "driver/ledc.h"
#include "math.h"
#include "SimplePWM.h"


class LUMA_Puente_H
{
public:
    LUMA_Puente_H();
    ~LUMA_Puente_H();
    void setup(uint8_t pines[2],uint8_t channels[2], TimerConfig *timer, float threshold =0,float digital_duty = 20);
    void setDuty(float dutyCycle);
    void setDigitalDuty(int direction);
private:
    SimplePWM in[2];
    float _th[2];
    float _digitalDuty;
};




#endif
