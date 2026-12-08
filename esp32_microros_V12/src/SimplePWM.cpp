// Tu SimplePWM, adaptado para compilar con Arduino-ESP32 2.x (ESP-IDF 4.4) y tambien con IDF 5.
// Cambios: se quitaron los printf (UART0 es el enlace micro-ROS, cualquier texto lo corrompe) y
// se inicializan los structs de LEDC campo por campo (".deconfigure" solo existe en IDF 5).
#include "SimplePWM.h"

SimplePWM::SimplePWM()
{
}

void SimplePWM::setup(const uint8_t pin, const uint8_t channel, TimerConfig *timer_config, bool invert)
{
    static bool fade_installed = false;
    gpio_num = (gpio_num_t)pin;
    _channel = (ledc_channel_t)channel;
    _timer_config = timer_config;
    _max_digital_level = (1 << timer_config->bit_resolution) - 1;

    ledc_timer_config_t ledc_timer = {};
    ledc_timer.speed_mode = timer_config->mode;
    ledc_timer.duty_resolution = timer_config->bit_resolution;
    ledc_timer.timer_num = timer_config->timer;
    ledc_timer.freq_hz = timer_config->frequency;
    ledc_timer.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel = {};
    ledc_channel.gpio_num = gpio_num;
    ledc_channel.speed_mode = timer_config->mode;
    ledc_channel.channel = _channel;
    ledc_channel.intr_type = LEDC_INTR_DISABLE;
    ledc_channel.timer_sel = timer_config->timer;
    ledc_channel.duty = 0;
    ledc_channel.hpoint = 0;
    ledc_channel.flags.output_invert = invert ? 1 : 0;
    _last_level = 0;
    ledc_channel_config(&ledc_channel);

    if (!fade_installed)
    {
        ledc_fade_func_install(0);
        fade_installed = true;
    }
}

void SimplePWM::setDigitalLevel(uint32_t digital_level, uint32_t hpoint)
{
    if (digital_level != _last_level)
    {
        if (digital_level > _max_digital_level)
            digital_level = _max_digital_level;
        ledc_set_duty_and_update(_timer_config->mode, _channel, digital_level, hpoint);
        _last_level = digital_level;
    }
}

void SimplePWM::setDuty(float duty_percentage)
{
    uint32_t digital_level = (uint32_t)(duty_percentage * _max_digital_level / 100.0f);
    setDigitalLevel(digital_level, 0);
}

void SimplePWM::setFrequency(uint32_t frequency)
{
    ledc_set_freq(_timer_config->mode, _timer_config->timer, frequency);
}
