#include "Buzzer.h"

void Buzzer::setup(gpio_num_t pin, uint8_t channel, ledc_timer_t timer)
{
    stop();
    // SimplePWM: gpio, canal, invert, resolucion, frecuencia, TIMER, modo.
    // 10 bits permite los tonos 100-10000 Hz con el reloj APB del ESP32.
    // El timer es exclusivo: cambiar la frecuencia no modifica otros PWM.
    _pwm.setup(pin, channel, 0, LEDC_TIMER_10_BIT, 2000, timer, LEDC_LOW_SPEED_MODE);
    _ready = true;
    _pwm.setDuty(0.0f);
}

bool Buzzer::play(const Note *notes, std::size_t count)
{
    stop();
    if (!_ready || notes == nullptr || count == 0) return false;

    for (std::size_t i = 0; i < count; ++i) {
        const uint32_t frequency = notes[i].frequency_hz;
        if (notes[i].duration_ms == 0 ||
            (frequency != 0 && (frequency < 100 || frequency > 10000))) {
            return false;
        }
    }

    _notes = notes;
    _count = count;
    _index = 0;
    _playing = true;
    startNote(esp_timer_get_time());
    return true;
}

void Buzzer::startNote(int64_t now)
{
    _started_us = now;
    _pwm.setDuty(0.0f);
    const uint32_t frequency = _notes[_index].frequency_hz;
    if (frequency != 0) {
        _pwm.setFrequency(frequency);
        _pwm.setDuty(50.0f); // Onda cuadrada para el buzzer pasivo.
    }
    // Silencio = duty 0. No configurar LEDC a 0 Hz.
}

void Buzzer::update()
{
    if (!_playing) return;
    const int64_t now = esp_timer_get_time();
    const int64_t duration_us = static_cast<int64_t>(_notes[_index].duration_ms) * 1000LL;
    if (now - _started_us < duration_us) return;

    ++_index;
    if (_index >= _count) {
        stop(); // Termino: silencio, sin repetir automaticamente.
    } else {
        // Una nota por actualizacion; si el loop se retrasa, no saltar notas.
        startNote(now);
    }
}

void Buzzer::stop()
{
    if (_ready) _pwm.setDuty(0.0f);
    _playing = false;
    _notes = nullptr;
    _count = 0;
    _index = 0;
}
