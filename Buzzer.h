#ifndef VISCOMETER_BUZZER_H
#define VISCOMETER_BUZZER_H

#include "SimplePWM.h"
#include <driver/gpio.h>
#include <esp_timer.h>
#include <cstddef>
#include <cstdint>

// Buzzer pasivo: PWM para el tono y esp_timer_get_time() para las duraciones.
// Usar desde el mismo loop; no llamar desde una ISR ni desde varias tareas.
class Buzzer
{
public:
    struct Note {
        uint32_t frequency_hz; // 0 = silencio. Tonos soportados: 100 a 10000 Hz.
        uint32_t duration_ms;  // Debe ser mayor a cero.
    };

    void setup(gpio_num_t pin, uint8_t channel, ledc_timer_t timer);
    // No copia el arreglo: debe seguir existiendo hasta terminar o hacer stop().
    // Vuelve a empezar si ya habia una melodia. false = no configurado/datos invalidos.
    bool play(const Note *notes, std::size_t count);
    void update(); // Llamar continuamente desde while (1).
    void stop();
    bool isPlaying() const { return _playing; }

private:
    void startNote(int64_t now);

    SimplePWM _pwm;
    const Note *_notes = nullptr;
    std::size_t _count = 0;
    std::size_t _index = 0;
    int64_t _started_us = 0;
    bool _ready = false;
    bool _playing = false;
};

#endif // VISCOMETER_BUZZER_H
