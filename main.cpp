#include "definitions.h"

static const char *resultName(ResultClass result)
{
    switch (result) {
        case ResultClass::LOW: return "LOW";
        case ResultClass::HIGH: return "HIGH";
        case ResultClass::WASTE: return "WASTE";
        default: return "UNKNOWN";
    }
}

static void stopFan()
{
    fan_enabled = false;
    motor.setDuty(0.0f);
    rpm_filtrada = 0.0f;
}

static void stopLocalOutputs()
{
    pump.setDuty(0.0f);
    stopFan();
    buzzer.stop();
    // No se llama a stepsUpdate() en ERROR/EMERGENCY_STOP: cesan los pulsos.
    // ENA no esta cableado al ESP: los drivers pueden seguir energizados.
    // No forzar otro nivel de PUL: podria producir un flanco extra.
}

static void startFan(int64_t now)
{
    // Solo un sentido. La correccion negativa reduce el PWM sin invertir giro.
    controler.setup(gains, PID_DT_US * 1e-6f, 0.0f, 100.0f);
    rpm_filtrada = 0.0f;
    last_pid_us = now;
    fan_enabled = true;
}

// Antirrebote por polling para BOOT e IR. No se agrega otra ISR.
// SimpleGPIO::addInterrupt() no aplica debounce a tu callback personalizado.
struct DebouncedInput {
    gpio_num_t pin;
    int64_t debounce_us;
    int raw = 1;
    int stable = 1;
    int64_t changed_us = 0;

    void begin(int64_t now) {
        raw = stable = gpio_get_level(pin);
        changed_us = now;
    }
    bool update(int64_t now) {
        const int value = gpio_get_level(pin);
        if (value != raw) {
            raw = value;
            changed_us = now;
        }
        if (stable != raw && now - changed_us >= debounce_us) {
            stable = raw;
            return true;
        }
        return false;
    }
};

static DebouncedInput boot{BOOT_PIN, BOOT_DEBOUNCE_US};
static DebouncedInput ir{IR, IR_DEBOUNCE_US};
static bool boot_pressed = false;
static bool boot_long_sent = false;
static bool press_can_advance = false;
static int64_t boot_pressed_us = 0;

// Evento corto AL SOLTAR. Mantener BOOT no dispara estados adicionales.
// Una pulsacion iniciada durante un movimiento no queda pendiente para despues.
static void readBoot(int64_t now, bool &short_press, bool &long_press)
{
    short_press = long_press = false;
    if (boot.update(now)) {
        if (boot.stable == 0) {
            boot_pressed = true;
            boot_long_sent = false;
            boot_pressed_us = now;
            press_can_advance = waiting_boot;
        } else if (boot_pressed) {
            short_press = !boot_long_sent && press_can_advance &&
                          now - boot_pressed_us < STOP_HOLD_US;
            boot_pressed = false;
        }
    }
    if (boot_pressed && boot.stable == 0 && !boot_long_sent &&
        now - boot_pressed_us >= STOP_HOLD_US) {
        boot_long_sent = true;
        long_press = true;
    }
}

extern "C" void app_main()
{
    // Igual que en tus pruebas anteriores: polling continuo, sin vTaskDelay.
    // Solo banco de pruebas: desactiva globalmente el Task Watchdog.
    const esp_err_t wdt_result = esp_task_wdt_deinit();
    if (wdt_result != ESP_OK && wdt_result != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(wdt_result);
    }

    stepper_1.begin();
    stepper_2.begin();

    // Tu H_bridge actual pasa timer como tercer argumento (invert) de SimplePWM.
    // Con TIMER_0 (=0) coincide por casualidad con sus valores por defecto.
    // Mantener TIMER_0 hasta corregir esa llamada dentro de H_bridge.cpp.
    motor.setup(in, ch, FAN_TIMER, FAN_THRESHOLD);
    motor.setDuty(0.0f);

    // IMPORTANTE: tercer argumento = invert; el timer es el SEXTO argumento.
    pump.setup(PUMP_PIN, PUMP_CHANNEL, 0, LEDC_TIMER_8_BIT,
               PUMP_FREQUENCY_HZ, PUMP_TIMER, LEDC_LOW_SPEED_MODE);
    pump.setDuty(0.0f);

    // Buzzer pasivo: IO19, canal 3, TIMER_2. Inicia en silencio.
    buzzer.setup(BUZZER_PIN, BUZZER_CHANNEL, BUZZER_TIMER);

    encoder.setup(pins, DEGREES_PER_EDGE);
    controler.setup(gains, PID_DT_US * 1e-6f, 0.0f, 100.0f);

    // Configuracion inicializada a cero. GPIO34/36/39 no tienen pull-up interno.
    // Para IR/encoder usar las salidas y polarizacion externa apropiadas a 3.3 V.
    gpio_config_t inputs = {};
    inputs.pin_bit_mask = (1ULL << IR);
    inputs.mode = GPIO_MODE_INPUT;
    inputs.pull_up_en = GPIO_PULLUP_DISABLE;
    inputs.pull_down_en = GPIO_PULLDOWN_DISABLE;
    inputs.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&inputs));
    inputs.pin_bit_mask = (1ULL << BOOT_PIN);
    inputs.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&inputs));

    const int64_t now = esp_timer_get_time();
    boot.begin(now);
    ir.begin(now);
    printf("\nSLAVE STEPPERS - PRUEBA MANUAL\n");
    printf("BOOT corto: avanzar cuando indique Listo. BOOT 2 s: paro local enclavado.\n");
    printf("UART sin implementar. Motor visco y Arduino se simulan.\n");
    printf("IR para arranque: %s.\n", REQUIRE_IR_TO_START ? "requerido" : "omitido en prueba");

    while (1)
    {
        const int64_t current_time = esp_timer_get_time();
        bool boot_click = false;
        bool boot_stop = false;
        ir.update(current_time);
        readBoot(current_time, boot_click, boot_stop);

        // TODO_UART_VISCO / TODO_UART_ARDUINO: procesar RX sin bloquear.
        // Validar ACK del estado actual y agregar timeout -> ERROR.
        // Procesar STOP antes de emitir nuevos pulsos.
        if (boot_stop && current_state != ERROR && current_state != EMERGENCY_STOP)
        {
            stopLocalOutputs();
            current_state = EMERGENCY_STOP;
            last_state = current_state;
            is_new_state = true;
        }

        if (is_new_state)
        {
            // Preparacion comun al entrar: contadores y tiempos nuevos.
            pasos_1 = 0;
            pasos_2 = 0;
            phase = 0;
            waiting_boot = false;
            state_started_us = current_time;
            phase_started_us = current_time;
            boot_click = false; // El click anterior no autoriza dos estados.
        }

        switch (current_state)
        {
            case IDLE:
                if (is_new_state)
                {
                    printf("\nSTATE_IDLE\n");
                    stopLocalOutputs();
                    selectedMode = NONE;
                    final_result = ResultClass::UNKNOWN;
                    // TODO_UART_ARDUINO: recibir START + modo LOW/HIGH y validarlos.
                    // Por ahora BOOT simula START y se utiliza TEST_MODE.
                    printf("Coloca el mecanismo en origen antes del primer ciclo.\n");
                    waiting_boot = true;
                    printf("Listo. BOOT para pasar a STARTING_CALIBRATION_AIR.\n");
                }

                if (waiting_boot && boot_click)
                {
                    if (REQUIRE_IR_TO_START &&
                        (ir.stable != IR_ACTIVE_LEVEL || ir.raw != IR_ACTIVE_LEVEL ||
                         current_time - ir.changed_us < IR_DEBOUNCE_US))
                    {
                        printf("No hay presencia IR estable. Coloca la muestra y pulsa BOOT.\n");
                    }
                    else
                    {
                        selectedMode = TEST_MODE; // TODO_UART_ARDUINO: usar modo recibido.
                        current_state = STARTING_CALIBRATION_AIR;
                    }
                }
                break;

            case STARTING_CALIBRATION_AIR:
                if (is_new_state)
                {
                    printf("\nSTATE_STARTING_CALIBRATION_AIR\n");
                    // TODO_UART_VISCO: enviar CALIBRATE_AIR a 30 rpm una sola vez.
                    // Esperar AIR_DONE y MOTOR_STOPPED antes de autorizar la bajada.
                    printf("[SIMULADO] Calibracion aire a %.0f rpm.\n", AIR_CALIBRATION_RPM);
                    printf("BOOT simula AIR_DONE + motor detenido.\n");
                    waiting_boot = true;
                    printf("Listo. BOOT para pasar a GOING_DOWN.\n");
                }

                if (waiting_boot && boot_click)
                {
                    current_state = GOING_DOWN;
                }
                break;

            case GOING_DOWN:
                if (is_new_state)
                {
                    printf("\nSTATE_GOING_DOWN\n");
                    stepper_1.setDirection(DIR_DOWN);
                }

                if (!waiting_boot)
                {
                    if (pasos_1 < NUM_STEPS_1 &&
                        current_time - state_started_us >= STEP_DELAY_1 &&
                        stepper_1.stepsUpdate())
                    {
                        pasos_1++;
                    }
                    if (pasos_1 >= NUM_STEPS_1)
                    {
                        waiting_boot = true;
                        printf("Listo. BOOT para pasar a CALIBRATION_SOAP.\n");
                    }
                }

                if (waiting_boot && boot_click)
                {
                    current_state = CALIBRATION_SOAP;
                }
                break;

            case CALIBRATION_SOAP:
                if (is_new_state)
                {
                    printf("\nSTATE_CALIBRATION_SOAP\n");
                    // TODO_UART_VISCO: enviar CALIBRATE_SOAP una sola vez.
                    // Esperar SOAP_DONE (ganancia/DAC ajustados) y MOTOR_STOPPED.
                    printf("[SIMULADO] BOOT confirma calibracion jabon y motor detenido.\n");
                    waiting_boot = true;
                    printf("Listo. BOOT para pasar a GOING_UP.\n");
                }

                if (waiting_boot && boot_click)
                {
                    current_state = GOING_UP;
                }
                break;

            case GOING_UP:
                if (is_new_state)
                {
                    printf("\nSTATE_GOING_UP\n");
                    stepper_1.setDirection(DIR_UP);
                }

                if (!waiting_boot)
                {
                    if (pasos_1 < NUM_STEPS_1 &&
                        current_time - state_started_us >= STEP_DELAY_1 &&
                        stepper_1.stepsUpdate())
                    {
                        pasos_1++;
                    }
                    if (pasos_1 >= NUM_STEPS_1)
                    {
                        waiting_boot = true;
                        printf("Listo. BOOT para pasar a MIXING.\n");
                    }
                }

                if (waiting_boot && boot_click)
                {
                    current_state = MIXING;
                }
                break;

            case MIXING:
                if (is_new_state)
                {
                    printf("\nSTATE_MIXING\n");
                    stepper_1.setDirection(DIR_DOWN);
                    pump.setDuty(PUMP_DUTY);
                    printf("Bomba al %.0f%% durante %.1f s.\n", PUMP_DUTY, PUMPING_TIME * 1e-6);
                }

                if (!waiting_boot)
                {
                    if (phase == 0 && current_time - phase_started_us >= PUMPING_TIME)
                    {
                        pump.setDuty(0.0f);
                        phase = 1;
                        printf("Bomba apagada. Bajando a la muestra.\n");
                    }
                    else if (phase == 1)
                    {
                        if (pasos_1 < NUM_STEPS_1 &&
                            current_time - state_started_us >= STEP_DELAY_1 &&
                            stepper_1.stepsUpdate())
                        {
                            pasos_1++;
                        }
                        if (pasos_1 >= NUM_STEPS_1)
                        {
                            phase = 2;
                            // TODO_UART_VISCO: enviar MIX a MIXING_RPM por MIXING_TIME_US.
                            // ESP visco cuenta el tiempo, detiene su motor y responde MIX_DONE.
                            // Esperar tambien MOTOR_STOPPED antes de pasar a MEASURE.
                            // En esta prueba BOOT simula la mezcla completa, sin esperar 60 s.
                            printf("[SIMULADO] Mezclar a %.0f rpm durante %.0f s y detener.\n",
                                   MIXING_RPM, MIXING_TIME_US * 1e-6);
                            waiting_boot = true;
                            printf("Listo. BOOT para pasar a MEASURE.\n");
                        }
                    }
                }

                if (waiting_boot && boot_click)
                {
                    current_state = MEASURE;
                }
                break;

            case MEASURE:
                if (is_new_state)
                {
                    printf("\nSTATE_MEASURE\n");
                    // TODO_UART_VISCO: enviar MEASURE(selectedMode); esperar MEASURE_DONE
                    // con cP, clasificacion LOW/HIGH/WASTE y confirmacion de motor detenido.
                    printf("[SIMULADO] Medicion modo %s. BOOT simula respuesta.\n",
                           selectedMode == LOW ? "LOW" : "HIGH");
                    waiting_boot = true;
                    printf("Listo. BOOT para pasar a RESULT.\n");
                }

                if (waiting_boot && boot_click)
                {
                    current_state = RESULT;
                }
                break;

            case RESULT:
                if (is_new_state)
                {
                    printf("\nSTATE_RESULT\n");
                    // Una sola vez al entrar; update() reproduce sin bloquear.
                    if (!buzzer.play(RESULT_MELODY, RESULT_MELODY_SIZE))
                    {
                        printf("No se pudo iniciar la melodia del buzzer.\n");
                    }
                    final_result = TEST_RESULT; // TODO_UART_VISCO: usar resultado recibido.
                    printf("[RESULTADO FICTICIO] %s; no se ha medido viscosidad.\n", resultName(final_result));
                    // TODO_UART_ARDUINO: enviar resultado/cP y esperar ACK_RESULT.
                    // BOOT simula ACK_RESULT antes de iniciar limpieza.
                    waiting_boot = true;
                    printf("Listo. BOOT para pasar a MOVING_CLEANING.\n");
                }

                if (waiting_boot && boot_click)
                {
                    buzzer.stop(); // BOOT puede interrumpir la melodia.
                    current_state = MOVING_CLEANING;
                }
                break;

            case MOVING_CLEANING:
                if (is_new_state)
                {
                    printf("\nSTATE_MOVING_CLEANING\n");
                    stepper_1.setDirection(DIR_UP);
                    stepper_2.setDirection(DIR_TO_CLEANING);
                    printf("Primero subir; despues trasladar a limpieza.\n");
                }

                if (!waiting_boot)
                {
                    if (phase == 0)
                    {
                        if (pasos_1 < NUM_STEPS_1 &&
                            current_time - state_started_us >= STEP_DELAY_1 &&
                            stepper_1.stepsUpdate())
                        {
                            pasos_1++;
                        }
                        if (pasos_1 >= NUM_STEPS_1)
                        {
                            phase = 1;
                            printf("Sonda arriba. Trasladando a limpieza.\n");
                        }
                    }
                    else if (phase == 1)
                    {
                        if (pasos_2 < NUM_STEPS_2 &&
                            current_time - state_started_us >= STEP_DELAY_2 &&
                            stepper_2.stepsUpdate())
                        {
                            pasos_2++;
                        }
                        if (pasos_2 >= NUM_STEPS_2)
                        {
                            waiting_boot = true;
                            printf("Listo. BOOT para pasar a DESCEND_WATER.\n");
                        }
                    }
                }

                if (waiting_boot && boot_click)
                {
                    current_state = DESCEND_WATER;
                }
                break;

            case DESCEND_WATER:
                if (is_new_state)
                {
                    printf("\nSTATE_DESCEND_WATER\n");
                    stepper_1.setDirection(DIR_DOWN);
                }

                if (!waiting_boot)
                {
                    if (phase == 0)
                    {
                        if (pasos_1 < NUM_STEPS_WATER &&
                            current_time - state_started_us >= STEP_DELAY_1 &&
                            stepper_1.stepsUpdate())
                        {
                            pasos_1++;
                        }
                        if (pasos_1 >= NUM_STEPS_WATER)
                        {
                            phase = 1;
                            phase_started_us = current_time;
                            printf("Lavado por inmersion durante %.1f s.\n", WASHING_TIME_US * 1e-6);
                            // Bomba y ventilador permanecen apagados durante esta inmersion.
                            // TODO_UART_VISCO: si se requiere giro, enviar WASH y esperar
                            // WASH_DONE + MOTOR_STOPPED antes de autorizar la subida.
                        }
                    }
                    else if (phase == 1 && current_time - phase_started_us >= WASHING_TIME_US)
                    {
                        waiting_boot = true;
                        printf("Listo. BOOT para pasar a UP_DRYING.\n");
                    }
                }

                if (waiting_boot && boot_click)
                {
                    current_state = UP_DRYING;
                }
                break;

            case UP_DRYING:
                if (is_new_state)
                {
                    printf("\nSTATE_UP_DRYING\n");
                    stepper_1.setDirection(DIR_UP);
                }

                if (!waiting_boot)
                {
                    if (phase == 0)
                    {
                        if (pasos_1 < NUM_STEPS_DRY &&
                            current_time - state_started_us >= STEP_DELAY_1 &&
                            stepper_1.stepsUpdate())
                        {
                            pasos_1++;
                        }
                        if (pasos_1 >= NUM_STEPS_DRY)
                        {
                            phase = 1;
                            phase_started_us = current_time;
                            startFan(current_time);
                            printf("Ventilador PID: %.0f rpm durante %.1f s.\n",
                                   FAN_TARGET_RPM, DRYING_TIME_US * 1e-6);
                        }
                    }
                    else if (phase == 1 && current_time - phase_started_us >= DRYING_TIME_US)
                    {
                        stopFan();
                        waiting_boot = true;
                        printf("Listo. BOOT para pasar a RETURN_HOME.\n");
                    }
                }

                if (waiting_boot && boot_click)
                {
                    current_state = RETURN_HOME;
                }
                break;

            case RETURN_HOME:
                if (is_new_state)
                {
                    printf("\nSTATE_RETURN_HOME\n");
                    stopLocalOutputs();
                    stepper_2.setDirection(DIR_TO_HOME);
                }

                if (!waiting_boot)
                {
                    if (pasos_2 < NUM_STEPS_2 &&
                        current_time - state_started_us >= STEP_DELAY_2 &&
                        stepper_2.stepsUpdate())
                    {
                        pasos_2++;
                    }
                    if (pasos_2 >= NUM_STEPS_2)
                    {
                        // TODO_UART_ARDUINO: enviar CYCLE_DONE / READY.
                        // Retorno por conteo; no verifica finales de carrera.
                        waiting_boot = true;
                        printf("Listo. BOOT para pasar a IDLE.\n");
                    }
                }

                if (waiting_boot && boot_click)
                {
                    current_state = IDLE;
                }
                break;

            case ERROR:
                if (is_new_state)
                {
                    printf("\nSTATE_ERROR\n");
                    stopLocalOutputs();
                    // TODO_UART_VISCO: enviar STOP y confirmar parada del motor remoto.
                    // TODO_UART_ARDUINO: reportar ERROR y motivo.
                    printf("ERROR enclavado: %s.\n", error_reason);
                    printf("Reubicar en origen y reiniciar la placa.\n");
                }
                break;

            case EMERGENCY_STOP:
                if (is_new_state)
                {
                    printf("\nSTATE_EMERGENCY_STOP\n");
                    stopLocalOutputs();
                    // TODO_UART_VISCO: enviar STOP; por ahora solo se detiene esta PCB.
                    // TODO_UART_ARDUINO: reportar EMERGENCY_STOP.
                    printf("PARO LOCAL enclavado por BOOT sostenido 2 s.\n");
                    printf("Reubicar en origen y reiniciar la placa.\n");
                }
                break;

            default:
                stopLocalOutputs();
                error_reason = "Estado invalido";
                current_state = ERROR;
                break;
        }

        // PID del ventilador: se actualiza sin bloquear la maquina de estados.
        if (fan_enabled && current_time - last_pid_us >= PID_DT_US)
        {
            last_pid_us = current_time;
            const float rpm = std::fabs(encoder.getSpeed() / 6.0f);
            if (!std::isfinite(rpm))
            {
                stopLocalOutputs();
                error_reason = "Lectura no finita del encoder";
                current_state = ERROR;
            }
            else
            {
                rpm_filtrada += RPM_FILTER_ALPHA * (rpm - rpm_filtrada);
                const float duty = controler.calculate(FAN_TARGET_RPM - rpm_filtrada);
                motor.setDuty(FAN_DIRECTION * duty);
            }
        }

        // Cambia de nota cuando toca, sin delays ni espera activa.
        buzzer.update();

        // Misma estructura de deteccion de cambio que tenias originalmente.
        if (current_state != last_state)
        {
            last_state = current_state;
            is_new_state = true;
            waiting_boot = false;
        }
        else
        {
            is_new_state = false;
        }
    }
}
