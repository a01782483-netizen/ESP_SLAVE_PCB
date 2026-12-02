#ifndef VISCOMETER_SLAVE_DEFINITIONS_H
#define VISCOMETER_SLAVE_DEFINITIONS_H

#include <stdint.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include "H_bridge.h"
#include "PID.h"
#include "QuadratureEncoder.h"
#include "SimplePWM.h"
#include "Buzzer.h"
#include "stepmotor.h"
#include <esp_err.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <cmath>
#include <cstdio>

// PRUEBA DE PCB: BOOT autoriza cada cambio de estado.
// Las comunicaciones UART y sus respuestas se SIMULAN; no se transmiten datos.
// Esta version conserva tus objetos y variables en definitions.h.
// Incluir solamente desde main.cpp: static crearia copias en otros .cpp.

// UART reservado. TODO: confirmar a cual enlace corresponde este par.
// TODO_UART_VISCO: ESP slave <-> ESP visco.
// TODO_UART_ARDUINO: Arduino <-> ESP slave. Falta asignar UART y pines propios.
// No conectar las salidas TX de ambas placas al mismo RX directamente.
constexpr gpio_num_t UART_TX = GPIO_NUM_27;
constexpr gpio_num_t UART_RX = GPIO_NUM_14;
constexpr int BAUD_RATE = 9600;

constexpr gpio_num_t BOOT_PIN = GPIO_NUM_0;
constexpr int64_t BOOT_DEBOUNCE_US = 50000LL;
constexpr int64_t STOP_HOLD_US = 2000000LL;

constexpr gpio_num_t IR = GPIO_NUM_34;
constexpr int IR_ACTIVE_LEVEL = 0; // Cambiar a 1 si tu sensor detecta en alto.
constexpr int64_t IR_DEBOUNCE_US = 100000LL; // 100 ms, no 100 us.
constexpr bool REQUIRE_IR_TO_START = false; // true: BOOT + presencia estable.

// STEPPER 1: eje vertical. Confirmar estos sentidos en tu mecanismo.
constexpr gpio_num_t DIR_1 = GPIO_NUM_16;
constexpr gpio_num_t PUL_1 = GPIO_NUM_4;
constexpr uint32_t STEP_DELAY_1 = 1000;
constexpr bool DIR_DOWN = false;
constexpr bool DIR_UP = !DIR_DOWN;
constexpr int NUM_STEPS_1 = 2000; // Altura inicial <-> jabon / muestra.

// STEPPER 2: traslado horizontal.
constexpr gpio_num_t DIR_2 = GPIO_NUM_17;
constexpr gpio_num_t PUL_2 = GPIO_NUM_18;
constexpr uint32_t STEP_DELAY_2 = 3000;
constexpr bool DIR_TO_CLEANING = true;
constexpr bool DIR_TO_HOME = !DIR_TO_CLEANING;
constexpr int NUM_STEPS_2 = 400;

// Recorrido actual: el agua esta 2000 pasos debajo de la altura de traslado.
// Bajada y subida iguales para regresar a la misma altura.
constexpr int NUM_STEPS_DRY = 2000;
constexpr int NUM_STEPS_WATER = NUM_STEPS_DRY;
constexpr int64_t WASHING_TIME_US = 10000000LL; // 10 s dentro del agua.
constexpr int64_t DRYING_TIME_US = 10000000LL;  // 10 s con ventilador.

// Bomba IR2112 + IRF3205: PWM al pin logico de mando de la etapa existente.
// Canales 0/1 y TIMER_0 son del puente H. La bomba usa canal 2 y TIMER_1.
constexpr gpio_num_t PUMP_PIN = GPIO_NUM_21;
constexpr uint8_t PUMP_CHANNEL = 2;
constexpr ledc_timer_t PUMP_TIMER = LEDC_TIMER_1;
constexpr uint32_t PUMP_FREQUENCY_HZ = 1000;
constexpr float PUMP_DUTY = 50.0f;
constexpr int64_t PUMPING_TIME = 9000000LL; // Encendida DURANTE 9 s.

// Ventilador DC con encoder y puente H.
constexpr uint8_t FAN_IN_1 = 25;
constexpr uint8_t FAN_IN_2 = 26;
constexpr uint8_t FAN_CHANNEL_1 = 0;
constexpr uint8_t FAN_CHANNEL_2 = 1;
constexpr ledc_timer_t FAN_TIMER = LEDC_TIMER_0;
constexpr float FAN_THRESHOLD = 56.0f;
constexpr float FAN_TARGET_RPM = 120.0f; // Valor de prueba; ajustar al ventilador.
constexpr float FAN_DIRECTION = 1.0f;    // Cambiar a -1.0f para invertir giro.
constexpr uint8_t ENCODER_A = 36;
constexpr uint8_t ENCODER_B = 39;
constexpr float PPR = 495.45f;
constexpr float DEGREES_PER_EDGE = 360.0f / (2.0f * PPR);
constexpr int64_t PID_DT_US = 20000LL;
constexpr float RPM_FILTER_ALPHA = 0.2f;
constexpr float KP = 1.3f;
constexpr float KI = 0.4f;
constexpr float KD = 0.0f;

// Buzzer PASIVO: red BUZZER del esquema -> IO19 (pin fisico 31).
// Canal 3 / TIMER_2: cambiar de nota no altera bomba ni ventilador.
constexpr gpio_num_t BUZZER_PIN = GPIO_NUM_19;
constexpr uint8_t BUZZER_CHANNEL = 3;
constexpr ledc_timer_t BUZZER_TIMER = LEDC_TIMER_2;

// {frecuencia Hz, duracion ms}; frecuencia 0 = silencio.
// Do5 - Mi5 - Sol5 - Do6, con pausas: 760 ms en total.
// Arreglo estatico: permanece valido mientras Buzzer lo reproduce.
static constexpr Buzzer::Note RESULT_MELODY[] = {
    {523, 120},
    {0,    40},
    {659, 120},
    {0,    40},
    {784, 120},
    {0,    40},
    {1047, 280}
};
constexpr std::size_t RESULT_MELODY_SIZE =
    sizeof(RESULT_MELODY) / sizeof(RESULT_MELODY[0]);

// Estos valores describen las futuras ordenes para la ESP visco.
// Esta PCB NO gira el motor de la sonda; su puente H controla el ventilador.
constexpr float AIR_CALIBRATION_RPM = 30.0f;
constexpr float MIXING_RPM = 120.0f;
constexpr int64_t MIXING_TIME_US = 60000000LL; // Futuro comando: mezclar 60 s.

enum ViscosityMode { NONE, LOW, HIGH };
enum class ResultClass { UNKNOWN, LOW, HIGH, WASTE };
constexpr ViscosityMode TEST_MODE = LOW;
constexpr ResultClass TEST_RESULT = ResultClass::LOW; // Resultado ficticio.

enum State {
    IDLE,
    STARTING_CALIBRATION_AIR,
    GOING_DOWN,
    CALIBRATION_SOAP,
    GOING_UP,
    MIXING,
    MEASURE,
    RESULT,
    MOVING_CLEANING,
    DESCEND_WATER,
    UP_DRYING,
    RETURN_HOME,
    ERROR,
    EMERGENCY_STOP
};

// State ya esta definido: ahora se pueden declarar current_state y last_state.
static H_bridge motor;
static QuadratureEncoder encoder;
static PID controler;
static SimplePWM pump;
static Buzzer buzzer;
static StepperMotorNema stepper_1(DIR_1, PUL_1, STEP_DELAY_1);
static StepperMotorNema stepper_2(DIR_2, PUL_2, STEP_DELAY_2); // Pines corregidos.

static uint8_t in[] = {FAN_IN_1, FAN_IN_2};
static uint8_t ch[] = {FAN_CHANNEL_1, FAN_CHANNEL_2};
static uint8_t pins[] = {ENCODER_A, ENCODER_B};
static float gains[] = {KP, KI, KD};

static State current_state = IDLE;
static State last_state = IDLE;
static bool is_new_state = true; // Tambien ejecuta la entrada inicial a IDLE.
static bool waiting_boot = false;
static int pasos_1 = 0;
static int pasos_2 = 0;
static int phase = 0;
static int64_t state_started_us = 0;
static int64_t phase_started_us = 0;
static ViscosityMode selectedMode = NONE;
static ResultClass final_result = ResultClass::UNKNOWN;
static const char *error_reason = "Sin detalle";

static bool fan_enabled = false;
static float rpm_filtrada = 0.0f;
static int64_t last_pid_us = 0;

static_assert(NUM_STEPS_1 > 0 && NUM_STEPS_2 > 0 && NUM_STEPS_WATER > 0,
              "Los recorridos deben ser positivos");
static_assert(NUM_STEPS_DRY == NUM_STEPS_WATER,
              "Esta secuencia requiere volver a la misma altura de traslado");
static_assert(PUMP_DUTY >= 0.0f && PUMP_DUTY <= 100.0f, "Duty invalido");
static_assert(FAN_TIMER == LEDC_TIMER_0,
              "Corregir primero el paso de argumentos de H_bridge::setup para cambiar timer");

static_assert(BUZZER_CHANNEL != FAN_CHANNEL_1 &&
              BUZZER_CHANNEL != FAN_CHANNEL_2 && BUZZER_CHANNEL != PUMP_CHANNEL,
              "El buzzer necesita un canal libre");
static_assert(BUZZER_TIMER != FAN_TIMER && BUZZER_TIMER != PUMP_TIMER,
              "El buzzer necesita su propio timer para cambiar notas");

#endif // VISCOMETER_SLAVE_DEFINITIONS_H
