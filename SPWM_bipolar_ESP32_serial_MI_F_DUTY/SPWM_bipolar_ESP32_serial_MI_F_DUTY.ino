/*
  SPWM bipolar - GENERADOR DE SENALES LOGICAS (ESP32 clasico)
  Arduino-ESP32 core 3.x / ESP-IDF 5.x

  GPIO14 = PWM     (logica 3.3 V)
  GPIO27 = PWM_N   (logica 3.3 V)
  Portadora fija: 20 kHz, centrada (MCPWM)
  Frecuencia inicial de la referencia: 60 Hz
  Indice de modulacion inicial: 1.0
  Duty medio inicial: 50 %
  Tiempo muerto nominal: 500 ns

  Monitor serie: 115200 baudios; fin de linea: Nueva linea.
  Comandos:
    MI 0.80      indice de modulacion entre 0.00 y 1.00
    F 60         frecuencia fundamental entre 1 y 200 Hz
    DUTY 50      duty medio de 1 a 99 porciento (50 por defecto)
    ESTADO       muestra configuracion actual
    AYUDA        muestra comandos

  IMPORTANTE: la portadora es triangular, su frecuencia NO cambia.
  DUTY ajusta el centro del ciclo de trabajo modulado (D0), no la
  simetria de la onda triangular. Si DUTY != 50 se crea offset DC.

  SOLO para evaluar senales logicas con la etapa de potencia desenergizada.
  El tiempo muerto nominal NO sustituye la verificacion de hardware.
*/

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "driver/mcpwm_prelude.h"
#include "esp_err.h"

constexpr int GPIO_PWM = 14;
constexpr int GPIO_PWM_N = 27;

constexpr uint32_t F_CARRIER_HZ = 20000UL;
constexpr uint32_t MCPWM_RES_HZ = 10000000UL;  // 100 ns/tick
constexpr uint32_t PERIOD_TICKS = MCPWM_RES_HZ / F_CARRIER_HZ; // 500
constexpr uint32_t PEAK_TICKS = PERIOD_TICKS / 2;             // 250, modo UP_DOWN
constexpr uint32_t DEADTIME_NS = 500UL;
constexpr uint32_t DEADTIME_TICKS = DEADTIME_NS / 100UL;      // 5

constexpr double FRECUENCIA_INICIAL = 60.0;
constexpr float MI_INICIAL = 1.0f;
constexpr float DUTY_INICIAL = 50.0f;  // porcentaje
constexpr double F_MIN_HZ = 1.0;
constexpr double F_MAX_HZ = 200.0;

constexpr uint16_t LUT_SIZE = 1024;
int16_t sineLUT[LUT_SIZE];      // Seno escalado a +/-32767

mcpwm_timer_handle_t pwmTimer = nullptr;
mcpwm_oper_handle_t pwmOperator = nullptr;
mcpwm_cmpr_handle_t pwmComparator = nullptr;
mcpwm_gen_handle_t genPWM = nullptr;
mcpwm_gen_handle_t genPWM_N = nullptr;

// Variables enteras compartidas con ISR (actualizacion atomica en ESP32)
volatile uint32_t phaseAccumulator = 0;
volatile uint32_t phaseStep = 0;
volatile uint16_t miQ15 = 32767;
volatile uint16_t dutyBaseQ15 = 16384; // 50 % de 32768

// Valores para reportar por consola (solo accedidos desde loop)
double fSenoActual = FRECUENCIA_INICIAL;
float miActual = MI_INICIAL;
float dutyActual = DUTY_INICIAL;

char entradaSerie[64];
size_t longitudEntrada = 0;

static bool IRAM_ATTR onCarrierZero(mcpwm_timer_handle_t timer,
                                     const mcpwm_timer_event_data_t *event,
                                     void *userData) {
  (void)timer;
  (void)event;
  (void)userData;

  phaseAccumulator += phaseStep;
  const uint16_t idx = (uint16_t)(phaseAccumulator >> 22); // 10 bits altos

  // Aproximacion en punto fijo para no recalcular seno en la ISR.
  const int32_t sinQ15 = (int32_t)sineLUT[idx];
  const int32_t mQ15 = ((int32_t)miQ15 * sinQ15) >> 15;

  // D(t) = D0 + (MI/2)*sin(2*pi*f*t)
  // dutyBaseQ15 equivale a D0*32768; mQ15 equivale a MI*sin*32768.
  int32_t dutyQ15 = (int32_t)dutyBaseQ15 + (mQ15 / 2);
  if (dutyQ15 < 0) dutyQ15 = 0;
  if (dutyQ15 > 32768) dutyQ15 = 32768;

  // PWM centrado: compare = PEAK_TICKS * (1 - duty).
  int32_t compareTicks =
    ((int32_t)PEAK_TICKS * (32768 - dutyQ15) + 16384) / 32768;

  // Evita los limites exactos 0/PEAK, donde no hay evento compare confiable.
  if (compareTicks < 1) compareTicks = 1;
  if (compareTicks > (int32_t)PEAK_TICKS - 1) compareTicks = (int32_t)PEAK_TICKS - 1;

  mcpwm_comparator_set_compare_value(pwmComparator, (uint32_t)compareTicks);
  return false;
}

void establecerFrecuencia(double hz) {
  uint32_t nuevoPaso = (uint32_t)llround((hz / (double)F_CARRIER_HZ) * 4294967296.0);
  phaseStep = nuevoPaso;
  fSenoActual = hz;
}

void establecerModulacion(float mi) {
  uint16_t nuevoMI = (uint16_t)lroundf(mi * 32767.0f);
  miQ15 = nuevoMI;
  miActual = mi;
}

void establecerDuty(float porcentaje) {
  dutyBaseQ15 = (uint16_t)lroundf(porcentaje * 32768.0f / 100.0f);
  dutyActual = porcentaje;
}

// No permite que D0 +/- MI/2 salga del intervalo de duty 0..100 %.
// El recorte de los extremos del comparador sigue siendo necesario.
bool parametrosCompatibles(double mi, double dutyPorcentaje) {
  const double centro = dutyPorcentaje / 100.0;
  return centro - mi / 2.0 >= -0.000001 &&
         centro + mi / 2.0 <= 1.000001;
}

void imprimirEstado() {
  Serial.println();
  Serial.println("--- ESTADO SPWM ---");
  Serial.printf("Portadora: %lu Hz (fija)\n", (unsigned long)F_CARRIER_HZ);
  Serial.printf("Fundamental: %.2f Hz\n", fSenoActual);
  Serial.printf("Indice MI: %.3f\n", miActual);
  Serial.printf("Duty medio D0: %.1f %%\n", dutyActual);
  Serial.printf("Duty ideal variable: %.1f a %.1f %%\n",
                dutyActual - 50.0f * miActual,
                dutyActual + 50.0f * miActual);
  Serial.printf("GPIO PWM: %d | GPIO PWM_N: %d\n", GPIO_PWM, GPIO_PWM_N);
  Serial.printf("Tiempo muerto nominal: %lu ns\n", (unsigned long)DEADTIME_NS);
  Serial.println("-------------------");
}

void imprimirAyuda() {
  Serial.println("Comandos (separar con espacio):");
  Serial.println("  MI 0.8    -> indice 0.0 a 1.0");
  Serial.println("  F 60      -> frecuencia fundamental 1 a 200 Hz");
  Serial.println("  DUTY 50   -> duty medio 1 a 99 %, compatible con MI");
  Serial.println("  ESTADO    -> ver valores actuales");
  Serial.println("  AYUDA     -> ver esta lista");
  Serial.println("La portadora permanece fija en 20 kHz.");
  Serial.println("DUTY distinto de 50 % produce offset DC en la SPWM ideal.");
}

bool leerNumero(const char *cadena, double &numero) {
  if (cadena == nullptr || *cadena == '\0') return false;
  char *fin = nullptr;
  const double valor = strtod(cadena, &fin);
  if (fin == cadena || *fin != '\0' || !isfinite(valor)) return false;
  numero = valor;
  return true;
}

void procesarComando(char *linea) {
  char *comando = strtok(linea, " \t");
  if (comando == nullptr) return;

  for (char *p = comando; *p; ++p) {
    *p = (char)toupper((unsigned char)*p);
  }

  if (strcmp(comando, "AYUDA") == 0 || strcmp(comando, "HELP") == 0) {
    imprimirAyuda();
    return;
  }
  if (strcmp(comando, "ESTADO") == 0 || strcmp(comando, "STATUS") == 0) {
    imprimirEstado();
    return;
  }

  const bool cambioMI = strcmp(comando, "MI") == 0;
  const bool cambioF = strcmp(comando, "F") == 0 || strcmp(comando, "FREC") == 0;
  const bool cambioDuty = strcmp(comando, "DUTY") == 0 || strcmp(comando, "D") == 0;

  if (!cambioMI && !cambioF && !cambioDuty) {
    Serial.println("Comando desconocido. Escribe AYUDA.");
    return;
  }

  char *argumento = strtok(nullptr, " \t");
  char *extra = strtok(nullptr, " \t");
  double valor = 0.0;
  if (extra != nullptr || !leerNumero(argumento, valor)) {
    Serial.println("Valor invalido. Ejemplos: MI 0.8 | F 60 | DUTY 50");
    return;
  }

  if (cambioMI) {
    if (valor < 0.0 || valor > 1.0) {
      Serial.println("Error: MI debe estar entre 0.0 y 1.0.");
      return;
    }
    if (!parametrosCompatibles(valor, dutyActual)) {
      Serial.printf("Error: MI %.3f excede lo permitido para DUTY %.1f %%.\n", valor, dutyActual);
      Serial.printf("MI maximo para ese duty: %.3f\n",
                    2.0 * fmin(dutyActual / 100.0, 1.0 - dutyActual / 100.0));
      return;
    }
    establecerModulacion((float)valor);
    Serial.printf("MI actualizado a %.3f\n", miActual);
  } else if (cambioDuty) {
    if (valor < 1.0 || valor > 99.0) {
      Serial.println("Error: DUTY debe estar entre 1 y 99 %.");
      return;
    }
    if (!parametrosCompatibles(miActual, valor)) {
      Serial.printf("Error: DUTY %.1f %% no es compatible con MI %.3f.\n",
                    valor, miActual);
      Serial.printf("Con ese MI, DUTY debe estar entre %.1f %% y %.1f %%.\n",
                    miActual * 50.0, 100.0 - miActual * 50.0);
      Serial.println("Reduce MI primero si deseas desplazar el duty medio.");
      return;
    }
    establecerDuty((float)valor);
    Serial.printf("Duty medio actualizado a %.1f %%\n", dutyActual);
    if (fabsf(dutyActual - 50.0f) > 0.001f) {
      Serial.println("AVISO: la SPWM tiene componente continua (solo prueba logica).");
    }
  } else {
    if (valor < F_MIN_HZ || valor > F_MAX_HZ) {
      Serial.println("Error: frecuencia permitida entre 1 y 200 Hz.");
      return;
    }
    establecerFrecuencia(valor);
    Serial.printf("Frecuencia fundamental actualizada a %.2f Hz\n", fSenoActual);
  }
}

void atenderSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (longitudEntrada != 0) {
        entradaSerie[longitudEntrada] = '\0';
        procesarComando(entradaSerie);
        longitudEntrada = 0;
      }
    } else if (c >= 32 && c <= 126) {
      if (longitudEntrada < sizeof(entradaSerie) - 1) {
        entradaSerie[longitudEntrada++] = c;
      } else {
        longitudEntrada = 0;
        Serial.println("Comando demasiado largo.");
      }
    }
  }
}

void setup() {
  pinMode(GPIO_PWM, OUTPUT);
  pinMode(GPIO_PWM_N, OUTPUT);
  digitalWrite(GPIO_PWM, LOW);
  digitalWrite(GPIO_PWM_N, LOW);

  Serial.begin(115200);

  for (uint16_t i = 0; i < LUT_SIZE; ++i) {
    const float angulo = (2.0f * PI * i) / LUT_SIZE;
    sineLUT[i] = (int16_t)lroundf(32767.0f * sinf(angulo));
  }

  establecerModulacion(MI_INICIAL);
  establecerDuty(DUTY_INICIAL);
  establecerFrecuencia(FRECUENCIA_INICIAL);

  mcpwm_timer_config_t timerCfg = {};
  timerCfg.group_id = 0;
  timerCfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  timerCfg.resolution_hz = MCPWM_RES_HZ;
  timerCfg.period_ticks = PERIOD_TICKS;
  timerCfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN;
  ESP_ERROR_CHECK(mcpwm_new_timer(&timerCfg, &pwmTimer));

  mcpwm_operator_config_t operCfg = {};
  operCfg.group_id = 0;
  ESP_ERROR_CHECK(mcpwm_new_operator(&operCfg, &pwmOperator));
  ESP_ERROR_CHECK(mcpwm_operator_connect_timer(pwmOperator, pwmTimer));

  mcpwm_comparator_config_t cmprCfg = {};
  cmprCfg.flags.update_cmp_on_tez = true;
  ESP_ERROR_CHECK(mcpwm_new_comparator(pwmOperator, &cmprCfg, &pwmComparator));
  ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(pwmComparator, PEAK_TICKS / 2));

  mcpwm_generator_config_t genCfg = {};
  genCfg.gen_gpio_num = GPIO_PWM;
  ESP_ERROR_CHECK(mcpwm_new_generator(pwmOperator, &genCfg, &genPWM));

  genCfg.gen_gpio_num = GPIO_PWM_N;
  ESP_ERROR_CHECK(mcpwm_new_generator(pwmOperator, &genCfg, &genPWM_N));

  // PWM centrada, ambas transiciones asociadas al comparador.
  ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
    genPWM, MCPWM_GEN_COMPARE_EVENT_ACTION(
      MCPWM_TIMER_DIRECTION_UP, pwmComparator, MCPWM_GEN_ACTION_HIGH)));
  ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
    genPWM, MCPWM_GEN_COMPARE_EVENT_ACTION(
      MCPWM_TIMER_DIRECTION_DOWN, pwmComparator, MCPWM_GEN_ACTION_LOW)));

  // Dos salidas complementarias con retraso de encendido nominal.
  mcpwm_dead_time_config_t deadA = {};
  deadA.posedge_delay_ticks = DEADTIME_TICKS;
  ESP_ERROR_CHECK(mcpwm_generator_set_dead_time(genPWM, genPWM, &deadA));

  mcpwm_dead_time_config_t deadB = {};
  deadB.negedge_delay_ticks = DEADTIME_TICKS;
  deadB.flags.invert_output = true;
  ESP_ERROR_CHECK(mcpwm_generator_set_dead_time(genPWM, genPWM_N, &deadB));

  mcpwm_timer_event_callbacks_t callbacks = {};
  callbacks.on_empty = onCarrierZero;
  ESP_ERROR_CHECK(mcpwm_timer_register_event_callbacks(pwmTimer, &callbacks, nullptr));

  ESP_ERROR_CHECK(mcpwm_timer_enable(pwmTimer));
  ESP_ERROR_CHECK(mcpwm_timer_start_stop(pwmTimer, MCPWM_TIMER_START_NO_STOP));

  Serial.println("SPWM bipolar (salidas logicas) iniciado.");
  imprimirEstado();
  imprimirAyuda();
}

void loop() {
  atenderSerial();
  delay(1);
}
