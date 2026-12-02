/*
  iris_app.c — Iris Pick · lógica propia de la STM32 (main.c solo llama a iris_iniciar / iris_ciclo)
  -------------------------------------------------------------------------------------------------
  B1.4 (protocolo v2 en MODO SIMULACIÓN):
    - Al arrancar imprime en la consola: IRIS STM32 lista (B1.4 simulacion) SYSCLK=... y la causa
      del reinicio. Desde ahí envía $STAT cada 1 s.
    - Cada línea con '$' (de cualquier UART) va a protocolo.c (formato) y fsm.c (qué hacer).
      Las respuestas ($ACK, $EVT, $STAT) salen por los DOS UART: la ESP32 y la consola.
    - '?' + Enter: contadores de los UART y estado de la máquina de estados.
    - Otra línea sin '$': se ignora con un aviso en la consola.
    - El LED (PC13) cambia de estado con cada línea del protocolo recibida.
  B3.3: act_tick() cada 20 ms mueve los servos con rampa ($HOME, $J, $P, $MOVE).
  B3.1: act_iniciar() arranca el PWM (bomba y válvula en 500 µs, servos sin pulso); comandos de
  diagnóstico $P, $J, $VAC, $OFF por la consola (actuadores.c); '?' muestra también los pulsos.
  B4.1: sensor de color TCS34725 (color.c): $RGB, $COLOR,STREAM, $CAL por la consola; no bloquea.
  B4.2: la FSM lee el color en BUSCAR ($EVT LEYENDO / LEIDO); $SIM,SENSOR,1 usa el sensor real.
  B4.3 (D1): ultrasonido HC-SR04 (us.c): $US por la consola; contadores en '?'.
  B6 (D2–D5): FSM con la lógica de búsqueda v3; $SIM,BRAZO,1 mueve los servos (ver fsm.h).
  Historia: en B1.3 era un eco ('<' + línea) para probar el lector de líneas.
*/
#include "iris_app.h"
#include "lineas.h"
#include "protocolo.h"
#include "fsm.h"
#include "actuadores.h"
#include "color.h"
#include "us.h"
#include <string.h>

#ifndef LED_Pin                 // si en CubeMX no se le puso la etiqueta "LED" a PC13
#define LED_Pin       GPIO_PIN_13
#define LED_GPIO_Port GPIOC
#endif

static void imprimir_contadores(canal_t destino) {
  for (int i = 0; i < CANAL_N; i++) {
    const lineas_stats_t *s = lineas_stats((canal_t)i);
    lineas_printf(destino,
                  "# %s lineas=%lu largas=%lu ore=%lu err=%lu desbordes=%lu no_impr=%lu max_ring=%u/%u"
                  " tx_perdidos=%lu max_tx=%u/%u\n",
                  lineas_nombre((canal_t)i), (unsigned long)s->lineas, (unsigned long)s->largas,
                  (unsigned long)s->ore, (unsigned long)s->otros_err, (unsigned long)s->desbordes,
                  (unsigned long)s->no_impr, (unsigned)s->max_ocupado, (unsigned)LINEAS_RING,
                  (unsigned long)s->tx_perdidos, (unsigned)s->tx_max, (unsigned)LINEAS_TX_RING);
  }
}

static void al_recibir_linea(canal_t canal, const char *linea, uint16_t largo) {
  (void)largo;
  if (strcmp(linea, "?") == 0) {
    imprimir_contadores(canal);
    fsm_imprimir_estado(canal);
    act_imprimir(canal);
    color_imprimir(canal);
    us_imprimir(canal);
    return;
  }
  static proto_linea_t l;                           // static: no gasta 300 B de pila en cada línea
  if (!proto_parsear(linea, &l)) {
    lineas_printf(CANAL_CONSOLA, "# %s: linea sin signo de pesos ignorada (%u caracteres)\n",
                  lineas_nombre(canal), (unsigned)largo);
    return;
  }
  HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
  fsm_comando(canal, &l);
}

static const char *causa_reinicio(void) {
  uint32_t csr = RCC->CSR;
  const char *causa = "desconocida";
  if      (csr & RCC_CSR_PORRSTF)  causa = "encendido";       // al encender también marca PIN y BOR
  else if (csr & RCC_CSR_IWDGRSTF) causa = "watchdog";
  else if (csr & RCC_CSR_SFTRSTF)  causa = "software (carga de firmware)";
  else if (csr & RCC_CSR_BORRSTF)  causa = "baja tension (BOR)";
  else if (csr & RCC_CSR_PINRSTF)  causa = "boton RESET";
  __HAL_RCC_CLEAR_RESET_FLAGS();
  return causa;
}

static uint32_t t_tick;

void iris_iniciar(void) {
  act_iniciar();                                             // B3.1: bomba/valvula en apagado ANTES que nada
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);   // PC13 es activo en bajo: SET = apagado
  lineas_iniciar(al_recibir_linea);
  lineas_printf(CANAL_CONSOLA, "\nIRIS STM32 lista (B6 FSM v3, brazo SIMULADO hasta SIM,BRAZO,1) SYSCLK=%lu Hz PCLK1=%lu PCLK2=%lu\n",
                (unsigned long)HAL_RCC_GetSysClockFreq(), (unsigned long)HAL_RCC_GetPCLK1Freq(),
                (unsigned long)HAL_RCC_GetPCLK2Freq());
  lineas_printf(CANAL_CONSOLA, "# reinicio por: %s. Escribe ? para ver los contadores\n", causa_reinicio());
  act_imprimir_pines(CANAL_CONSOLA);                         // orden de ejes de la PCB v3
  color_iniciar();                                           // B4.1: detecta el TCS34725 por I2C1
  us_iniciar();                                              // B4.3 (D1): HC-SR04, ECHO por interrupción
  t_tick = HAL_GetTick();
  fsm_iniciar(t_tick);
}

void iris_ciclo(void) {
  lineas_procesar();
  uint32_t ahora = HAL_GetTick();
  if ((uint32_t)(ahora - t_tick) >= 20) {           // tick de 20 ms de la máquina de estados
    t_tick += 20;
    fsm_tick(ahora);
    act_tick(ahora);                                // B3.3: interpolador de los servos
  }
  color_tick(ahora);                                // B4.1: lee el sensor si hay muestra lista
  us_tick(ahora);                                   // B4.3 (D1): ultrasonido, no bloquea
  fsm_latido(ahora);                                // $STAT cada 1 s
}
