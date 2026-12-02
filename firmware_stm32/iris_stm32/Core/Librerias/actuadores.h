/*
  actuadores.h — Iris Pick · B3.1 + B3.3 · PWM de los 5 servos, la bomba y la válvula, con interpolador
  ----------------------------------------------------------------------------------------------------
  Timers (CubeMX, todos a 100 MHz con PSC 99 -> 1 µs por cuenta, ARR 19999 -> 50 Hz):
      J1 Base   TIM3 CH2 PA7     J4 Pitch     TIM3 CH1 PA6
      J2 Hombro TIM3 CH3 PB0     J5 Rotación  TIM1 CH1 PA8
      J3 Codo   TIM3 CH4 PB1     Bomba TIM4 CH1 PB6 · Válvula TIM4 CH2 PB7
  La PCB final es la referencia: mismos pines y canales, otro eje en cada uno
  (antes J1=PA6, J2=PA7, J3=PB0, J4=PB1). Verificación: python tools/pcb_vs_firmware.py
  CCR = ancho del pulso en µs.

  Convención de ángulos (protocolo y comandos): 0–180° en décimas (0–1800) con 0° = 500 µs y
  180° = 2500 µs en los 5 ejes (calibración de robótica, 7 nov 2026):
      J1, J2, J4, J5: robótica usa −90…+90 (0 = 1500 µs)  ->  ángulo propio = robótica + 90°
      J3:             robótica usa 0…180 (180 = 2500 µs)  ->  ángulo propio = robótica
  POSE VERTICAL = HOME = reposo (medida en el brazo, 9 nov 2026): J1 90°, J2 90°, J3 0°, J4 90°, J5 90°
      = 1500, 1500, 500, 1500, 1500 µs. J3 vertical = 0° (antes 180°/2500 µs: con 2500 el
      brazo se iba hacia abajo). J3 en vertical está en su extremo: solo dobla subiendo de 0° hacia su
      tope de 130° (1944 µs).
  Límites medidos (B3.2): J1 500–2500, J2 500–2500, J3 500–1944, J4 500–2444, J5 500–2500 µs.

  Seguridad:
    - Al arrancar: bomba y válvula en 500 µs (apagado) antes que nada; servos SIN pulso (sueltos).
    - Un servo de hobby salta a toda velocidad a lo que se le pida la primera vez. Por eso un eje
      suelto NO acepta movimientos: primero $HOME, que da a los 5 ejes la POSE VERTICAL de una vez
      (alguien sostiene el brazo en vertical en ese momento). Desde ahí, todo se mueve con rampa.
    - INTERPOLADOR (B3.3): tick de 20 ms, perfil suave (velocidad cero al empezar y al terminar),
      los ejes que se mueven llegan JUNTOS. Velocidad máxima: 30°/s en $J/$P/$HOME (calibración) y
      60°/s en $MOVE. Si el tiempo pedido es más corto, se alarga y se avisa.
    - Ángulos fuera de los límites del eje se recortan con aviso.
    - $STOP congela el movimiento donde esté (los servos NO se sueltan). ya no apaga la
      bomba ni la válvula: un cubo agarrado sigue agarrado; $VAC,0,1 lo suelta a propósito.

  Comandos (solo por la CONSOLA, USART1; por la ESP32 se rechazan en esta etapa):
      $HOME                    pose vertical: de golpe si algún eje está suelto; si no, por el camino seguro
                               de fsm.c (sube, gira solo J1 a 90°, vertical)
      $J,eje,ang               un eje a un ángulo (décimas de grado), a 30°/s. Ej.: $J,1,1200
      $P,eje,us                un eje a un pulso crudo (500–2500), a 30°/s; $P,eje,0 = soltar ese eje
      $MOVE,a1,a2,a3,a4,a5,t   los 5 ejes juntos en t ms (décimas de grado). Ej.: $MOVE,900,900,1800,900,900,2000
      $VAC,b,v                 bomba y válvula (1 = encendida, 0 = apagada)
      $OFF                     suelta los 5 servos y apaga bomba y válvula
  '?' muestra los pulsos reales de los registros y si hay un movimiento en curso.
*/
#ifndef ACTUADORES_H
#define ACTUADORES_H

#include <stdint.h>
#include "lineas.h"
#include "protocolo.h"

#define ACT_EJES        5
#define ACT_US_MIN      500
#define ACT_US_MAX      2500
#define ACT_US_VAC_OFF  500
#define ACT_US_VAC_ON   2500
#define ACT_VEL_DIAG    30      // °/s máximos en $J, $P y $HOME con rampa
#define ACT_VEL_MOVE    60      // °/s máximos en $MOVE

typedef struct {
  const char *nombre;
  uint16_t us_0;                // pulso a 0°   (500 en los 5 ejes)
  uint16_t us_180;              // pulso a 180° (2500 en los 5 ejes)
  uint16_t lim_min, lim_max;    // pulsos permitidos en el brazo (se ajustan en B3.2)
} act_cal_t;

void     act_iniciar(void);                          // primero de todo en iris_iniciar()
void     act_tick(uint32_t ahora_ms);                // cada 20 ms: avanza el interpolador
void     act_vac(uint8_t bomba, uint8_t valvula);
void     act_detener(void);                          // congela el movimiento en curso
void     act_soltar_todo(void);
int      act_home(void);                             // 1 = energizó en la vertical; 0 = ya energizados (no mueve)
uint8_t  act_moviendo(void);
uint16_t act_leer_us(uint8_t canal);                 // 1–5 servos, 6 bomba, 7 válvula (CCR real)
int      act_comando(canal_t origen, const proto_linea_t *l);   // 1 = era un comando de actuadores
void     act_imprimir(canal_t destino);                 // '?': pulsos + pines
void     act_imprimir_pines(canal_t destino);           // una línea: qué pin lleva cada eje (PCB v3)

/* B6 (D2/D3, 11 nov 2026): lo que usa la FSM real (fsm.c). Ejes 0–4 = J1–J5. */
uint8_t  act_todos_energizados(void);                  // 1 = los 5 ejes con pulso (HOME hecho)
float    act_pos_us(uint8_t eje);                      // pulso actual del interpolador (µs)
float    act_ang_a_us(uint8_t eje, int32_t ddeg);      // décimas de grado -> µs
uint16_t act_vertical_us(uint8_t eje);                 // pose vertical = HOME = reposo
uint8_t  act_ang_en_limites(uint8_t eje, int32_t ddeg);   // 1 = dentro de los topes medidos (B3.2)
uint32_t act_mover_us(const float obj[ACT_EJES], uint32_t vel_max);   // 5 ejes juntos; devuelve ms
uint8_t  act_bomba_encendida(void);
uint8_t  act_valvula_abierta(void);

#endif
