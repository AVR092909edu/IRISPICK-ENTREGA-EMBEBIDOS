/*
  us.h — Iris Pick · B4.3 (D1, 11 nov 2026) · Ultrasonido HC-SR04: TRIG = PB12 (US_TRIG), ECHO = PB13 (US_ECHO,
  por el divisor R1/R2 de la PCB: 5 V -> 3,3 V)
  ----------------------------------------------------------------------------------------------------------
  NO BLOQUEANTE. Una medida = 5 lecturas separadas 60 ms (la hoja de datos pide >= 60 ms entre disparos):
    1. us_tick() da el pulso de 10 µs en TRIG (la única espera activa: 10 µs).
    2. El ancho del pulso de ECHO lo mide una INTERRUPCIÓN (EXTI13, flanco de subida y de bajada) con el
       contador de ciclos del núcleo (DWT->CYCCNT, 100 MHz = 10 ns). Así la medida no depende de lo que
       tarde el bucle principal (el sensor de color usa I2C bloqueante de hasta ~5 ms).
    3. Cada lectura es una de estas
         mm         ECHO subió y bajó, 20–2000 mm (mm = µs · 343 / 2000, sonido a ~20 °C, ida y vuelta)
         LEJOS      ECHO subió pero el pulso pasa de 2000 mm o no bajó en 30 ms (el HC-SR04 sin objeto da
                    un pulso de ~38 ms): lectura VÁLIDA de "no hay nada delante" = casilla SIN CUBO
         CERCA      pulso de menos de 20 mm (algo pegado al sensor)
         SIN PULSO  ECHO no subió en 30 ms: el sensor no contestó = FALLA (desconectado, sin 5 V, TRIG/ECHO)
  Mediana: con 3 o más lecturas en mm -> la mediana de esas. Si no: US_SIN_PULSO si la MAYORÍA (3 de 5)
  fueron sin pulso (sensor caído -> la FSM da WAIT,SENSOR,US); si no, US_LEJOS (o US_CERCA si hubo más
  cerca que lejos): la FSM lo toma como "no hay cubo" -> WAIT,NO_CUBE,k.
  Antes (D1) "sin eco" mezclaba las dos cosas: una casilla vacía con el fondo lejos parecía sensor caído.
  Medida completa ≈ 5 × 60 ms = 0,3 s.

  ¿Por qué EXTI y no CubeMX? PB13 está en el .ioc como entrada simple (GPIO_Input con pull-down) y la regla
  del proyecto es no regenerar CubeMX sin querer. us_iniciar() reconfigura PB13 como entrada con
  interrupción en los dos flancos y us.c define EXTI15_10_IRQHandler. Si algún día se activa EXTI13 en
  CubeMX, el enlazador avisará de un EXTI15_10_IRQHandler duplicado: entonces se borra el de us.c y se
  llama a us_isr_echo() desde el bloque USER CODE de stm32f4xx_it.c.

  Comandos (solo por la consola, USART1):
      $US        una medida: imprime las 5 lecturas (mm / lejos / cerca / sin_pulso) y la mediana
  '?' muestra los contadores: medidas, lecturas sin pulso, lejos y cerca, y la última mediana.
*/
#ifndef US_H
#define US_H

#include <stdint.h>
#include "lineas.h"
#include "protocolo.h"

#define US_LECTURAS 5
#define US_SIN_PULSO (-1)      // ECHO no subió: sensor caído o desconectado (FALLA)
#define US_LEJOS     (-2)      // ECHO subió, pulso > 2000 mm o sin bajada en 30 ms: nada delante (SIN CUBO)
#define US_CERCA     (-3)      // pulso < 20 mm

typedef enum { US_DUENO_CONSOLA = 0, US_DUENO_FSM = 1 } us_dueno_t;

typedef struct {
  int16_t lectura[US_LECTURAS];   // mm, US_LEJOS, US_CERCA o US_SIN_PULSO
  int16_t mediana_mm;             // mm, US_LEJOS, US_CERCA o US_SIN_PULSO
  uint8_t validas, sin_pulso, lejos, cerca;
} us_medida_t;

void    us_iniciar(void);                           // en iris_iniciar
void    us_tick(uint32_t ahora_ms);                 // en cada vuelta del while (no bloquea)
int     us_medir_mm(us_dueno_t quien);              // arranca una medida (mediana de 5). 0 = arrancó · -2 = ocupado
uint8_t us_listo(us_dueno_t quien, us_medida_t *res);   // 1 = terminó SU medida (res con las 5 lecturas)
void    us_cancelar(us_dueno_t quien);              // abandona su medida (STOP)
int     us_comando(canal_t origen, const proto_linea_t *l);   // 1 = era $US
void    us_imprimir(canal_t destino);               // para '?'
void    us_isr_echo(void);                          // la llama EXTI15_10_IRQHandler (us.c)

#endif
