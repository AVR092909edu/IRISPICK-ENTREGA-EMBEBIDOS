/*
  color.h — Iris Pick · B4.1 · Sensor de color TCS34725 (I2C1: PB8 SCL, PB9 SDA, dirección 0x29)
  ---------------------------------------------------------------------------------------------
  Mismo método del parcial del segundo corte (detectarColor: porcentajes + márgenes), con tres
  cambios para usarlo dentro del firmware del brazo:
    1. NO BLOQUEANTE: nada de HAL_Delay; color_tick() (cada vuelta del while) avanza la medida y los
       UART, el $STAT y el interpolador siguen funcionando mientras se mide.
    2. MULTIPLICADORES por canal (kR, kG, kB): corrigen que el sensor y su LED no responden igual a
       los tres colores ("balance de blancos"). Los calcula tools/calibrar_color_b4.py.
    3. MEDIDA ROBUSTA: una medida = N muestras; cada muestra arranca una integración NUEVA (AEN 0 -> 1)
       y se lee cuando termina (integración + 12 ms). Así toda la luz se recogió DESPUÉS de pedir la
       medida. Si las N no dan el mismo color, el resultado es 'X'.
       (Ojo, hallazgo del 8 nov: el bit AVALID del sensor NO se borra al leer; por eso se mide por tiempo.)

  Tiempo de una medida (por defecto 8 nov): 8 x (240 + 12) ms ≈ 2,0 s, y las 8
  muestras deben dar el mismo color. Se cambia con $CAL,TIEMPO,ms,n.

  Clasificación de cada muestra:
      R' = kR·R, G' = kG·G, B' = kB·B            (R, G, B = canales crudos)
      si C < CMIN                     -> 'N'  (no hay cubo delante)
      %R = 100·R'/(R'+G'+B') ...  (igual %G, %B)
      %R − %G ≥ mR y %R − %B ≥ mR    -> 'R'  (igual G con mG y B con mB)
      si no                           -> 'X'  (no identificado)

  Comandos (solo consola, USART1):
      $RGB                     una medida completa: crudos, %, color, muestras iguales y duración
      $COLOR,STREAM,1 / 0      imprime cada muestra "# RGBC r g b c | %r %g %b -> L" (calibración)
      $CAL,COLOR,kR,kG,kB,mR,mG,mB,cmin    k en centésimas (100 = 1,00), márgenes en puntos %, cmin crudo
      $CAL,TIEMPO,ms,n         integración (24–614 ms) y muestras por medida (1–8)
      $CAL?                    calibración actual
  La calibración vive en RAM: al reiniciar vuelven los valores por defecto de color.c (se cambian
  pegando ahí la línea que imprime el script de calibración).
*/
#ifndef COLOR_H
#define COLOR_H

#include <stdint.h>
#include "lineas.h"
#include "protocolo.h"

typedef enum { COLOR_DUENO_CONSOLA = 0, COLOR_DUENO_FSM = 1 } color_dueno_t;

typedef struct {
  uint16_t r, g, b, c;         // promedio de los canales crudos
  uint8_t  pr, pg, pb;         // porcentajes tras los multiplicadores
  char     color;              // 'R', 'G', 'B', 'N' (sin cubo) o 'X' (no identificado / inestable)
  uint8_t  iguales, n;         // cuántas muestras dieron 'color' de las n tomadas
  uint32_t ms;                 // duración de la medida
} color_medida_t;

void    color_iniciar(void);                          // en iris_iniciar (después de MX_I2C1_Init)
void    color_tick(uint32_t ahora_ms);                // en cada vuelta del while (no bloquea)
int     color_medir(color_dueno_t quien);             // 0 = arrancó · -1 = sin sensor · -2 = ocupado
uint8_t color_listo(color_dueno_t quien, color_medida_t *res);   // 1 = terminó SU medida
void    color_cancelar(color_dueno_t quien);          // abandona su medida (STOP)
uint8_t color_presente(void);                         // 1 = el sensor respondió
const char *color_nombre(char c);                     // 'R' -> "ROJO", ...
int     color_comando(canal_t origen, const proto_linea_t *l);  // 1 = era un comando de color
void    color_imprimir(canal_t destino);              // para '?'

#endif
