/*
  lineas.h — Iris Pick · B1.3 · Lector de líneas por UART (interrupción + búfer circular)
  ---------------------------------------------------------------------------------------
  Dos canales con el mismo código:
    CANAL_CONSOLA = USART1 (PA9/PA10) -> mini debugger ST-Link (COM16) -> Hercules / PC
    CANAL_ESP32   = USART2 (PA2/PA3)  -> ESP32-S3 (GPIO18/GPIO17)

  Cómo funciona:
    - La interrupción recibe 1 byte y lo guarda en un búfer circular de LINEAS_RING bytes.
      No hace nada más (rápida, nunca se bloquea).
    - lineas_procesar() (en el while(1)) saca los bytes, arma la línea hasta '\n',
      descarta '\r' y bytes no imprimibles, y llama al callback con la línea completa.
    - Línea de más de LINEAS_MAX caracteres -> se descarta entera con aviso en la consola.
    - Overrun (ORE) u otro error del UART -> se cuenta y la recepción se rearma sola.
  Envío (desde B1.3, 4 nov 2026) — NO bloqueante:
    - lineas_printf() copia el mensaje a un búfer circular de salida (LINEAS_TX_RING bytes por
      canal) y vuelve enseguida; la interrupción de transmisión lo va sacando por el UART.
      Así los dos UART transmiten en paralelo y el while(1) nunca se queda esperando al UART.
    - Si el búfer de salida no tiene espacio para el mensaje entero:
        CANAL_ESP32   -> espera hasta LINEAS_TX_ESPERA_MS a que se libere (el protocolo no debe
                         perder mensajes); si aun así no cabe, se descarta y se cuenta.
        CANAL_CONSOLA -> se descarta enseguida y se cuenta (la consola es solo depuración).
      Un mensaje se envía completo o no se envía: nunca se corta a la mitad.
  Escribe '?' + Enter en cualquier canal para ver los contadores (lo hace iris_app.c).
*/
#ifndef LINEAS_H
#define LINEAS_H

#include "main.h"
#include <stdint.h>

#define LINEAS_MAX   200     // caracteres útiles por línea (sin '\n')
#define LINEAS_RING  1024    // bytes del búfer circular de recepción de cada canal
#define LINEAS_TX_RING 2048  // bytes del búfer circular de envío de cada canal
#define LINEAS_TX_ESPERA_MS 50  // espera máxima por espacio de envío (solo CANAL_ESP32)

typedef enum { CANAL_CONSOLA = 0, CANAL_ESP32 = 1, CANAL_N } canal_t;

typedef void (*linea_cb_t)(canal_t canal, const char *linea, uint16_t largo);

typedef struct {
  uint32_t lineas;       // líneas entregadas al callback
  uint32_t largas;       // líneas descartadas por largas
  uint32_t ore;          // errores de overrun del UART
  uint32_t otros_err;    // ruido, trama, paridad
  uint32_t desbordes;    // bytes perdidos porque el búfer circular estaba lleno
  uint32_t no_impr;      // bytes no imprimibles descartados (p. ej. basura al arrancar)
  uint16_t max_ocupado;  // máximo de bytes esperando en el búfer (para ver el margen)
  uint32_t tx_perdidos;  // mensajes de salida descartados por falta de espacio
  uint16_t tx_max;       // máximo de bytes esperando en el búfer de salida
} lineas_stats_t;

void lineas_iniciar(linea_cb_t cb);                       // llamar una vez, después de MX_USARTx_Init
void lineas_procesar(void);                               // llamar en cada vuelta del while(1)
void lineas_printf(canal_t canal, const char *fmt, ...);  // envío NO bloqueante (máx. 255 caracteres)
uint8_t lineas_tx_vacio(canal_t canal);                   // 1 = ya salió todo lo pendiente de ese canal
const lineas_stats_t *lineas_stats(canal_t canal);
const char *lineas_nombre(canal_t canal);                 // "USART1" / "USART2"

#endif
