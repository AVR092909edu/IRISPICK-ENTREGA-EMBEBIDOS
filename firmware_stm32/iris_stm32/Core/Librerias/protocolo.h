/*
  protocolo.h — Iris Pick · B1.4 · Formato del protocolo v2 en la STM32
  ---------------------------------------------------------------------
  Solo el FORMATO (qué significa cada comando lo decide fsm.c):
    $CAMPO,CAMPO,...*CS      CS = XOR de los caracteres entre '$' y '*', 2 dígitos hex.
  - Todo lo que llegue antes del '$' se ignora (byte basura al arrancar, visto en B1.2).
  - El CS se acepta en mayúsculas o minúsculas; la STM32 siempre lo envía en mayúsculas.
  - proto_enviar() arma la línea con su checksum y la manda por LOS DOS UART:
    USART2 (ESP32 -> PC) y USART1 (consola: así en Hercules se ve todo lo que sale).
  Regla de la consola: los mensajes de depuración empiezan con '#' o '!!' y NUNCA llevan '$',
  para que la PC no los confunda con el protocolo.
*/
#ifndef PROTOCOLO_H
#define PROTOCOLO_H

#include <stdint.h>
#include "lineas.h"

#define PROTO_MAX_CAMPOS 24

typedef struct {
  char    buf[LINEAS_MAX + 1];          // copia del cuerpo con las comas cambiadas por '\0'
  char   *campo[PROTO_MAX_CAMPOS];      // campo[0] = comando ("PICK", "STEP", ...)
  uint8_t n;                            // número de campos, contando el comando
  uint8_t demasiados;                   // 1 = había más de PROTO_MAX_CAMPOS campos
  uint8_t tenia_cs;                     // 1 = venía con '*CS'
  uint8_t cs_ok;                        // 1 = el CS coincide
  uint8_t cs_recibido, cs_calculado;
} proto_linea_t;

int     proto_parsear(const char *linea, proto_linea_t *out);   // 0 = la línea no tiene '$'
uint8_t proto_checksum(const char *ini, const char *fin);       // XOR de [ini, fin)
int     proto_entero(const char *s, int32_t *valor);            // 1 = entero válido (solo dígitos, '-' opcional)
void    proto_enviar(const char *fmt, ...);                     // cuerpo sin '$' ni '*CS'

#endif
