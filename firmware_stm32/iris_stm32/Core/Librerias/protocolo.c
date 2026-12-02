/*
  protocolo.c — Iris Pick · B1.4 · Formato del protocolo v2. Ver protocolo.h.
*/
#include "protocolo.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

uint8_t proto_checksum(const char *ini, const char *fin) {
  uint8_t cs = 0;
  for (const char *p = ini; p < fin; p++) cs ^= (uint8_t)*p;
  return cs;
}

static int hex(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

int proto_parsear(const char *linea, proto_linea_t *out) {
  memset(out, 0, sizeof *out);
  const char *ini = strchr(linea, '$');
  if (ini == NULL) return 0;
  ini++;                                              // el cuerpo empieza después del '$'
  const char *ast = strrchr(ini, '*');
  const char *fin = ast ? ast : ini + strlen(ini);

  if (ast) {
    out->tenia_cs = 1;
    out->cs_calculado = proto_checksum(ini, ast);
    int h1 = hex(ast[1]), h2 = (h1 >= 0) ? hex(ast[2]) : -1;
    if (h1 >= 0 && h2 >= 0 && ast[3] == '\0') {
      out->cs_recibido = (uint8_t)(h1 * 16 + h2);
      out->cs_ok = (out->cs_recibido == out->cs_calculado);
    }                                                 // si no son 2 hex exactos: cs_ok = 0
  }

  size_t largo = (size_t)(fin - ini);
  if (largo > LINEAS_MAX) largo = LINEAS_MAX;
  memcpy(out->buf, ini, largo);
  out->buf[largo] = '\0';

  char *p = out->buf;
  out->campo[out->n++] = p;
  for (; *p; p++) {
    if (*p != ',') continue;
    *p = '\0';
    if (out->n < PROTO_MAX_CAMPOS) out->campo[out->n++] = p + 1;
    else out->demasiados = 1;
  }
  return 1;
}

int proto_entero(const char *s, int32_t *valor) {
  if (s == NULL || *s == '\0') return 0;
  int signo = 1;
  if (*s == '-') { signo = -1; s++; if (*s == '\0') return 0; }
  int32_t v = 0;
  for (; *s; s++) {
    if (*s < '0' || *s > '9') return 0;
    if (v > 100000000) return 0;                      // absurdo para este protocolo
    v = v * 10 + (*s - '0');
  }
  *valor = signo * v;
  return 1;
}

void proto_enviar(const char *fmt, ...) {
  char cuerpo[220];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(cuerpo, sizeof cuerpo, fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof cuerpo - 1) n = sizeof cuerpo - 1;
  uint8_t cs = proto_checksum(cuerpo, cuerpo + n);
  lineas_printf(CANAL_ESP32,   "$%s*%02X\n", cuerpo, cs);
  lineas_printf(CANAL_CONSOLA, "$%s*%02X\n", cuerpo, cs);
}
