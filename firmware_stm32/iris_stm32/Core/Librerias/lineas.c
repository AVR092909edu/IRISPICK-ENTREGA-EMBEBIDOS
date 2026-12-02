/*
  lineas.c — Iris Pick · B1.3 · Lector de líneas y envío por interrupción. Ver lineas.h.
  Este archivo define HAL_UART_RxCpltCallback, HAL_UART_TxCpltCallback y HAL_UART_ErrorCallback:
  no deben definirse en ningún otro lado (main.c, librerías del banco, ...).
*/
#include "lineas.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;   // los declara CubeMX en main.c
extern UART_HandleTypeDef huart2;

typedef struct {
  UART_HandleTypeDef *huart;
  volatile uint8_t  ring[LINEAS_RING];
  volatile uint16_t cabeza;          // la escribe solo la interrupción
  volatile uint16_t cola;            // la escribe solo lineas_procesar()
  uint8_t  byte_rx;                  // destino de HAL_UART_Receive_IT (1 byte)
  char     linea[LINEAS_MAX + 1];
  uint16_t largo;
  uint8_t  descartando;              // 1 = se está tirando una línea larga hasta su '\n'
  uint16_t largo_descartado;
  /* envío */
  uint8_t  tx[LINEAS_TX_RING];
  volatile uint16_t tx_cabeza;       // la escribe solo lineas_printf() (ciclo principal)
  volatile uint16_t tx_cola;         // la escribe solo la interrupción de fin de envío
  volatile uint16_t tx_en_vuelo;     // bytes entregados a HAL_UART_Transmit_IT (0 = UART libre)
  lineas_stats_t st;
} canal_rx_t;

static canal_rx_t canales[CANAL_N];
static linea_cb_t callback = NULL;
static const char *NOMBRES[CANAL_N] = {"USART1", "USART2"};

static canal_rx_t *buscar(UART_HandleTypeDef *h) {
  for (int i = 0; i < CANAL_N; i++)
    if (canales[i].huart == h) return &canales[i];
  return NULL;
}

/* Rearma la recepción si quedó detenida (tras un error, o si HAL estaba ocupado
   cuando la interrupción intentó rearmar). Es el "seguro" contra el típico
   "funciona un rato y deja de recibir". */
static void armar(canal_rx_t *c) {
  if (c->huart->RxState == HAL_UART_STATE_READY)
    HAL_UART_Receive_IT(c->huart, &c->byte_rx, 1);
}

static uint16_t tx_ocupado(const canal_rx_t *c) {
  return (uint16_t)((c->tx_cabeza + LINEAS_TX_RING - c->tx_cola) % LINEAS_TX_RING);
}

/* Si el UART está libre y hay bytes pendientes, entrega el tramo contiguo más largo a
   HAL_UART_Transmit_IT. Se llama desde la interrupción (fin de envío) y desde el ciclo
   principal con las interrupciones apagadas, así nunca corren dos a la vez. */
static void tx_arrancar(canal_rx_t *c) {
  if (c->tx_en_vuelo || c->tx_cola == c->tx_cabeza) return;
  uint16_t cola = c->tx_cola, cab = c->tx_cabeza;
  uint16_t n = (cab > cola) ? (uint16_t)(cab - cola) : (uint16_t)(LINEAS_TX_RING - cola);
  if (HAL_UART_Transmit_IT(c->huart, &c->tx[cola], n) == HAL_OK)
    c->tx_en_vuelo = n;
  // si devolvió BUSY, se reintenta en el siguiente lineas_procesar() / lineas_printf()
}

static void tx_patear(canal_rx_t *c) {
  __disable_irq();
  tx_arrancar(c);
  __enable_irq();
}

void lineas_iniciar(linea_cb_t cb) {
  memset(canales, 0, sizeof canales);
  canales[CANAL_CONSOLA].huart = &huart1;
  canales[CANAL_ESP32].huart   = &huart2;
  callback = cb;
  for (int i = 0; i < CANAL_N; i++) {
    __HAL_UART_CLEAR_OREFLAG(canales[i].huart);   // limpia lo que haya llegado antes
    armar(&canales[i]);
  }
}

/* ---------------- interrupciones (llamadas por HAL_UART_IRQHandler) ---------------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h) {
  canal_rx_t *c = buscar(h);
  if (c == NULL) return;
  uint16_t sig = (uint16_t)((c->cabeza + 1) % LINEAS_RING);
  if (sig == c->cola) c->st.desbordes++;            // búfer lleno: se pierde este byte
  else { c->ring[c->cabeza] = c->byte_rx; c->cabeza = sig; }
  HAL_UART_Receive_IT(h, &c->byte_rx, 1);           // si falla, armar() lo reintenta
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) {
  canal_rx_t *c = buscar(h);
  if (c == NULL) return;
  c->tx_cola = (uint16_t)((c->tx_cola + c->tx_en_vuelo) % LINEAS_TX_RING);
  c->tx_en_vuelo = 0;
  tx_arrancar(c);                                   // sigue con lo que quede pendiente
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) {
  canal_rx_t *c = buscar(h);
  if (c == NULL) return;
  if (h->ErrorCode & HAL_UART_ERROR_ORE) c->st.ore++;
  else                                   c->st.otros_err++;
  __HAL_UART_CLEAR_OREFLAG(h);                      // en F4: lee SR y luego DR
  HAL_UART_Receive_IT(h, &c->byte_rx, 1);
}

/* ---------------- ciclo principal ---------------- */
void lineas_procesar(void) {
  for (int i = 0; i < CANAL_N; i++) {
    canal_rx_t *c = &canales[i];
    armar(c);
    tx_patear(c);                                   // seguro: por si un arranque devolvió BUSY

    uint16_t cab = c->cabeza;                       // copia: la interrupción puede seguir escribiendo
    uint16_t ocupado = (uint16_t)((cab + LINEAS_RING - c->cola) % LINEAS_RING);
    if (ocupado > c->st.max_ocupado) c->st.max_ocupado = ocupado;

    while (c->cola != cab) {
      uint8_t b = c->ring[c->cola];
      c->cola = (uint16_t)((c->cola + 1) % LINEAS_RING);

      if (b == '\n') {
        if (c->descartando) {
          c->st.largas++;
          lineas_printf(CANAL_CONSOLA, "!! %s: linea de %u caracteres descartada (max %u)\n",
                        NOMBRES[i], (unsigned)c->largo_descartado, (unsigned)LINEAS_MAX);
          c->descartando = 0;
        } else if (c->largo > 0) {
          c->linea[c->largo] = '\0';
          c->st.lineas++;
          if (callback) callback((canal_t)i, c->linea, c->largo);
        }
        c->largo = 0;
        continue;
      }
      if (b == '\r') continue;
      if (b < 0x20 || b > 0x7E) { c->st.no_impr++; continue; }
      if (c->descartando) { c->largo_descartado++; continue; }
      if (c->largo >= LINEAS_MAX) {                 // se pasó del máximo: tirar toda la línea
        c->descartando = 1;
        c->largo_descartado = (uint16_t)(c->largo + 1);
        c->largo = 0;
        continue;
      }
      c->linea[c->largo++] = (char)b;
    }
  }
}

void lineas_printf(canal_t canal, const char *fmt, ...) {
  if (canal >= CANAL_N || canales[canal].huart == NULL) return;
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof buf - 1) n = sizeof buf - 1;

  canal_rx_t *c = &canales[canal];
  uint16_t libre = (uint16_t)(LINEAS_TX_RING - 1 - tx_ocupado(c));
  if (libre < n && canal == CANAL_ESP32) {          // el protocolo espera un poco antes de perder
    uint32_t t0 = HAL_GetTick();
    while (libre < n && (HAL_GetTick() - t0) < LINEAS_TX_ESPERA_MS) {
      tx_patear(c);
      libre = (uint16_t)(LINEAS_TX_RING - 1 - tx_ocupado(c));
    }
  }
  if (libre < n) { c->st.tx_perdidos++; return; }  // no cabe entero: no se manda nada

  uint16_t cab = c->tx_cabeza;
  for (int k = 0; k < n; k++) {
    c->tx[cab] = (uint8_t)buf[k];
    cab = (uint16_t)((cab + 1) % LINEAS_TX_RING);
  }
  __DMB();                                          // los bytes quedan escritos antes de publicarlos
  c->tx_cabeza = cab;                               // publicar después de copiar los bytes
  uint16_t ocup = tx_ocupado(c);
  if (ocup > c->st.tx_max) c->st.tx_max = ocup;
  tx_patear(c);
}

uint8_t lineas_tx_vacio(canal_t canal) {
  if (canal >= CANAL_N) return 1;
  return (uint8_t)(canales[canal].tx_cola == canales[canal].tx_cabeza && canales[canal].tx_en_vuelo == 0);
}

const lineas_stats_t *lineas_stats(canal_t canal) {
  return (canal < CANAL_N) ? &canales[canal].st : NULL;
}

const char *lineas_nombre(canal_t canal) {
  return (canal < CANAL_N) ? NOMBRES[canal] : "?";
}
