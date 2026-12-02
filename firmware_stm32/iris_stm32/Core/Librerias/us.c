/*
  us.c — Iris Pick · B4.3 (D1) · Ultrasonido HC-SR04 no bloqueante. Ver us.h.
*/
#include "us.h"
#include "main.h"
#include <string.h>

#ifndef US_TRIG_Pin                   // etiquetas de CubeMX (PB12 US_TRIG, PB13 US_ECHO)
#define US_TRIG_Pin       GPIO_PIN_12
#define US_TRIG_GPIO_Port GPIOB
#define US_ECHO_Pin       GPIO_PIN_13
#define US_ECHO_GPIO_Port GPIOB
#endif

#define LOG(...) lineas_printf(CANAL_CONSOLA, __VA_ARGS__)

#define US_TIMEOUT_MS 30              // 30 ms sin bajada: subió -> LEJOS (>5 m); no subió -> SIN PULSO
#define US_PERIODO_MS 60              // entre disparos
#define US_MM_MIN     20
#define US_MM_MAX     2000
#define US_MIN_VALIDAS 3

/* lo escribe la interrupción */
static volatile uint32_t t_subida, t_bajada;
static volatile uint8_t  flanco;      // 0 = nada, 1 = subió, 2 = subió y bajó

static struct {
  uint8_t  midiendo, listo, dueno, n, esperando_eco;
  uint32_t t_disparo;
  us_medida_t res;
  /* contadores para '?' */
  uint32_t medidas, lecturas, sin_pulso, lejos, cerca;
  int16_t  ultima;
} s;

static uint32_t ciclos_por_us(void) {
  uint32_t c = SystemCoreClock / 1000000u;
  return c ? c : 1u;
}

void us_isr_echo(void) {
  uint32_t c = DWT->CYCCNT;
  if (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_SET) {
    t_subida = c;
    flanco = 1;
  } else if (flanco == 1) {
    t_bajada = c;
    flanco = 2;
  }
}

void EXTI15_10_IRQHandler(void) {
  if (__HAL_GPIO_EXTI_GET_IT(US_ECHO_Pin) != 0u) {
    __HAL_GPIO_EXTI_CLEAR_IT(US_ECHO_Pin);
    us_isr_echo();
  }
}

void us_iniciar(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;      // contador de ciclos (funciona sin depurador)
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
  GPIO_InitTypeDef g = {0};
  g.Pin = US_ECHO_Pin;
  g.Mode = GPIO_MODE_IT_RISING_FALLING;                // ECHO con interrupción en los dos flancos
  g.Pull = GPIO_PULLDOWN;                              // sin sensor: queda en 0 -> "sin pulso"
  HAL_GPIO_Init(US_ECHO_GPIO_Port, &g);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  memset(&s, 0, sizeof s);
  s.ultima = US_SIN_PULSO;
}

static void disparar(uint32_t ahora) {
  flanco = 0;
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_SET);
  uint32_t t0 = DWT->CYCCNT, espera = 10u * ciclos_por_us();
  while ((uint32_t)(DWT->CYCCNT - t0) < espera) { }    // pulso de 10 µs
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
  s.t_disparo = ahora;
  s.esperando_eco = 1;
}

static void anotar(int16_t v) {
  s.res.lectura[s.n++] = v;
  s.lecturas++;
  if (v == US_SIN_PULSO)  { s.res.sin_pulso++; s.sin_pulso++; }
  else if (v == US_LEJOS) { s.res.lejos++; s.lejos++; }
  else if (v == US_CERCA) { s.res.cerca++; s.cerca++; }
  else s.res.validas++;
}

static void terminar(void) {
  int16_t v[US_LECTURAS];
  uint8_t n = 0;
  for (uint8_t i = 0; i < US_LECTURAS; i++)
    if (s.res.lectura[i] >= 0) v[n++] = s.res.lectura[i];
  for (uint8_t i = 1; i < n; i++)                      // ordenar (inserción; son 5)
    for (uint8_t j = i; j > 0 && v[j - 1] > v[j]; j--) { int16_t t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
  if (n >= US_MIN_VALIDAS) s.res.mediana_mm = v[n / 2];
  else if (2u * s.res.sin_pulso > US_LECTURAS) s.res.mediana_mm = US_SIN_PULSO;   // mayoría sin pulso: FALLA
  else s.res.mediana_mm = (s.res.cerca > s.res.lejos) ? US_CERCA : US_LEJOS;      // válida: sin cubo
  s.ultima = s.res.mediana_mm;
  s.medidas++;
  s.midiendo = 0;
  s.listo = 1;
  if (s.dueno == US_DUENO_CONSOLA) {
    lineas_printf(CANAL_CONSOLA, "# US lecturas:");
    for (uint8_t i = 0; i < US_LECTURAS; i++) {
      int16_t x = s.res.lectura[i];
      if (x == US_SIN_PULSO) lineas_printf(CANAL_CONSOLA, " sin_pulso");
      else if (x == US_LEJOS) lineas_printf(CANAL_CONSOLA, " lejos");
      else if (x == US_CERCA) lineas_printf(CANAL_CONSOLA, " cerca");
      else lineas_printf(CANAL_CONSOLA, " %d", (int)x);
    }
    if (s.res.mediana_mm >= 0)
      lineas_printf(CANAL_CONSOLA, " | mediana %d mm (%u validas)\n", (int)s.res.mediana_mm, (unsigned)s.res.validas);
    else if (s.res.mediana_mm == US_SIN_PULSO)
      lineas_printf(CANAL_CONSOLA, " | sin pulso: sensor caido, revisa TRIG=PB12, ECHO=PB13 (divisor), 5 V y GND "
                    "(%u de %u sin pulso)\n", (unsigned)s.res.sin_pulso, (unsigned)US_LECTURAS);
    else
      lineas_printf(CANAL_CONSOLA, " | %s (%u lejos, %u cerca, %u sin_pulso)\n",
                    s.res.mediana_mm == US_LEJOS ? "lejos: nada en 20-2000 mm = sin cubo" : "cerca: algo a < 20 mm",
                    (unsigned)s.res.lejos, (unsigned)s.res.cerca, (unsigned)s.res.sin_pulso);
    s.listo = 0;                                         // la consola no lo recoge con us_listo()
  }
}

void us_tick(uint32_t ahora) {
  if (!s.midiendo) return;
  if (s.esperando_eco) {
    if (flanco == 2) {
      uint32_t us = (t_bajada - t_subida) / ciclos_por_us();
      uint32_t mm = us * 343u / 2000u;
      anotar(mm > US_MM_MAX ? US_LEJOS : (mm < US_MM_MIN ? US_CERCA : (int16_t)mm));
      s.esperando_eco = 0;
    } else if ((uint32_t)(ahora - s.t_disparo) >= US_TIMEOUT_MS) {
      anotar(flanco == 1 ? US_LEJOS : US_SIN_PULSO);    // subió y no bajó = pulso largo; no subió = falla
      s.esperando_eco = 0;
    } else {
      return;
    }
    if (s.n >= US_LECTURAS) { terminar(); return; }
  }
  if ((uint32_t)(ahora - s.t_disparo) >= US_PERIODO_MS) disparar(ahora);
}

int us_medir_mm(us_dueno_t quien) {
  if (s.midiendo) {
    if (s.dueno == (uint8_t)quien) return 0;           // ya está midiendo para él
    return -2;
  }
  memset(&s.res, 0, sizeof s.res);
  s.n = 0;
  s.dueno = (uint8_t)quien;
  s.listo = 0;
  s.midiendo = 1;
  s.esperando_eco = 0;
  s.t_disparo = HAL_GetTick() - US_PERIODO_MS;         // dispara en el próximo us_tick
  return 0;
}

uint8_t us_listo(us_dueno_t quien, us_medida_t *res) {
  if (!s.listo || s.dueno != (uint8_t)quien) return 0;
  s.listo = 0;
  if (res) *res = s.res;
  return 1;
}

void us_cancelar(us_dueno_t quien) {
  if (s.dueno != (uint8_t)quien) return;
  s.midiendo = 0;
  s.listo = 0;
  s.esperando_eco = 0;
}

int us_comando(canal_t origen, const proto_linea_t *l) {
  if (strcmp(l->campo[0], "US") != 0) return 0;
  if (origen != CANAL_CONSOLA) { LOG("!! US por %s rechazado: solo por la consola\n", lineas_nombre(origen)); return 1; }
  if (us_medir_mm(US_DUENO_CONSOLA) == -2) LOG("!! US: ocupado (la maquina de estados esta midiendo)\n");
  else LOG("# US: midiendo 5 lecturas (~0,3 s)...\n");
  return 1;
}

void us_imprimir(canal_t d) {
  lineas_printf(d, "# US medidas=%lu lecturas=%lu sin_pulso=%lu lejos=%lu cerca=%lu ultima=",
                (unsigned long)s.medidas, (unsigned long)s.lecturas, (unsigned long)s.sin_pulso,
                (unsigned long)s.lejos, (unsigned long)s.cerca);
  if (s.ultima >= 0) lineas_printf(d, "%d mm", (int)s.ultima);
  else lineas_printf(d, "%s", s.ultima == US_SIN_PULSO ? "sin pulso" : (s.ultima == US_LEJOS ? "lejos" : "cerca"));
  lineas_printf(d, " midiendo=%s\n", s.midiendo ? "SI" : "NO");
}
