/*
  color.c — Iris Pick · B4.1 · Sensor de color TCS34725, no bloqueante. Ver color.h.
  Registros según la hoja de datos (los mismos de la librería de clase TCS34725.c); nombres con
  prefijo propio para no chocar con write8/read8/enable... de esa librería.
*/
#include "color.h"
#include "main.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c1;      // lo declara CubeMX en main.c

#define LOG(...) lineas_printf(CANAL_CONSOLA, __VA_ARGS__)

#define DIR          (0x29 << 1)
#define CMD          0x80            // bit de comando
#define CMD_AUTOINC  0xA0            // comando + auto-incremento (leer varios registros seguidos)
#define REG_ENABLE   0x00
#define REG_ATIME    0x01
#define REG_CONTROL  0x0F
#define REG_ID       0x12
#define REG_STATUS   0x13            // bit 0 = AVALID: se pone en 1 al terminar la 1.a integración y
                                     // NO se borra al leer los datos (por eso se mide por tiempo)
#define MARGEN_MS    12              // espera extra sobre la integración (arranque del ADC ~2,4 ms)
#define REG_CDATAL   0x14            // C, R, G, B: 8 bytes seguidos
#define EN_PON       0x01
#define EN_AEN       0x02
#define GANANCIA_4X  0x01

/* calibración del 8 nov 2026 (B4.1 pasa 20/20, tools/calibrar_color_b4.py): sensor boca abajo a ~1 cm, fondo negro mate. Si cambia el montaje, la luz o el tiempo de integración, recalibrar. */
static struct {
  uint16_t kr, kg, kb;     // multiplicadores en centésimas (100 = 1,00)
  uint8_t  mr, mg, mb;     // márgenes en puntos de porcentaje (parcial: 22, 8, 4)
  uint16_t cmin;           // canal C crudo mínimo para decir que hay un cubo delante
  uint16_t it_ms;          // tiempo de integración
  uint8_t  n;              // muestras por medida (además de la descartada)
} cal = {64, 133, 148, 14, 8, 7, 462, 240, 8};   // 8 x (240 + 12) ms ≈ 2 s por medida

static struct {
  uint8_t  presente, stream;
  uint32_t prox_sondeo, prox_reintento;
  uint8_t  errores_seguidos;   // errores de I2C seguidos (1–2 se toleran: se reintenta en 5 ms)
  uint32_t fallas_i2c, caidas; // contadores para '?': errores sueltos y veces que se dio por perdido
  uint8_t  integrando;     // 1 = hay una integración nueva en curso (arrancó en t_muestra)
  /* medida en curso */
  uint8_t  midiendo, listo, dueno, tomadas;
  uint32_t t_ini, sr, sg, sb, sc;
  char     clases[8];
  color_medida_t res;
  uint8_t  consola_espera;   // $RGB pendiente de imprimir
} s;

/* ------------------------------------------------------------------ I2C */
static int tcs_escribir(uint8_t reg, uint8_t v) {
  uint8_t b[2] = {(uint8_t)(CMD | reg), v};
  return HAL_I2C_Master_Transmit(&hi2c1, DIR, b, 2, 5) == HAL_OK ? 0 : -1;
}

static int tcs_leer(uint8_t cmd, uint8_t *dst, uint16_t n) {
  if (HAL_I2C_Master_Transmit(&hi2c1, DIR, &cmd, 1, 5) != HAL_OK) return -1;
  return HAL_I2C_Master_Receive(&hi2c1, DIR, dst, n, 5) == HAL_OK ? 0 : -1;
}

static uint8_t atime_de(uint16_t ms) {        // ATIME = 256 − ms / 2,4
  uint32_t ciclos = (ms * 10u + 12u) / 24u;
  if (ciclos < 1) ciclos = 1;
  if (ciclos > 256) ciclos = 256;
  return (uint8_t)(256u - ciclos);
}

static void tcs_configurar(void) {
  tcs_escribir(REG_ATIME, atime_de(cal.it_ms));
  tcs_escribir(REG_CONTROL, GANANCIA_4X);
}

static int tcs_detectar(void) {
  uint8_t id = 0;
  if (tcs_leer(CMD | REG_ID, &id, 1) != 0) return 0;
  if (id != 0x44 && id != 0x4D && id != 0x10) { LOG("!! TCS34725: ID inesperado 0x%02X\n", id); return 0; }
  tcs_configurar();
  tcs_escribir(REG_ENABLE, EN_PON);
  HAL_Delay(3);                               // único retardo: 2,4 ms de encendido, solo al detectarlo
  tcs_escribir(REG_ENABLE, EN_PON | EN_AEN);
  LOG("# TCS34725 listo (ID 0x%02X) integracion %u ms, ganancia 4x, %u muestras por medida (~%u ms)\n", id,
      cal.it_ms, cal.n, (unsigned)(cal.n * (cal.it_ms + MARGEN_MS)));
  return 1;
}

void color_iniciar(void) {
  memset(&s, 0, sizeof s);
  s.presente = (uint8_t)tcs_detectar();
  if (!s.presente) LOG("!! TCS34725 no responde en I2C1 (PB8 SCL, PB9 SDA). Reintento cada 2 s\n");
}

uint8_t color_presente(void) { return s.presente; }

const char *color_nombre(char c) {
  switch (c) { case 'R': return "ROJO"; case 'G': return "VERDE"; case 'B': return "AZUL";
               case 'N': return "SIN CUBO"; default: return "NO IDENTIFICADO"; }
}

/* ------------------------------------------------------------------ clasificación */
static char clasificar(uint16_t r, uint16_t g, uint16_t b, uint16_t c, uint8_t *pr, uint8_t *pg, uint8_t *pb) {
  uint32_t R = (uint32_t)r * cal.kr, G = (uint32_t)g * cal.kg, B = (uint32_t)b * cal.kb;
  uint32_t suma = R + G + B;
  if (suma == 0) { *pr = *pg = *pb = 0; return 'N'; }
  *pr = (uint8_t)(R * 100u / suma);
  *pg = (uint8_t)(G * 100u / suma);
  *pb = (uint8_t)(B * 100u / suma);
  if (c < cal.cmin) return 'N';
  int dr = *pr, dg = *pg, db = *pb;
  if (dr - dg >= cal.mr && dr - db >= cal.mr) return 'R';
  if (dg - dr >= cal.mg && dg - db >= cal.mg) return 'G';
  if (db - dr >= cal.mb && db - dg >= cal.mb) return 'B';
  return 'X';
}

/* ------------------------------------------------------------------ medida */
int color_medir(color_dueno_t quien) {
  if (!s.presente) return -1;
  if (s.midiendo || (s.listo && s.dueno != quien)) return -2;
  s.midiendo = 1;
  s.listo = 0;
  s.dueno = (uint8_t)quien;
  s.integrando = 0;          // la muestra en curso (si había stream) empezó antes: se arranca otra
  s.prox_sondeo = HAL_GetTick();   // y sin esperar
  s.tomadas = 0;
  s.sr = s.sg = s.sb = s.sc = 0;
  s.t_ini = HAL_GetTick();
  return 0;
}

uint8_t color_listo(color_dueno_t quien, color_medida_t *res) {
  if (!s.listo || s.dueno != quien) return 0;
  if (res) *res = s.res;
  s.listo = 0;
  return 1;
}

void color_cancelar(color_dueno_t quien) {
  if (s.dueno != quien) return;
  s.midiendo = 0;
  s.listo = 0;
}

static void terminar_medida(void) {
  uint8_t n = s.tomadas;
  color_medida_t *m = &s.res;
  m->r = (uint16_t)(s.sr / n); m->g = (uint16_t)(s.sg / n); m->b = (uint16_t)(s.sb / n); m->c = (uint16_t)(s.sc / n);
  m->color = clasificar(m->r, m->g, m->b, m->c, &m->pr, &m->pg, &m->pb);
  m->n = n;
  m->iguales = 0;
  for (uint8_t i = 0; i < n; i++) if (s.clases[i] == m->color) m->iguales++;
  if (m->iguales < n) m->color = 'X';                          // no todas iguales: inestable
  m->ms = HAL_GetTick() - s.t_ini;
  s.midiendo = 0;
  s.listo = 1;
}

/* Un error de I2C suelto (cable movido, ruido) se reintenta; 3 seguidos = sensor perdido. */
static uint8_t error_i2c(uint32_t ahora) {
  s.fallas_i2c++;
  if (++s.errores_seguidos < 3) { s.prox_sondeo = ahora + 5; return 0; }
  return 1;
}

static void falla_sensor(uint32_t ahora) {
  LOG("!! TCS34725 dejo de responder (3 errores de I2C seguidos)\n");
  s.caidas++;
  s.errores_seguidos = 0;
  s.presente = 0;
  s.prox_reintento = ahora + 2000;
  if (s.midiendo) {                                            // quien esperaba recibe 'X'
    memset(&s.res, 0, sizeof s.res);
    s.res.color = 'X';
    s.midiendo = 0;
    s.listo = 1;
  }
}

static void consola_tick(void) {
  color_medida_t m;
  if (!s.consola_espera || !color_listo(COLOR_DUENO_CONSOLA, &m)) return;
  s.consola_espera = 0;
  LOG("# RGB r=%u g=%u b=%u c=%u | %%R=%u %%G=%u %%B=%u -> %c %s (%u/%u muestras iguales, %lu ms)\n", m.r, m.g,
      m.b, m.c, m.pr, m.pg, m.pb, m.color, color_nombre(m.color), m.iguales, m.n, (unsigned long)m.ms);
}

void color_tick(uint32_t ahora) {
  if (!s.presente) {
    if ((int32_t)(ahora - s.prox_reintento) >= 0) {
      s.prox_reintento = ahora + 2000;
      HAL_I2C_DeInit(&hi2c1);                                  // reinicia el periférico: si el bus quedó
      HAL_I2C_Init(&hi2c1);                                    // "ocupado" tras un error, así se libera
      s.presente = (uint8_t)tcs_detectar();
    }
    consola_tick();
    return;
  }
  if (s.midiendo || s.stream) {
    if (!s.integrando) {
      /* Arranca una integración NUEVA: AEN a 0 y otra vez a 1 reinicia el ciclo del ADC. Así cada
         muestra es luz recogida DESPUÉS de pedirla (nada de lo que pasó mientras el brazo se movía). */
      if ((int32_t)(ahora - s.prox_sondeo) < 0) { consola_tick(); return; }   // esperando un reintento
      if (tcs_escribir(REG_ENABLE, EN_PON) != 0 || tcs_escribir(REG_ENABLE, EN_PON | EN_AEN) != 0) {
        if (error_i2c(ahora)) falla_sensor(ahora);
        consola_tick(); return;
      }
      s.errores_seguidos = 0;
      s.integrando = 1;
      s.prox_sondeo = ahora + cal.it_ms + MARGEN_MS;
    } else if ((int32_t)(ahora - s.prox_sondeo) >= 0) {
      uint8_t st = 0, d[8];
      if (tcs_leer(CMD | REG_STATUS, &st, 1) != 0) {
        if (error_i2c(ahora)) falla_sensor(ahora);
        consola_tick(); return;
      }
      if (!(st & 0x01)) s.prox_sondeo = ahora + 5;              // aún no: se pregunta en 5 ms
      else if (tcs_leer(CMD_AUTOINC | REG_CDATAL, d, 8) != 0) {
        if (error_i2c(ahora)) falla_sensor(ahora);
        consola_tick(); return;
      } else {
        s.errores_seguidos = 0;
        s.integrando = 0;                                       // la próxima vuelta arranca otra
        uint16_t c = (uint16_t)(d[0] | (d[1] << 8)), r = (uint16_t)(d[2] | (d[3] << 8));
        uint16_t g = (uint16_t)(d[4] | (d[5] << 8)), b = (uint16_t)(d[6] | (d[7] << 8));
        uint8_t pr, pg, pb;
        char cl = clasificar(r, g, b, c, &pr, &pg, &pb);
        if (s.stream) LOG("# RGBC %u %u %u %u | %u %u %u -> %c\n", r, g, b, c, pr, pg, pb, cl);
        if (s.midiendo) {
          s.sr += r; s.sg += g; s.sb += b; s.sc += c;
          s.clases[s.tomadas++] = cl;
          if (s.tomadas >= cal.n) terminar_medida();
        }
      }
    }
  }
  consola_tick();
}

/* ------------------------------------------------------------------ consola */
static void imprimir_cal(canal_t d) {
  lineas_printf(d, "# CAL COLOR kR=%u kG=%u kB=%u mR=%u mG=%u mB=%u cmin=%u | TIEMPO %u ms x %u muestras (~%u ms)\n",
                cal.kr, cal.kg, cal.kb, cal.mr, cal.mg, cal.mb, cal.cmin, cal.it_ms, cal.n,
                (unsigned)(cal.n * (cal.it_ms + MARGEN_MS)));
}

void color_imprimir(canal_t d) {
  lineas_printf(d, "# COLOR sensor=%s midiendo=%s stream=%s errores_i2c=%lu caidas=%lu\n", s.presente ? "OK" : "NO",
                s.midiendo ? "SI" : "NO", s.stream ? "SI" : "NO", (unsigned long)s.fallas_i2c, (unsigned long)s.caidas);
  imprimir_cal(d);
}

static int entero(const proto_linea_t *l, int i, int32_t *v) { return i < l->n && proto_entero(l->campo[i], v); }

int color_comando(canal_t origen, const proto_linea_t *l) {
  const char *cmd = l->campo[0];
  int es_rgb = !strcmp(cmd, "RGB"), es_color = !strcmp(cmd, "COLOR"), es_cal = !strcmp(cmd, "CAL"),
      es_calq = !strcmp(cmd, "CAL?");
  if (!(es_rgb || es_color || es_cal || es_calq)) return 0;
  if (origen != CANAL_CONSOLA) { LOG("!! %s por %s rechazado: solo por la consola\n", cmd, lineas_nombre(origen)); return 1; }

  int32_t v[8];
  if (es_calq) { imprimir_cal(CANAL_CONSOLA); return 1; }
  if (es_rgb) {
    int r = color_medir(COLOR_DUENO_CONSOLA);
    if (r == -1) LOG("!! RGB: el sensor no responde (revisa SCL=PB8, SDA=PB9, VIN, GND)\n");
    else if (r == -2) LOG("!! RGB: ya hay una medida en curso\n");
    else s.consola_espera = 1;                                 // el resultado lo imprime consola_tick
    return 1;
  }
  if (es_color) {
    if (l->n == 3 && !strcmp(l->campo[1], "STREAM") && entero(l, 2, &v[0]) && (v[0] == 0 || v[0] == 1)) {
      s.stream = (uint8_t)v[0];
      LOG("# COLOR stream %s\n", s.stream ? "activado" : "desactivado");
    } else LOG("!! uso: COLOR,STREAM,1 o COLOR,STREAM,0\n");
    return 1;
  }
  /* CAL */
  if (l->n == 9 && !strcmp(l->campo[1], "COLOR")) {
    for (int i = 0; i < 7; i++)
      if (!entero(l, 2 + i, &v[i]) || v[i] < 0 || v[i] > 60000) { LOG("!! CAL,COLOR: valor %d invalido\n", i + 1); return 1; }
    if (v[0] < 10 || v[1] < 10 || v[2] < 10 || v[0] > 1000 || v[1] > 1000 || v[2] > 1000 || v[3] > 90 || v[4] > 90 ||
        v[5] > 90) {
      LOG("!! CAL,COLOR: k entre 10 y 1000 (0,10 a 10,00) y margenes hasta 90\n");
      return 1;
    }
    cal.kr = (uint16_t)v[0]; cal.kg = (uint16_t)v[1]; cal.kb = (uint16_t)v[2];
    cal.mr = (uint8_t)v[3];  cal.mg = (uint8_t)v[4];  cal.mb = (uint8_t)v[5];
    cal.cmin = (uint16_t)v[6];
    imprimir_cal(CANAL_CONSOLA);
  } else if (l->n == 4 && !strcmp(l->campo[1], "TIEMPO")) {
    if (!entero(l, 2, &v[0]) || !entero(l, 3, &v[1]) || v[0] < 24 || v[0] > 614 || v[1] < 1 || v[1] > 8) {
      LOG("!! CAL,TIEMPO,ms,n: ms entre 24 y 614, n entre 1 y 8\n");
      return 1;
    }
    if (s.midiendo) { LOG("!! CAL,TIEMPO: espera a que termine la medida en curso\n"); return 1; }
    cal.it_ms = (uint16_t)v[0]; cal.n = (uint8_t)v[1];
    if (s.presente) tcs_configurar();
    imprimir_cal(CANAL_CONSOLA);
  } else {
    LOG("!! uso: CAL,COLOR,kR,kG,kB,mR,mG,mB,cmin · CAL,TIEMPO,ms,n · CAL?\n");
  }
  return 1;
}
