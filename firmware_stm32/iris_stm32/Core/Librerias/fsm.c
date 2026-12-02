/*
  fsm.c — Iris Pick · B1.4 + B4.2 + B6 (D2–D5, 11 nov 2026) · Comandos del protocolo v2 y máquina de estados
  con la lógica de búsqueda v3. Ver fsm.h. Mensajes de la consola: '#' = información, '!!' = algo no se
  aceptó. Nunca llevan '$'.
*/
#include "fsm.h"
#include "actuadores.h"
#include "color.h"
#include "us.h"
#include "main.h"
#include <string.h>

#ifndef KEY_Pin                       // etiqueta "KEY" de PA0 en CubeMX
#define KEY_Pin       GPIO_PIN_0
#define KEY_GPIO_Port GPIOA
#endif

#define ANG_MIN 0                     // décimas de grado (igual que pc/protocolo.py)
#define ANG_MAX 1800
#define N_PICK  21                    // campos de $PICK contando el comando (B4.4: + TOL_MM)
#define N_STEP  18                    // campos de $STEP contando el comando
#define MAX_RELECTURAS 2              // B4.2: una lectura 'X' se repite hasta 2 veces
#define TOL_MM_MIN     5              // TOL_MM de cada casilla llega en $PICK (calibrada,
#define TOL_MM_MAX     300            //   tools/calibrar_b3_2.py us X); fuera de 5-300 -> ERR,RANGO
#define US_SEGUIDAS    2              // D4: medianas seguidas que deben coincidir
#define US_MAX_MEDIANAS 3             // D4: sin 2 seguidas en 3 medianas -> sin cubo
#define T_SUCCION_MS   400            // AGARRAR: bomba encendida antes de subir
#define T_VALVULA_MS   800            // SOLTAR: válvula abierta
#define T_ESPERA_SOLTAR_MS 2000       // tras soltar, quieto antes de subir (vacío residual)
#define TOL_POSE_US    15             // "misma postura" / "mismo J1" (15 µs ≈ 1,4°)
#define FSM_VEL        ACT_VEL_DIAG   // °/s de los movimientos de la FSM real (30°/s en las primeras pruebas)

typedef enum { E_IDLE, E_BUSCAR, E_AGARRAR, E_LLEVAR, E_SOLTAR, E_ESPERA } estado_t;
static const char *NOMBRE_ESTADO[] = {"IDLE", "BUSCAR", "AGARRAR", "LLEVAR", "SOLTAR", "ESPERA"};

/* Sub-pasos del paso (D4). Entre paréntesis el estado que ve la PC en $STAT. */
typedef enum {
  S_GIRAR,          // (BUSCAR) J1 a la casilla k: desde reposo solo J1; si no, desde transporte
  S_US,             // (BUSCAR) ultrasonido: ¿hay cubo?
  S_BAJAR_PICK,     // (BUSCAR) bajar a PICK(k)
  S_LEER,           // (BUSCAR) leer el color en PICK(k)
  S_SUBIR,          // (BUSCAR) color equivocado o sin cubo: subir a transporte con el mismo J1
  S_SUCCION,        // (AGARRAR) bomba ON en PICK(k), ~400 ms
  S_SUBIR_CUBO,     // (AGARRAR) subir a transporte con el cubo
  S_LLEVAR,         // (LLEVAR) girar J1 a la celda: PLACE_APP
  S_BAJAR_PLACE,    // (LLEVAR) bajar a PLACE
  S_SOLTAR,         // (SOLTAR) bomba OFF + válvula ~800 ms
  S_ESPERA_SOLTAR,  // (SOLTAR) válvula OFF, brazo quieto 2 s: se va el vacío residual
  S_SUBIR_VACIO,    // (SOLTAR) subir a PLACE_APP (transporte)
  S_REPOSO,         // (SOLTAR) solo en el último paso: a reposo = vertical con J1 a 90° (B6: camino seguro)
} sub_t;
static const char *NOMBRE_SUB[] = {"GIRAR", "US", "BAJAR_PICK", "LEER", "SUBIR", "SUCCION", "SUBIR_CUBO",
                                   "LLEVAR", "BAJAR_PLACE", "SOLTAR", "ESPERA_SOLTAR", "SUBIR_VACIO",
                                   "REPOSO"};

typedef enum { W_NO_CUBE, W_SENSOR_US, W_SENSOR_COLOR, W_COLOR } motivo_t;
static const char *NOMBRE_MOTIVO[] = {"NO_CUBE", "SENSOR,US", "SENSOR,COLOR", "COLOR"};

typedef struct {
  uint8_t ok;
  char    color;
  int32_t d_mm;
  int32_t tol_mm;                     // B4.4: hay cubo si la mediana = d_mm ± tol_mm
  int16_t pose[3][5];                 // SCAN (= transporte + J1 de la casilla), PICK_APP, PICK
} casilla_t;

static casilla_t casilla[3];
static char      contenido[3];        // lo que "hay" en cada casilla (simulado): R, G, B o '-'
static uint8_t   contenido_forzado;   // 1 = lo fijó $SIM,CASILLAS
static uint8_t   sim_color;           // 1 = el próximo paso no encontrará su color
static uint8_t   usar_sensor;         // B4.2: 0 = color simulado, 1 = sensor TCS34725 ($SIM,SENSOR)
static uint8_t   brazo_real;          // D2: 0 = fases por tiempo sin mover, 1 = mueve los servos ($SIM,BRAZO)
static uint8_t   falla_us, falla_color;   // D7: $SIM,FALLA,US|COLOR (una vez, solo sensores simulados)
static uint8_t   usar_us;             // US0 (27 nov): 1 = el ultrasonido decide si hay cubo; 0 = se salta ($SIM,US,0)
                                      //   y decide el sensor de color en PICK (N -> sube y WAIT,NO_CUBE)

static int32_t   ultimo_seq;
static uint32_t  prox_stat;

static struct {
  estado_t est;
  sub_t    sub;
  motivo_t motivo;
  uint8_t  vac;                       // 0 reposo, 1 succionando, 2 soltando
  int32_t  seq, idx, total, t_ms;
  char     pedido;
  char     celda[8];
  int16_t  place[2][5];               // PLACE_APP, PLACE
  uint8_t  asignada, k, fallos;
  char     leidos[3];                 // color leído en cada casilla ('?' = no se leyó)
  uint8_t  key_visto;                 // KEY presionado durante la verificación actual (simulación)
  uint8_t  relecturas;                // B4.2: lecturas 'X' repetidas en esta casilla
  uint8_t  us_n, us_bien, us_mal;     // D4: medianas tomadas, seguidas dentro y fuera de D_MM ± tol
  uint8_t  sin_cubo_al_subir;         // 1 = el color dijo N: al terminar de subir -> WAIT,NO_CUBE
  uint32_t fin_fase;                  // HAL_GetTick() en que termina la espera actual
} p;

/* D3: movimiento seguro = hasta 3 tramos; cada uno espera "movimiento terminado" antes del siguiente. */
static struct {
  float    seg[3][ACT_EJES];
  uint8_t  n, i, activo;
  uint8_t  real;                      // 1 = mueve los servos (FSM con brazo real, o $HOME de la consola)
  uint8_t  home;                      // B6: 1 = los tramos son de un $HOME de la consola (FSM en IDLE)
                                      // M2: también $MAN MOVE / $MAN HOME (movimiento en IDLE)
  const char *que;                    // M2: "HOME", "MAN MOVE" o "MAN HOME" (para los mensajes)
  uint32_t dur_sim, fin_sim;          // modo simulado: duración de cada tramo y fin del actual
} mov;
static float pose_sim[ACT_EJES];      // modo simulado: dónde "estaría" el brazo (µs)

/* M1 (17 nov): $MAN,SEQ,VAC,0,1 = soltar como la FSM; la válvula se cierra sola en fsm_tick (no bloquea). */
static struct {
  uint8_t  soltando;                  // 1 = válvula abierta por un $MAN de soltar
  uint32_t fin;                       // HAL_GetTick() en que se cierra la válvula
} man;

/* ------------------------------------------------------------------ utilidades */
#define LOG(...) lineas_printf(CANAL_CONSOLA, __VA_ARGS__)

static int es_color(const char *s) {
  return s && s[1] == '\0' && (s[0] == 'R' || s[0] == 'G' || s[0] == 'B');
}

static uint8_t vencido(uint32_t ahora, uint32_t t) { return (int32_t)(ahora - t) >= 0; }

static void enviar_ack(int32_t seq)                 { proto_enviar("ACK,%ld", (long)seq); }
static void enviar_err(int32_t seq, const char *c)  { proto_enviar("EVT,%ld,ERR,%s", (long)seq, c);
                                                      LOG("!! ERR %s (SEQ %ld)\n", c, (long)seq); }

/* Lee n ángulos desde campo[desde]. 0 = bien, 1 = no numérico (FMT), 2 = fuera de rango (RANGO).
   D2: además de 0–1800, cada ángulo debe caer dentro de los topes medidos de SU eje (B3.2). */
static int leer_angulos(const proto_linea_t *l, int desde, int n, int16_t *dest) {
  int fuera = 0;
  for (int i = 0; i < n; i++) {
    int32_t v;
    if (!proto_entero(l->campo[desde + i], &v)) return 1;
    if (v < ANG_MIN || v > ANG_MAX || !act_ang_en_limites((uint8_t)(i % 5), v)) {
      if (!fuera) LOG("!! J%d = %ld decimas fuera de los topes del eje\n", i % 5 + 1, (long)v);
      fuera = 1;
    }
    dest[i] = (int16_t)v;
  }
  return fuera ? 2 : 0;
}

static void contenido_segun_picks(void) {
  for (int i = 0; i < 3; i++) contenido[i] = casilla[i].ok ? casilla[i].color : '-';
}

static uint8_t vac_reportado(void) {  // D5: con el brazo real, lo que de verdad tienen bomba y válvula
  /* M1: en modo simulado, si no hay un paso simulado succionando/soltando, también se informa lo real
     (un $MAN o un $VAC enciende la bomba de verdad aunque la FSM esté en modo simulado). */
  if (!brazo_real && p.vac) return p.vac;
  return act_bomba_encendida() ? 1 : (act_valvula_abierta() ? 2 : 0);
}

static void salidas_vac(uint8_t bomba, uint8_t valvula) {
  if (brazo_real) act_vac(bomba, valvula);           // en modo simulado no se toca nada
}

/* ------------------------------------------------------------------ poses y movimiento seguro (D3) */
static void pose_us(const int16_t ang[5], float out[ACT_EJES]) {
  for (uint8_t i = 0; i < ACT_EJES; i++) out[i] = act_ang_a_us(i, ang[i]);
}

static void pose_actual(float out[ACT_EJES]) {
  for (uint8_t i = 0; i < ACT_EJES; i++) out[i] = brazo_real ? act_pos_us(i) : pose_sim[i];
}

static uint8_t igual(float a, float b) { float d = a - b; return (d < 0 ? -d : d) <= TOL_POSE_US; }

static uint8_t postura_igual(const float a[ACT_EJES], const float b[ACT_EJES]) {   // J2..J5
  for (uint8_t i = 1; i < ACT_EJES; i++) if (!igual(a[i], b[i])) return 0;
  return 1;
}

static void scan_us(uint8_t k, float out[ACT_EJES]) { pose_us(casilla[k - 1].pose[0], out); }

static uint8_t es_vertical(const float c[ACT_EJES]) {
  float v[ACT_EJES];
  for (uint8_t i = 0; i < ACT_EJES; i++) v[i] = act_vertical_us(i);
  return postura_igual(c, v);
}

static void agregar_tramo(const float o[ACT_EJES]) {
  memcpy(mov.seg[mov.n++], o, sizeof mov.seg[0]);
}

static void tramo(uint32_t ahora) {
  const float *o = mov.seg[mov.i];
  LOG("# MOV %u/%u J1=%u J2=%u J3=%u J4=%u J5=%u us%s%s\n", (unsigned)(mov.i + 1), (unsigned)mov.n,
      (unsigned)(o[0] + 0.5f), (unsigned)(o[1] + 0.5f), (unsigned)(o[2] + 0.5f), (unsigned)(o[3] + 0.5f),
      (unsigned)(o[4] + 0.5f), (mov.real ? act_bomba_encendida() : p.vac == 1) ? " CON CUBO" : "",
      mov.real ? "" : " (simulado)");
  if (mov.real) act_mover_us(o, FSM_VEL);
  else mov.fin_sim = ahora + mov.dur_sim;
}

/* J2..J5 de transporte para subir antes de girar J1: los de la casilla actual o, en IDLE,
   los de cualquier $PICK cargado (todas las SCAN comparten J2..J5). 0 = no hay ningún $PICK. */
static uint8_t transporte_us(float t[ACT_EJES]) {
  uint8_t k = (p.k >= 1 && p.k <= 3 && casilla[p.k - 1].ok) ? p.k : 0;
  for (uint8_t i = 0; k == 0 && i < 3; i++) if (casilla[i].ok) k = (uint8_t)(i + 1);
  if (k == 0) return 0;
  scan_us(k, t);
  return 1;
}

static uint8_t j2_j4_verticales(const float c[ACT_EJES]) {
  for (uint8_t i = 1; i <= 3; i++) if (!igual(c[i], act_vertical_us(i))) return 0;
  return 1;
}

/* mover_seguro(destino): si cambia J1 y el brazo está abajo, primero sube a transporte (J2..J5 de SCAN,
   J1 actual), luego gira SOLO J1 y por último baja al destino. J1 nunca se mueve junto con J2..J5.
   "Arriba" = transporte o vertical, con cualquier J1. porciento = duración total en modo simulado (fracción
   de T_MS). real = 1 mueve los servos aunque la FSM esté en modo simulado ($MAN MOVE).
   manual = 1 ($MAN MOVE): "subir" SIEMPRE es J2..J4 a la vertical (J2 90°, J3 0°, J4 90°; J1 y J5 quietos), la
   regla del $HOME sin $PICK, sin usar la postura de transporte de los $PICK guardados en RAM: el manual no
   depende de estado oculto. Si J1 no cambia, va directo en un solo tramo.
   En un paso de la FSM (manual = 0) no cambia nada: sube a transporte (SCAN de la casilla). */
static void mover_seguro_r(const float dest[ACT_EJES], uint32_t porciento, uint32_t ahora, uint8_t real,
                           uint8_t manual) {
  float cur[ACT_EJES], t[ACT_EJES];
  for (uint8_t i = 0; i < ACT_EJES; i++) cur[i] = real ? act_pos_us(i) : pose_sim[i];
  uint8_t hay_t = manual ? 0 : transporte_us(t);
  mov.n = 0;
  mov.i = 0;
  if (!igual(dest[0], cur[0])) {
    uint8_t esta_arriba = es_vertical(cur) || (hay_t ? postura_igual(cur, t) : j2_j4_verticales(cur));
    if (!esta_arriba) {                               // 1) subir con el mismo J1
      if (hay_t) for (uint8_t i = 1; i < ACT_EJES; i++) cur[i] = t[i];
      else       for (uint8_t i = 1; i <= 3; i++) cur[i] = act_vertical_us(i);
      agregar_tramo(cur);
    }
    cur[0] = dest[0];                                 // 2) girar solo J1
    agregar_tramo(cur);
  }
  if (mov.n == 0 || !postura_igual(cur, dest)) agregar_tramo(dest);   // 3) bajar / ajustar J2..J5
  mov.dur_sim = (uint32_t)p.t_ms * porciento / 100u / mov.n;
  mov.real = real;
  mov.home = manual;
  mov.activo = 1;
  tramo(ahora);
}

static void mover_seguro(const float dest[ACT_EJES], uint32_t porciento, uint32_t ahora) {
  mover_seguro_r(dest, porciento, ahora, brazo_real, 0);
}

/* B6: a la vertical (HOME = reposo: 1500 1500 500 1500 1500 µs) por el camino seguro, en hasta 3 tramos:
     1) si J1 tiene que girar y el brazo está abajo: subir con el mismo J1 a transporte (J2..J5 de SCAN); sin
        ningún $PICK cargado, subir solo J2..J4 a la vertical (J1 y J5 quietos);
     2) girar SOLO J1 a 90°;
     3) ir a la vertical.
   Cada tramo espera "movimiento terminado". real = 1 mueve los servos aunque la FSM esté en modo simulado.
   manual = 1 ($MAN HOME): "subir" es SIEMPRE J2..J4 a la vertical, aunque haya $PICK
   cargados (igual que $MAN MOVE: el manual no depende de estado oculto).
   DIFERENCIA $MAN HOME vs $HOME de la consola: el $HOME de la consola (y el reposo del último paso de la FSM)
   NO cambió: con $PICK cargados sube a la postura de transporte (J2..J5 de SCAN) antes de girar J1; $MAN HOME
   siempre sube con J2..J4 a la vertical. Además $MAN HOME exige los ejes energizados (si no -> NOHOME); el
   primer $HOME (energizar de golpe) solo existe por la consola. */
static void mover_a_vertical(uint8_t real, uint8_t es_home, uint32_t porciento, uint32_t ahora, uint8_t manual) {
  float cur[ACT_EJES], v[ACT_EJES], t[ACT_EJES];
  for (uint8_t i = 0; i < ACT_EJES; i++) {
    cur[i] = real ? act_pos_us(i) : pose_sim[i];
    v[i] = act_vertical_us(i);
  }
  uint8_t hay_t = manual ? 0 : transporte_us(t);
  mov.n = 0;
  mov.i = 0;
  if (!igual(cur[0], v[0])) {
    uint8_t esta_arriba = es_vertical(cur) || j2_j4_verticales(cur) || (hay_t && postura_igual(cur, t));
    if (!esta_arriba) {                               // 1) subir con el mismo J1
      if (hay_t) for (uint8_t i = 1; i < ACT_EJES; i++) cur[i] = t[i];
      else       for (uint8_t i = 1; i <= 3; i++) cur[i] = v[i];
      agregar_tramo(cur);
    }
    cur[0] = v[0];                                    // 2) girar solo J1 a 90°
    agregar_tramo(cur);
  }
  if (mov.n == 0 || !postura_igual(cur, v)) agregar_tramo(v);   // 3) a la vertical
  mov.dur_sim = (uint32_t)p.t_ms * porciento / 100u / mov.n;
  mov.real = real;
  mov.home = es_home;
  mov.activo = 1;
  tramo(ahora);
}

/* 1 = terminaron todos los tramos. */
static uint8_t mov_terminado(uint32_t ahora) {
  if (!mov.activo) return 1;
  if (mov.real ? act_moviendo() : !vencido(ahora, mov.fin_sim)) return 0;
  if (!mov.real) memcpy(pose_sim, mov.seg[mov.i], sizeof pose_sim);
  if (++mov.i < mov.n) { tramo(ahora); return 0; }
  mov.activo = 0;
  return 1;
}

static void detener_movimiento(void) {
  mov.activo = 0;
  mov.home = 0;                       // B6: STOP también corta un $HOME en curso
  act_detener();                      // B3.3: congela el movimiento en curso donde esté
}

static void esperar_ms(uint32_t ms_real, uint32_t porciento, uint32_t ahora) {
  p.fin_fase = ahora + (brazo_real ? ms_real : (uint32_t)p.t_ms * porciento / 100u);
}

/* ------------------------------------------------------------------ sensores del paso */
static void empezar_us(uint32_t ahora) {
  if (brazo_real) {
    if (us_medir_mm(US_DUENO_FSM) == -2) { us_cancelar(US_DUENO_CONSOLA); us_medir_mm(US_DUENO_FSM); }   // la FSM manda
  } else {
    p.fin_fase = ahora + (uint32_t)p.t_ms * 5u / 100u;
  }
}

static void ir_espera(motivo_t m) {
  p.est = E_ESPERA;
  p.motivo = m;
  if (m == W_NO_CUBE)
    proto_enviar("EVT,%ld,WAIT,NO_CUBE,%u", (long)p.seq, (unsigned)p.k);
  else if (m == W_SENSOR_US)
    proto_enviar("EVT,%ld,WAIT,SENSOR,US", (long)p.seq);
  else if (m == W_SENSOR_COLOR)
    proto_enviar("EVT,%ld,WAIT,SENSOR,COLOR", (long)p.seq);
  else
    proto_enviar("EVT,%ld,WAIT,COLOR,%c,%c,%c,%c", (long)p.seq, p.pedido, p.leidos[0], p.leidos[1], p.leidos[2]);
  LOG("# ESPERA %s (casilla %u, fallos %u): quieto hasta RETRY\n", NOMBRE_MOTIVO[m], (unsigned)p.k,
      (unsigned)p.fallos);
}

/* B4.2: empieza a leer el color de la casilla k (ya en PICK(k)). */
static void empezar_lectura(uint32_t ahora) {
  proto_enviar("EVT,%ld,LEYENDO,%u", (long)p.seq, (unsigned)p.k);
  if (usar_sensor) {
    int r = color_medir(COLOR_DUENO_FSM);
    if (r == -2) { color_cancelar(COLOR_DUENO_CONSOLA); r = color_medir(COLOR_DUENO_FSM); }  // la FSM manda
    if (r == -1) { LOG("!! casilla %u: el sensor de color no responde\n", (unsigned)p.k); ir_espera(W_SENSOR_COLOR); }
  } else if (falla_color) {
    falla_color = 0;
    LOG("# SIM: el sensor de color 'se cayo'\n");
    ir_espera(W_SENSOR_COLOR);
  } else {
    p.fin_fase = ahora + (uint32_t)p.t_ms * 15u / 100u;
  }
}

/* ------------------------------------------------------------------ sub-pasos (D4) */
static void ir(sub_t s, uint32_t ahora) {
  float d[ACT_EJES];
  p.sub = s;
  switch (s) {
    case S_GIRAR: {                                   // a) J1 a la casilla k
      float cur[ACT_EJES];
      pose_actual(cur);
      scan_us(p.k, d);
      if (es_vertical(cur)) { memcpy(d, cur, sizeof d); d[0] = act_ang_a_us(0, casilla[p.k - 1].pose[0][0]); }
      p.key_visto = 0;
      LOG("# verificando casilla %u (fallos %u)\n", (unsigned)p.k, (unsigned)p.fallos);
      mover_seguro(d, 15, ahora);
      break;
    }
    case S_US:                                        // b) ¿hay cubo?
      p.us_n = p.us_bien = p.us_mal = 0;
      if (!usar_us) {                                 // US0: sin ultrasonido se baja y el color decide
        LOG("# casilla %u: ultrasonido DESACTIVADO (SIM,US,0): se baja y decide el color\n", (unsigned)p.k);
        ir(S_BAJAR_PICK, ahora);
        break;
      }
      empezar_us(ahora);
      break;
    case S_BAJAR_PICK:                                // c) bajar a PICK(k)
      pose_us(casilla[p.k - 1].pose[2], d);
      mover_seguro(d, 10, ahora);
      break;
    case S_LEER:
      p.relecturas = 0;
      empezar_lectura(ahora);
      break;
    case S_SUBIR:                                     // e) subir a transporte con el mismo J1
    case S_SUBIR_CUBO:                                // d) ídem, con el cubo
      scan_us(p.k, d);
      mover_seguro(d, 10, ahora);
      break;
    case S_SUCCION:
      p.est = E_AGARRAR;
      p.vac = 1;
      proto_enviar("EVT,%ld,FASE,AGARRAR", (long)p.seq);
      salidas_vac(1, 0);
      esperar_ms(T_SUCCION_MS, 10, ahora);
      break;
    case S_LLEVAR:
      p.est = E_LLEVAR;
      proto_enviar("EVT,%ld,FASE,LLEVAR", (long)p.seq);
      pose_us(p.place[0], d);
      mover_seguro(d, 10, ahora);
      break;
    case S_BAJAR_PLACE:
      pose_us(p.place[1], d);
      mover_seguro(d, 10, ahora);
      break;
    case S_SOLTAR:
      p.est = E_SOLTAR;
      p.vac = 2;
      proto_enviar("EVT,%ld,FASE,SOLTAR", (long)p.seq);
      salidas_vac(0, 1);
      esperar_ms(T_VALVULA_MS, 10, ahora);
      break;
    case S_ESPERA_SOLTAR:                             // no mueve el brazo; sigue en E_SOLTAR
      salidas_vac(0, 0);
      p.vac = 0;
      LOG("# espera %u ms antes de subir (vacio residual)\n", (unsigned)T_ESPERA_SOLTAR_MS);
      p.fin_fase = ahora + T_ESPERA_SOLTAR_MS;        // 2 s reales también con el brazo simulado
      break;
    case S_SUBIR_VACIO:                               // la válvula ya quedó cerrada en S_ESPERA_SOLTAR
      pose_us(p.place[0], d);
      mover_seguro(d, 10, ahora);
      break;
    case S_REPOSO:                                    // B6: reposo = vertical (J1 90°) por el camino seguro
      LOG("# ultimo paso del trabajo: a reposo (sube, gira solo J1 a 90, vertical)\n");
      mover_a_vertical(brazo_real, 0, 15, ahora, 0);
      break;
  }
}

static void terminar_paso(void) {
  p.est = E_IDLE; p.vac = 0;                          // IDLE antes del DONE (recuperación de DONE perdido)
  proto_enviar("EVT,%ld,DONE,%u", (long)p.seq, (unsigned)p.k);
}

/* b) una mediana del ultrasonido: real (us.c) o simulada (contenido / KEY). 1 = ya hay resultado. */
static uint8_t mediana_us(uint32_t ahora, int16_t *mm) {
  if (brazo_real) {
    us_medida_t r;
    if (!us_listo(US_DUENO_FSM, &r)) return 0;
    LOG("# casilla %u: US %d %d %d %d %d -> %d\n", (unsigned)p.k, r.lectura[0], r.lectura[1], r.lectura[2],
        r.lectura[3], r.lectura[4], r.mediana_mm);
    *mm = r.mediana_mm;
    return 1;
  }
  if (!vencido(ahora, p.fin_fase)) return 0;
  int32_t d = casilla[p.k - 1].d_mm;
  if (falla_us) { falla_us = 0; *mm = US_SIN_PULSO; LOG("# SIM: el ultrasonido 'se cayo' (sin pulso)\n"); }
  else *mm = (int16_t)((p.key_visto || contenido[p.k - 1] == '-')                    // vacía = se ve el fondo
                       ? d + casilla[p.k - 1].tol_mm + 100 : d);
  return 1;
}

/* B4.2: devuelve el color leído, 0 si todavía no hay resultado o 'P' si el sensor se perdió. */
static char resultado_lectura(uint32_t ahora) {
  if (usar_sensor) {
    if (!color_presente()) return 'P';
    color_medida_t m;
    if (!color_listo(COLOR_DUENO_FSM, &m)) return 0;
    LOG("# casilla %u: r=%u g=%u b=%u c=%u %%R=%u %%G=%u %%B=%u (%u/%u iguales, %lu ms)\n", (unsigned)p.k, m.r, m.g,
        m.b, m.c, m.pr, m.pg, m.pb, m.iguales, m.n, (unsigned long)m.ms);
    return m.color;
  }
  if (!vencido(ahora, p.fin_fase)) return 0;
  char c = contenido[p.k - 1];
  return c == '-' ? 'N' : c;
}

/* ------------------------------------------------------------------ comandos sin SEQ */
static void cmd_stop(void) {
  /* congela el movimiento y cancela el paso, pero NO toca la bomba ni la válvula: si hay
     un cubo en la ventosa, sigue agarrado. $VAC,0,1 (consola) lo suelta a propósito. */
  LOG("# STOP en %s/%s -> IDLE. Bomba %s: el cubo NO se suelta ($VAC,0,1 en la consola lo suelta)\n",
      NOMBRE_ESTADO[p.est], NOMBRE_SUB[p.sub], vac_reportado() == 1 ? "ENCENDIDA" : "apagada");
  p.est = E_IDLE;
  color_cancelar(COLOR_DUENO_FSM);    // B4.2: abandona la lectura de color en curso
  us_cancelar(US_DUENO_FSM);
  detener_movimiento();
}

static void cmd_home(canal_t origen, uint32_t ahora) {
  if (p.est != E_IDLE) { LOG("!! HOME ignorado: ocupado en %s\n", NOMBRE_ESTADO[p.est]); return; }
  if (mov.activo) { LOG("!! HOME ignorado: ya hay un movimiento en curso (%s; STOP lo corta)\n", mov.que ? mov.que : "?"); return; }
  if (origen != CANAL_CONSOLA) {      // B3.3: el HOME (energizar de golpe) solo desde la consola
    LOG("!! HOME por %s rechazado: en esta etapa solo se acepta por la consola\n", lineas_nombre(origen));
    return;
  }
  if (act_home()) { LOG("# HOME: ejes energizados en la POSE VERTICAL (1500 1500 500 1500 1500 us)\n"); return; }
  /* con los ejes energizados, el mismo camino seguro que la FSM (antes: los 5 ejes juntos,
     y J1 giraba con el brazo abajo). La bomba y la válvula no se tocan: si hay un cubo, sigue agarrado. */
  LOG("# HOME: a la vertical por el camino seguro a %u grados/s (sube, gira solo J1 a 90, vertical)\n",
      (unsigned)FSM_VEL);
  mov.que = "HOME";
  mover_a_vertical(1, 1, 0, ahora, 0);   // consola: con $PICK sube a transporte
}

/* D2: respuesta a $SIM,BRAZO / $SIM,SENSOR para la PC: $CFG,QUE,valor_actual,OK  o  $CFG,QUE,valor_actual,ERR,motivo */
static void responder_cfg(const char *que, uint8_t valor, const char *err) {
  if (err) { proto_enviar("CFG,%s,%u,ERR,%s", que, (unsigned)valor, err); LOG("!! SIM,%s: %s\n", que, err); }
  else proto_enviar("CFG,%s,%u,OK", que, (unsigned)valor);
}

static int es_01(const proto_linea_t *l) { return l->n == 3 && (!strcmp(l->campo[2], "0") || !strcmp(l->campo[2], "1")); }

static void cmd_sim(const proto_linea_t *l) {
  const char *que = (l->n > 1) ? l->campo[1] : "";
  if (strcmp(que, "COLOR") == 0) {
    sim_color = 1;
    LOG("# SIM: el proximo paso no encontrara el color pedido\n");
  } else if (strcmp(que, "LIBRE") == 0) {
    contenido_forzado = 0;
    contenido_segun_picks();
    LOG("# SIM: casillas segun los PICK: %c %c %c\n", contenido[0], contenido[1], contenido[2]);
  } else if (strcmp(que, "CASILLAS") == 0 && l->n == 5) {
    for (int i = 0; i < 3; i++) {
      const char *c = l->campo[2 + i];
      if (!(es_color(c) || strcmp(c, "-") == 0)) { LOG("!! SIM,CASILLAS: use R, G, B o -\n"); return; }
    }
    for (int i = 0; i < 3; i++) contenido[i] = l->campo[2 + i][0];
    contenido_forzado = 1;
    LOG("# SIM: casillas = %c %c %c\n", contenido[0], contenido[1], contenido[2]);
  } else if (strcmp(que, "SENSOR") == 0 && es_01(l)) {
    uint8_t v = (uint8_t)(l->campo[2][0] - '0');
    if (p.est != E_IDLE || mov.activo) { responder_cfg("SENSOR", usar_sensor, "OCUPADO"); return; }
    if (v && !color_presente()) { responder_cfg("SENSOR", usar_sensor, "NOSENSOR"); return; }
    usar_sensor = v;
    LOG("# SIM: color de las casillas %s\n", usar_sensor ? "leido con el SENSOR TCS34725" : "simulado");
    responder_cfg("SENSOR", usar_sensor, NULL);
  } else if (strcmp(que, "BRAZO") == 0 && es_01(l)) {   // D2
    uint8_t v = (uint8_t)(l->campo[2][0] - '0');
    if (p.est != E_IDLE || mov.activo) { responder_cfg("BRAZO", brazo_real, "OCUPADO"); return; }
    if (v && !act_todos_energizados()) { responder_cfg("BRAZO", brazo_real, "NOHOME"); return; }
    if (!v && brazo_real) for (uint8_t i = 0; i < ACT_EJES; i++) pose_sim[i] = act_vertical_us(i);
    brazo_real = v;
    LOG("# SIM: brazo %s\n", brazo_real ? "REAL: la FSM MUEVE LOS SERVOS y usa el ultrasonido"
                                        : "simulado (fases por tiempo, no se mueve nada)");
    responder_cfg("BRAZO", brazo_real, NULL);
  } else if (strcmp(que, "US") == 0 && es_01(l)) {     // US0 (27 nov): HC-SR04 dañado -> se puede saltar
    uint8_t v = (uint8_t)(l->campo[2][0] - '0');
    if (p.est != E_IDLE || mov.activo) { responder_cfg("US", usar_us, "OCUPADO"); return; }
    usar_us = v;
    LOG("# SIM: ultrasonido %s\n", usar_us ? "ACTIVADO (decide si hay cubo)"
                                            : "DESACTIVADO: se baja a cada casilla y decide el color");
    responder_cfg("US", usar_us, NULL);
  } else if (strcmp(que, "FALLA") == 0 && l->n == 3 && !strcmp(l->campo[2], "US")) {
    falla_us = 1;
    LOG("# SIM: la proxima medida del ultrasonido simulado sale sin pulso\n");
  } else if (strcmp(que, "FALLA") == 0 && l->n == 3 && !strcmp(l->campo[2], "COLOR")) {
    falla_color = 1;
    LOG("# SIM: la proxima lectura de color simulada encuentra el sensor caido\n");
  } else {
    LOG("!! SIM: use SIM,COLOR / SIM,CASILLAS,x,y,z / SIM,LIBRE / SIM,SENSOR,0|1 / SIM,BRAZO,0|1 / SIM,US,0|1 / SIM,FALLA,US|COLOR\n");
  }
}

/* ------------------------------------------------------------------ comandos con SEQ */
static void cmd_pick(int32_t seq, const proto_linea_t *l) {
  casilla_t c;
  int32_t slot;
  if (l->n != N_PICK || l->demasiados) { enviar_err(seq, "FMT"); return; }
  if (!proto_entero(l->campo[2], &slot) || slot < 1 || slot > 3 || !es_color(l->campo[3]) ||
      !proto_entero(l->campo[4], &c.d_mm) || c.d_mm < 0 || !proto_entero(l->campo[5], &c.tol_mm)) {
    enviar_err(seq, "FMT");
    return;
  }
  int r = leer_angulos(l, 6, 15, &c.pose[0][0]);
  if (r == 1) { enviar_err(seq, "FMT");   return; }
  if (r == 2) { enviar_err(seq, "RANGO"); return; }
  if (c.tol_mm < TOL_MM_MIN || c.tol_mm > TOL_MM_MAX) {           // B4.4: tolerancia calibrada por casilla
    LOG("!! casilla %ld: TOL_MM %ld fuera de %d-%d\n", (long)slot, (long)c.tol_mm, TOL_MM_MIN, TOL_MM_MAX);
    enviar_err(seq, "RANGO");
    return;
  }
  if (p.est != E_IDLE) { enviar_err(seq, "OCUPADO"); return; }   // D2: no cambiar poses con un paso en marcha
  c.ok = 1;
  c.color = l->campo[3][0];
  casilla[slot - 1] = c;
  if (!contenido_forzado) contenido[slot - 1] = c.color;
  LOG("# casilla %ld = %c, D_MM %ld +- %ld mm\n", (long)slot, c.color, (long)c.d_mm, (long)c.tol_mm);
}

/* Revisa un $STEP sin cambiar nada. Devuelve NULL si se puede ejecutar o el código de error. */
static const char *revisar_step(const proto_linea_t *l, int32_t *idx, int32_t *total, int32_t *t_ms,
                                int16_t place[2][5]) {
  if (l->n != N_STEP || l->demasiados) return "FMT";
  if (!(casilla[0].ok && casilla[1].ok && casilla[2].ok)) return "NOPICK";
  if (p.est != E_IDLE) return "OCUPADO";
  if (brazo_real && !act_todos_energizados()) return "NOHOME";          // D2: alguien hizo $OFF
  if (mov.activo) return "OCUPADO";                                      // B6: un $HOME en curso
  if (man.soltando) return "OCUPADO";                                    // M1: soltando a mano (800 ms)
  if (brazo_real && act_bomba_encendida()) {                             // D5: quedó un cubo agarrado
    LOG("!! la bomba sigue encendida (cubo en la ventosa tras un STOP?): sueltelo con VAC,0,1\n");
    return "OCUPADO";
  }
  int32_t job;
  if (!proto_entero(l->campo[2], &job) || !proto_entero(l->campo[3], idx) || *idx < 0 ||
      !proto_entero(l->campo[4], total) || !es_color(l->campo[5]) || l->campo[6][0] == '\0' ||
      strlen(l->campo[6]) >= sizeof p.celda || !proto_entero(l->campo[7], t_ms) || *t_ms <= 0 ||
      *t_ms > 60000)
    return "FMT";
  int r = leer_angulos(l, 8, 10, &place[0][0]);
  if (r == 1) return "FMT";
  if (r == 2) return "RANGO";
  return NULL;
}

static void cmd_step(int32_t seq, const proto_linea_t *l, uint32_t ahora) {
  int32_t idx = 0, total = 0, t_ms = 0;
  int16_t place[2][5];
  const char *err = revisar_step(l, &idx, &total, &t_ms, place);
  if (err == NULL) {                                  // aceptar: deja IDLE ANTES del ACK
    memset(&p, 0, sizeof p);
    p.seq = seq; p.idx = idx; p.total = total; p.t_ms = t_ms;
    p.pedido = l->campo[5][0];
    strcpy(p.celda, l->campo[6]);
    memcpy(p.place, place, sizeof place);
    p.asignada = 1;
    for (int i = 0; i < 3; i++) if (casilla[i].color == p.pedido) { p.asignada = (uint8_t)(i + 1); break; }
    p.k = p.asignada;
    memset(p.leidos, '?', sizeof p.leidos);
    if (sim_color) {                                  // falla programada: el color pedido no está
      char otro = (p.pedido != 'G') ? 'G' : 'B';
      for (int i = 0; i < 3; i++) if (contenido[i] == p.pedido) contenido[i] = otro;
      sim_color = 0;
    }
    p.est = E_BUSCAR;
  }
  enviar_ack(seq);
  if (err) { enviar_err(seq, err); return; }
  LOG("# paso %ld/%ld: %c -> celda %s, T=%ld ms, casilla asignada %u, brazo %s\n", (long)(p.idx + 1),
      (long)p.total, p.pedido, p.celda, (long)p.t_ms, (unsigned)p.asignada, brazo_real ? "REAL" : "simulado");
  proto_enviar("EVT,%ld,FASE,BUSCAR", (long)seq);
  ir(S_GIRAR, ahora);
}

static void cmd_retry(uint32_t ahora) {
  if (p.est != E_ESPERA) { LOG("# RETRY ignorado: no estoy en ESPERA (%s)\n", NOMBRE_ESTADO[p.est]); return; }
  p.est = E_BUSCAR;
  p.key_visto = 0;
  switch (p.motivo) {
    case W_NO_CUBE:                                   // el operario puso un cubo en la casilla k: medir la MISMA k
      if (contenido[p.k - 1] == '-') contenido[p.k - 1] = p.pedido;
      LOG("# RETRY tras NO_CUBE: mido otra vez la casilla %u (fallos %u)\n", (unsigned)p.k, (unsigned)p.fallos);
      ir(S_US, ahora);
      break;
    case W_SENSOR_US:
      LOG("# RETRY tras SENSOR,US: mido otra vez la casilla %u\n", (unsigned)p.k);
      ir(S_US, ahora);
      break;
    case W_SENSOR_COLOR:
      LOG("# RETRY tras SENSOR,COLOR: leo otra vez la casilla %u\n", (unsigned)p.k);
      ir(S_LEER, ahora);
      break;
    case W_COLOR:                                     // el operario puso el color pedido en la asignada
      contenido[p.asignada - 1] = p.pedido;
      p.k = p.asignada;
      p.fallos = 0;
      memset(p.leidos, '?', sizeof p.leidos);
      LOG("# RETRY tras COLOR: vuelvo a la casilla asignada %u\n", (unsigned)p.k);
      ir(S_GIRAR, ahora);
      break;
  }
}

/* modo manual desde la interfaz (por la ESP32 o la consola), con SEQ y ACK como $PICK.
     $MAN,SEQ,VAC,1,0   agarrar: bomba ON, válvula cerrada            (= 'g' del calibrador)
     $MAN,SEQ,VAC,0,1   soltar como la FSM: bomba OFF + válvula ON T_VALVULA_MS + válvula OFF (= 's'); no bloquea
     $MAN,SEQ,VAC,0,0   todo apagado
   Errores ($EVT,SEQ,ERR,x): FMT (trama mal armada; VAC,1,1 tampoco vale) · OCUPADO (la FSM no está en IDLE, o
   ya está soltando y no es VAC,0,0). Los ACK se mandan antes, como en $PICK. La consola ($VAC) sigue igual. */
static void cmd_man(int32_t seq, const proto_linea_t *l, uint32_t ahora) {
  const char *que = (l->n > 2) ? l->campo[2] : "";
  if (strcmp(que, "VAC") == 0) {
    int32_t b, v;
    if (l->n != 5 || l->demasiados || !proto_entero(l->campo[3], &b) || !proto_entero(l->campo[4], &v) ||
        b < 0 || b > 1 || v < 0 || v > 1 || (b && v)) {
      enviar_err(seq, "FMT");
      return;
    }
    if (p.est != E_IDLE) { LOG("!! MAN VAC: trabajo en curso (%s)\n", NOMBRE_ESTADO[p.est]); enviar_err(seq, "OCUPADO"); return; }
    if (man.soltando && (b || v)) { LOG("!! MAN VAC: todavia soltando\n"); enviar_err(seq, "OCUPADO"); return; }
    man.soltando = 0;
    if (b) {
      act_vac(1, 0);
      LOG("# bomba ENCENDIDA, valvula cerrada (MAN agarrar)\n");
    } else if (v) {
      act_vac(0, 1);
      man.soltando = 1;
      man.fin = ahora + T_VALVULA_MS;
      LOG("# bomba apagada, valvula ABIERTA %u ms (MAN soltar)\n", (unsigned)T_VALVULA_MS);
    } else {
      act_vac(0, 0);
      LOG("# bomba apagada, valvula cerrada (MAN todo apagado)\n");
    }
    return;
  }
  /* movimiento manual por el camino seguro, a FSM_VEL, sin tocar la bomba ni la válvula.
       $MAN,SEQ,MOVE,j1,j2,j3,j4,j5   décimas de grado (0–1800 y dentro de los topes de cada eje, B3.2)
       $MAN,SEQ,HOME                  a la vertical por el mismo camino que el $HOME de la consola
     Errores: FMT · RANGO (no mueve nada) · OCUPADO (FSM fuera de IDLE o ya hay un movimiento) · NOHOME (ejes
     sueltos: el PRIMER $HOME, que energiza de golpe, sigue siendo solo por la consola). */
  int es_move = strcmp(que, "MOVE") == 0, es_home = strcmp(que, "HOME") == 0;
  if (es_move || es_home) {
    int16_t ang[5];
    if (l->demasiados || l->n != (es_move ? 8 : 3)) { enviar_err(seq, "FMT"); return; }
    if (es_move) {
      int r = leer_angulos(l, 3, 5, ang);
      if (r == 1) { enviar_err(seq, "FMT");   return; }
      if (r == 2) { enviar_err(seq, "RANGO"); return; }
    }
    if (p.est != E_IDLE || mov.activo) {
      LOG("!! MAN %s: ocupado (%s%s%s)\n", que, NOMBRE_ESTADO[p.est], mov.activo ? ", moviendo: " : "",
          mov.activo && mov.que ? mov.que : "");
      enviar_err(seq, "OCUPADO");
      return;
    }
    if (!act_todos_energizados()) {
      LOG("!! MAN %s: hay ejes sueltos. El primer HOME es solo por la consola\n", que);
      enviar_err(seq, "NOHOME");
      return;
    }
    if (es_move) {
      float d[ACT_EJES];
      pose_us(ang, d);
      LOG("# MAN MOVE a %d %d %d %d %d decimas por el camino seguro a %u grados/s (bomba sin cambios)\n", ang[0],
          ang[1], ang[2], ang[3], ang[4], (unsigned)FSM_VEL);
      mov.que = "MAN MOVE";
      mover_seguro_r(d, 0, ahora, 1, 1);
    } else {
      LOG("# MAN HOME: a la vertical por el camino seguro a %u grados/s (sube con J2..J4 a la vertical, gira solo J1 a 90, vertical)\n",
          (unsigned)FSM_VEL);
      mov.que = "MAN HOME";
      mover_a_vertical(1, 1, 0, ahora, 1);   // manual: siempre sube a la vertical
    }
    return;
  }
  LOG("!! MAN: use MAN,SEQ,VAC,b,v / MAN,SEQ,MOVE,j1,j2,j3,j4,j5 / MAN,SEQ,HOME\n");
  enviar_err(seq, "FMT");
}

/* M1: cierra la válvula del $MAN de soltar. Si mientras tanto la consola encendió la bomba, no se toca nada. */
static void man_tick(uint32_t ahora) {
  if (!man.soltando || !vencido(ahora, man.fin)) return;
  man.soltando = 0;
  if (act_bomba_encendida()) { LOG("# MAN soltar: la bomba se encendio mientras tanto; no cierro nada\n"); return; }
  act_vac(0, 0);
  LOG("# bomba apagada, valvula cerrada: cubo soltado (MAN soltar)\n");
}

static int es_movimiento_consola(const char *cmd) {
  return !strcmp(cmd, "P") || !strcmp(cmd, "J") || !strcmp(cmd, "MOVE") || !strcmp(cmd, "OFF");
}

void fsm_comando(canal_t origen, const proto_linea_t *l) {
  uint32_t ahora = HAL_GetTick();
  const char *cmd = l->campo[0];

  if (!l->tenia_cs) {
    if (origen != CANAL_CONSOLA) { LOG("!! %s: linea sin checksum ignorada\n", lineas_nombre(origen)); return; }
    static uint8_t avisado = 0;                       // se avisa una sola vez por arranque
    if (!avisado) { LOG("# (lineas sin checksum: se aceptan porque vienen de la consola)\n"); avisado = 1; }
  } else if (!l->cs_ok) {
    LOG("!! %s: CS malo en %s (llego %02X, calculado %02X): sin ACK\n", lineas_nombre(origen), cmd,
        l->cs_recibido, l->cs_calculado);
    return;
  }

  if (strcmp(cmd, "STOP") == 0) { cmd_stop(); return; }
  if (strcmp(cmd, "HOME") == 0) { cmd_home(origen, ahora); return; }
  if (strcmp(cmd, "SIM")  == 0) { cmd_sim(l); return; }
  int es_pick = strcmp(cmd, "PICK") == 0, es_step = strcmp(cmd, "STEP") == 0,
      es_retry = strcmp(cmd, "RETRY") == 0, es_man = strcmp(cmd, "MAN") == 0;
  if (!(es_pick || es_step || es_retry || es_man)) {
    if (((brazo_real && p.est != E_IDLE) || mov.home) && es_movimiento_consola(cmd)) {   // D2 / B6: HOME
      LOG("!! %s rechazado: %s%s (primero STOP)\n", cmd, mov.home && mov.que ? mov.que : "la maquina de estados",
          " esta moviendo el brazo");
      return;
    }
    if (act_comando(origen, l)) return;               // B3.1: $P, $J, $VAC, $OFF (solo consola)
    if (color_comando(origen, l)) return;             // B4.1: $RGB, $COLOR, $CAL (solo consola)
    if (us_comando(origen, l)) return;                // B4.3: $US (solo consola)
    LOG("!! comando %s no soportado todavia (sin ACK)\n", cmd);
    return;
  }

  int32_t seq;
  if (l->n < 2 || !proto_entero(l->campo[1], &seq) || seq <= 0) {
    LOG("!! %s con SEQ invalido: sin ACK\n", cmd);
    return;
  }
  if (seq == ultimo_seq) {
    LOG("# SEQ %ld repetido: ACK sin ejecutar\n", (long)seq);
    enviar_ack(seq);
    return;
  }
  ultimo_seq = seq;
  LOG("# <- %s SEQ %ld (%s)\n", cmd, (long)seq, lineas_nombre(origen));

  if (es_pick)       { enviar_ack(seq); cmd_pick(seq, l); }
  else if (es_step)  { cmd_step(seq, l, ahora); }      // el ACK lo manda cmd_step (después de dejar IDLE)
  else if (es_man)   { enviar_ack(seq); cmd_man(seq, l, ahora); }   // M1
  else               { enviar_ack(seq); cmd_retry(ahora); }
}

/* ------------------------------------------------------------------ máquina de estados */
void fsm_tick(uint32_t ahora) {
  if (p.est == E_BUSCAR && HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET)
    p.key_visto = 1;                                  // KEY presionado = casilla "vacía" (simulación)
  man_tick(ahora);                                    // M1: cierra la válvula del $MAN de soltar
  if (p.est == E_IDLE && mov.activo && mov.home) {   // B6: tramos de un $HOME de la consola; M2: o de un $MAN
    if (mov_terminado(ahora)) {
      mov.home = 0;
      LOG("# %s terminado%s\n", mov.que ? mov.que : "movimiento",
          (mov.que && strcmp(mov.que, "MAN MOVE") == 0) ? "" : ": pose vertical");
    }
    return;
  }
  if (p.est == E_IDLE || p.est == E_ESPERA) return;

  switch (p.sub) {
    case S_GIRAR:
      if (mov_terminado(ahora)) ir(S_US, ahora);
      break;

    case S_US: {                                      // b) 2 medianas seguidas = D_MM ± tol -> hay cubo
      int16_t mm;
      if (!mediana_us(ahora, &mm)) break;
      p.us_n++;
      if (mm == US_SIN_PULSO) { ir_espera(W_SENSOR_US); break; }   // B4.4: solo SIN PULSO = sensor caído;
                                                                  // LEJOS/CERCA = no coincide -> NO_CUBE
      int32_t dif = (int32_t)mm - casilla[p.k - 1].d_mm;
      int32_t tol = casilla[p.k - 1].tol_mm;             // B4.4: calibrada por casilla
      uint8_t coincide = mm >= 0 && dif <= tol && dif >= -tol;
      if (coincide) { p.us_bien++; p.us_mal = 0; } else { p.us_mal++; p.us_bien = 0; }
      LOG("# casilla %u: US %d mm (D_MM %ld +- %ld) -> %s\n", (unsigned)p.k, (int)mm,
          (long)casilla[p.k - 1].d_mm, (long)tol, coincide ? "cubo" : "no coincide");
      if (p.us_bien >= US_SEGUIDAS) ir(S_BAJAR_PICK, ahora);
      else if (p.us_mal >= US_SEGUIDAS || p.us_n >= US_MAX_MEDIANAS) ir_espera(W_NO_CUBE);   // quieto AHÍ
      else empezar_us(ahora);
      break;
    }

    case S_BAJAR_PICK:
      if (mov_terminado(ahora)) ir(S_LEER, ahora);
      break;

    case S_LEER: {                                    // c) color en PICK(k)
      char c = resultado_lectura(ahora);
      if (c == 0) break;                              // todavía midiendo
      if (c == 'P') {                                 // TCS perdido: espera en esta pose
        LOG("!! casilla %u: se perdio el sensor de color\n", (unsigned)p.k);
        color_cancelar(COLOR_DUENO_FSM);
        ir_espera(W_SENSOR_COLOR);
        break;
      }
      proto_enviar("EVT,%ld,LEIDO,%u,%c", (long)p.seq, (unsigned)p.k, c);
      LOG("# casilla %u: leido %c (%s)\n", (unsigned)p.k, c, color_nombre(c));
      if (c == 'X' && p.relecturas < MAX_RELECTURAS) {
        p.relecturas++;
        LOG("# casilla %u: color no identificado, relectura %u de %u\n", (unsigned)p.k, (unsigned)p.relecturas,
            (unsigned)MAX_RELECTURAS);
        empezar_lectura(ahora);
      } else if (c == p.pedido) {
        LOG("# casilla %u tiene %c: agarrar\n", (unsigned)p.k, c);
        ir(S_SUCCION, ahora);                         // d) en la misma pose PICK(k)
      } else if (c == 'N') {                          // el color no ve cubo: subir y esperar el cubo
        p.sin_cubo_al_subir = 1;
        ir(S_SUBIR, ahora);
      } else {                                        // e) otro color: subir, fallos++, siguiente
        p.leidos[p.k - 1] = c;
        p.fallos++;
        p.sin_cubo_al_subir = 0;
        LOG("# casilla %u tiene %c, no %c (fallos %u)\n", (unsigned)p.k, c, p.pedido, (unsigned)p.fallos);
        ir(S_SUBIR, ahora);
      }
      break;
    }

    case S_SUBIR:
      if (!mov_terminado(ahora)) break;
      if (p.sin_cubo_al_subir) { p.sin_cubo_al_subir = 0; ir_espera(W_NO_CUBE); }
      else if (p.fallos >= 3) ir_espera(W_COLOR);    // espera en TRANSPORTE
      else { p.k = (uint8_t)(p.k % 3 + 1); ir(S_GIRAR, ahora); }
      break;

    case S_SUCCION:
      if (vencido(ahora, p.fin_fase)) ir(S_SUBIR_CUBO, ahora);
      break;
    case S_SUBIR_CUBO:
      if (mov_terminado(ahora)) ir(S_LLEVAR, ahora);
      break;
    case S_LLEVAR:
      if (mov_terminado(ahora)) ir(S_BAJAR_PLACE, ahora);
      break;
    case S_BAJAR_PLACE:
      if (mov_terminado(ahora)) ir(S_SOLTAR, ahora);
      break;
    case S_SOLTAR:
      if (vencido(ahora, p.fin_fase)) ir(S_ESPERA_SOLTAR, ahora);
      break;
    case S_ESPERA_SOLTAR:
      if (vencido(ahora, p.fin_fase)) ir(S_SUBIR_VACIO, ahora);
      break;
    case S_SUBIR_VACIO:                               // queda en transporte
      if (!mov_terminado(ahora)) break;
      if (p.idx + 1 >= p.total) ir(S_REPOSO, ahora);  // reposo solo al terminar el trabajo
      else terminar_paso();
      break;
    case S_REPOSO:
      if (mov_terminado(ahora)) terminar_paso();
      break;
  }
}

void fsm_latido(uint32_t ahora) {
  if (!vencido(ahora, prox_stat)) return;
  prox_stat += 1000;                                  // 1 s exacto, sin acumular atraso
  if (vencido(ahora, prox_stat)) prox_stat = ahora + 1000;   // si se atrasó mucho, no ráfaga
  proto_enviar("STAT,%s,%ld,%u", NOMBRE_ESTADO[p.est], (long)ultimo_seq, (unsigned)vac_reportado());
}

void fsm_iniciar(uint32_t ahora) {
  memset(casilla, 0, sizeof casilla);
  memset(&p, 0, sizeof p);
  memset(&mov, 0, sizeof mov);
  memset(&man, 0, sizeof man);
  for (uint8_t i = 0; i < ACT_EJES; i++) pose_sim[i] = act_vertical_us(i);
  contenido_segun_picks();
  contenido_forzado = 0;
  sim_color = 0;
  usar_sensor = 0;
  brazo_real = 0;                                     // D2: siempre arranca SIN mover nada
  falla_us = falla_color = 0;
  usar_us = 1;                                        // US0: al reiniciar, el ultrasonido vuelve a decidir
  ultimo_seq = 0;
  prox_stat = ahora + 1000;
}

void fsm_imprimir_estado(canal_t destino) {
  lineas_printf(destino, "# FSM estado=%s/%s seq=%ld vac=%u casillas=%c%c%c picks=%u%u%u k=%u fallos=%u color=%s "
                "brazo=%s us=%s%s%s\n",
                NOMBRE_ESTADO[p.est], NOMBRE_SUB[p.sub], (long)ultimo_seq, (unsigned)vac_reportado(), contenido[0],
                contenido[1], contenido[2], casilla[0].ok, casilla[1].ok, casilla[2].ok, (unsigned)p.k,
                (unsigned)p.fallos, usar_sensor ? "SENSOR" : "SIMULADO", brazo_real ? "REAL" : "SIMULADO",
                !usar_us ? "DESACTIVADO" : brazo_real ? "REAL" : "SIMULADO", p.est == E_ESPERA ? " espera=" : "",
                p.est == E_ESPERA ? NOMBRE_MOTIVO[p.motivo] : "");
}
