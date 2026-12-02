/*
  actuadores.c — Iris Pick · B3.1 + B3.3 · PWM e interpolador. Ver actuadores.h.
*/
#include "actuadores.h"
#include "main.h"
#include <string.h>

extern TIM_HandleTypeDef htim1;      // los declara CubeMX en main.c
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

#define LOG(...) lineas_printf(CANAL_CONSOLA, __VA_ARGS__)
#define US_POR_GRADO (2000.0f / 180.0f)

typedef struct { TIM_HandleTypeDef *htim; uint32_t canal; const char *pin; } salida_t;

/* índice 0–4 = J1–J5, 5 = bomba, 6 = válvula.
   La PCB final (pcb/kicad/iris_pick_emb.kicad_pcb) manda: los pines y canales de
   TIM3 no cambian, cambia qué eje va en cada uno (antes J1=PA6 CH1, J2=PA7 CH2, J3=PB0 CH3, J4=PB1 CH4).
   El texto del pin solo se imprime; lo comprueba tools/pcb_vs_firmware.py contra la PCB y el .ioc. */
static const salida_t SALIDA[7] = {
  {&htim3, TIM_CHANNEL_2, "PA7"},   // J1 base
  {&htim3, TIM_CHANNEL_3, "PB0"},   // J2 hombro
  {&htim3, TIM_CHANNEL_4, "PB1"},   // J3 codo
  {&htim3, TIM_CHANNEL_1, "PA6"},   // J4 pitch
  {&htim1, TIM_CHANNEL_1, "PA8"},   // J5 rotacion
  {&htim4, TIM_CHANNEL_1, "PB6"},   // bomba
  {&htim4, TIM_CHANNEL_2, "PB7"},   // valvula
};

/* Calibración (robótica, 7 nov 2026): 0° = 500 µs y 180° = 2500 µs en los 5 ejes.
   Límites por eje: topes mecánicos medidos en el brazo (B3.2, 9 nov 2026; logs/calibracion_B3.2.json). */
static act_cal_t cal[ACT_EJES] = {
  {"J1 base",   500, 2500, 500, 2500},
  {"J2 hombro", 500, 2500, 500, 2500},
  {"J3 codo",   500, 2500, 500, 1944},     // 0°–130°
  {"J4 pitch",  500, 2500, 500, 2444},     // 0°–175°
  {"J5 rot",    500, 2500, 500, 2500},
};

/* Pose vertical = HOME = reposo (medida en el brazo, 9 nov 2026): J1 90°, J2 90°, J3 0°, J4 90°, J5 90°.
   J3 vertical = 0° = 500 µs (antes 180° = 2500 µs: con 2500 el brazo se iba hacia abajo). */
static const uint16_t POSE_VERTICAL_US[ACT_EJES] = {1500, 1500, 500, 1500, 1500};

/* ------------------------------------------------------------------ interpolador */
static struct {
  float    act[ACT_EJES];          // pulso actual (µs, con decimales para la rampa)
  float    ini[ACT_EJES], obj[ACT_EJES];
  uint8_t  energizado[ACT_EJES];   // 0 = sin pulso (suelto)
  uint8_t  moviendo;
  uint32_t t_ini, dur_ms;
} m;

static void escribir(uint8_t i, uint16_t us) {
  __HAL_TIM_SET_COMPARE(SALIDA[i].htim, SALIDA[i].canal, us);
}

static uint16_t recortar(uint8_t i, float us, int *recortado) {
  if (us < cal[i].lim_min) { us = cal[i].lim_min; *recortado = 1; }
  if (us > cal[i].lim_max) { us = cal[i].lim_max; *recortado = 1; }
  return (uint16_t)(us + 0.5f);
}

static float ang_a_us(uint8_t i, int32_t ddeg) {
  return (float)cal[i].us_0 + ((float)cal[i].us_180 - (float)cal[i].us_0) * (float)ddeg / 1800.0f;
}

static uint8_t todos_energizados(void) {
  for (uint8_t i = 0; i < ACT_EJES; i++) if (!m.energizado[i]) return 0;
  return 1;
}

/* Arranca un movimiento hacia obj[] (µs). Los ejes con obj = 0 se dejan como están.
   vel_max en °/s; t_ms pedido (0 = lo más rápido permitido). Devuelve la duración real. */
static uint32_t mover(const float obj[ACT_EJES], uint32_t t_ms, uint32_t vel_max) {
  float delta_max = 0.0f;
  for (uint8_t i = 0; i < ACT_EJES; i++) {
    m.ini[i] = m.act[i];
    m.obj[i] = (obj[i] > 0.0f) ? obj[i] : m.act[i];
    float d = m.obj[i] - m.ini[i];
    if (d < 0) d = -d;
    if (d > delta_max) delta_max = d;
  }
  /* El perfil suave tiene una velocidad pico de 1,5 veces la media: el tiempo mínimo lo considera. */
  uint32_t t_min = (uint32_t)(1.5f * delta_max / ((float)vel_max * US_POR_GRADO) * 1000.0f);
  uint32_t dur = t_ms > t_min ? t_ms : t_min;
  if (dur < 20) dur = 20;
  if (t_ms > 0 && dur > t_ms)
    LOG("# aviso: %lu ms es muy rapido para %u grados/s; el movimiento dura %lu ms\n", (unsigned long)t_ms,
        (unsigned)vel_max, (unsigned long)dur);
  m.t_ini = HAL_GetTick();
  m.dur_ms = dur;
  m.moviendo = 1;
  return dur;
}

void act_tick(uint32_t ahora) {
  if (!m.moviendo) return;
  uint32_t t = ahora - m.t_ini;
  float u = (t >= m.dur_ms) ? 1.0f : (float)t / (float)m.dur_ms;
  float s = u * u * (3.0f - 2.0f * u);                       // perfil suave (smoothstep)
  for (uint8_t i = 0; i < ACT_EJES; i++) {
    if (!m.energizado[i]) continue;
    m.act[i] = m.ini[i] + (m.obj[i] - m.ini[i]) * s;
    escribir(i, (uint16_t)(m.act[i] + 0.5f));
  }
  if (u >= 1.0f) {
    m.moviendo = 0;
    LOG("# movimiento terminado (%lu ms)\n", (unsigned long)m.dur_ms);
  }
}

uint8_t act_moviendo(void) { return m.moviendo; }

/* ------------------------------------------------------------------ para la FSM real (B6, D2/D3) */
uint8_t act_todos_energizados(void) { return todos_energizados(); }
float   act_pos_us(uint8_t i)       { return (i < ACT_EJES) ? m.act[i] : 0.0f; }
float   act_ang_a_us(uint8_t i, int32_t ddeg) { return (i < ACT_EJES) ? ang_a_us(i, ddeg) : 0.0f; }
uint16_t act_vertical_us(uint8_t i) { return (i < ACT_EJES) ? POSE_VERTICAL_US[i] : 0; }
uint8_t act_bomba_encendida(void)   { return act_leer_us(6) > (ACT_US_VAC_OFF + ACT_US_VAC_ON) / 2; }
uint8_t act_valvula_abierta(void)   { return act_leer_us(7) > (ACT_US_VAC_OFF + ACT_US_VAC_ON) / 2; }

/* 1 = el ángulo (décimas) cae dentro de los topes medidos del eje (B3.2). Se redondea al µs, igual que
   recortar(): 1300 décimas en J3 = 1944,4 µs -> 1944 = su tope -> vale; 1301 -> 1946 -> no vale. */
uint8_t act_ang_en_limites(uint8_t i, int32_t ddeg) {
  if (i >= ACT_EJES || ddeg < 0 || ddeg > 1800) return 0;
  uint16_t us = (uint16_t)(ang_a_us(i, ddeg) + 0.5f);
  return us >= cal[i].lim_min && us <= cal[i].lim_max;
}

/* Mueve los 5 ejes juntos a obj[] (µs, ya revisados) a vel_max °/s. Devuelve la duración (ms). */
uint32_t act_mover_us(const float obj[ACT_EJES], uint32_t vel_max) {
  float o[ACT_EJES];
  int rec = 0;
  for (uint8_t i = 0; i < ACT_EJES; i++) o[i] = recortar(i, obj[i], &rec);
  if (rec) LOG("!! FSM: pose recortada a los limites (no deberia pasar: se revisan al recibir PICK/STEP)\n");
  return mover(o, 0, vel_max);
}

void act_detener(void) {
  if (m.moviendo) {
    m.moviendo = 0;
    LOG("# movimiento detenido en J1=%u J2=%u J3=%u J4=%u J5=%u\n", act_leer_us(1), act_leer_us(2),
        act_leer_us(3), act_leer_us(4), act_leer_us(5));
  }
}

/* ------------------------------------------------------------------ salidas */
void act_iniciar(void) {
  escribir(5, ACT_US_VAC_OFF);                 // 1) bomba y válvula en APAGADO antes de habilitarlas
  escribir(6, ACT_US_VAC_OFF);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
  memset(&m, 0, sizeof m);                     // 2) servos sin pulso: sueltos
  for (uint8_t i = 0; i < ACT_EJES; i++) escribir(i, 0);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);    // TIM1 es avanzado: la HAL habilita MOE
}

uint16_t act_leer_us(uint8_t canal) {
  if (canal < 1 || canal > 7) return 0;
  return (uint16_t)__HAL_TIM_GET_COMPARE(SALIDA[canal - 1].htim, SALIDA[canal - 1].canal);
}

void act_vac(uint8_t bomba, uint8_t valvula) {
  escribir(5, bomba ? ACT_US_VAC_ON : ACT_US_VAC_OFF);
  escribir(6, valvula ? ACT_US_VAC_ON : ACT_US_VAC_OFF);
}

static void soltar_eje(uint8_t i) {
  m.energizado[i] = 0;
  m.act[i] = 0.0f;
  escribir(i, 0);
}

void act_soltar_todo(void) {
  m.moviendo = 0;
  act_vac(0, 0);
  for (uint8_t i = 0; i < ACT_EJES; i++) soltar_eje(i);
}

/* 1 = energizó de golpe en la vertical (había ejes sueltos: no se sabe dónde están). 0 = ya estaban todos
   energizados y NO se movió nada: el camino a la vertical lo hace la FSM (fsm.c, cmd_home:
   sube, gira solo J1 a 90°, vertical); antes aquí se movían los 5 ejes juntos. */
int act_home(void) {
  if (!todos_energizados()) {
    m.moviendo = 0;
    for (uint8_t i = 0; i < ACT_EJES; i++) {
      m.act[i] = POSE_VERTICAL_US[i];
      m.energizado[i] = 1;
      escribir(i, POSE_VERTICAL_US[i]);
    }
    return 1;
  }
  return 0;
}

void act_imprimir_pines(canal_t destino) {
  lineas_printf(destino, "# pines (PCB v3): J1=%s J2=%s J3=%s J4=%s J5=%s BOMBA=%s VALVULA=%s\n", SALIDA[0].pin,
                SALIDA[1].pin, SALIDA[2].pin, SALIDA[3].pin, SALIDA[4].pin, SALIDA[5].pin, SALIDA[6].pin);
}

void act_imprimir(canal_t destino) {
  lineas_printf(destino, "# PWM J1=%u J2=%u J3=%u J4=%u J5=%u BOMBA=%u VALVULA=%u mov=%s (us; 0 = sin pulso)\n",
                act_leer_us(1), act_leer_us(2), act_leer_us(3), act_leer_us(4), act_leer_us(5),
                act_leer_us(6), act_leer_us(7), m.moviendo ? "SI" : "NO");
  act_imprimir_pines(destino);
}

/* ------------------------------------------------------------------ comandos */
static int entero(const proto_linea_t *l, int i, int32_t *v) {
  return i < l->n && proto_entero(l->campo[i], v);
}

static int eje_listo(int32_t eje, const char *cmd) {
  if (eje < 1 || eje > ACT_EJES) { LOG("!! %s: eje %ld no existe (1-5)\n", cmd, (long)eje); return 0; }
  if (!m.energizado[eje - 1]) {
    LOG("!! %s: %s esta suelto. Primero HOME (pose vertical, con el brazo sostenido en vertical)\n", cmd,
        cal[eje - 1].nombre);
    return 0;
  }
  return 1;
}

static void mover_un_eje(uint8_t i, float us_pedido, const char *como) {
  int rec = 0;
  float obj[ACT_EJES] = {0};
  obj[i] = recortar(i, us_pedido, &rec);
  uint32_t dur = mover(obj, 0, ACT_VEL_DIAG);
  LOG("# %s -> %u us (%s) en %lu ms%s\n", cal[i].nombre, (unsigned)obj[i], como, (unsigned long)dur,
      rec ? "  (RECORTADO a los limites)" : "");
}

int act_comando(canal_t origen, const proto_linea_t *l) {
  const char *cmd = l->campo[0];
  int es_p = !strcmp(cmd, "P"), es_j = !strcmp(cmd, "J"), es_vac = !strcmp(cmd, "VAC"),
      es_off = !strcmp(cmd, "OFF"), es_move = !strcmp(cmd, "MOVE");
  if (!(es_p || es_j || es_vac || es_off || es_move)) return 0;

  if (origen != CANAL_CONSOLA) {
    LOG("!! %s por %s rechazado: en esta etapa los comandos de movimiento solo se aceptan por la consola\n",
        cmd, lineas_nombre(origen));
    return 1;
  }

  int32_t a, b;
  if (es_off) {
    act_soltar_todo();
    LOG("# OFF: servos sin pulso, bomba y valvula apagadas\n");
  } else if (es_p) {
    if (l->n != 3 || !entero(l, 1, &a) || !entero(l, 2, &b)) { LOG("!! uso: P,eje,us (500-2500; 0 = soltar)\n"); return 1; }
    if (a < 1 || a > ACT_EJES) { LOG("!! P: eje %ld no existe (1-5)\n", (long)a); return 1; }
    if (b == 0) { soltar_eje((uint8_t)(a - 1)); LOG("# %s: sin pulso (suelto)\n", cal[a - 1].nombre); return 1; }
    if (b < ACT_US_MIN || b > ACT_US_MAX) { LOG("!! P: %ld us fuera de 500-2500 (0 = soltar)\n", (long)b); return 1; }
    if (!eje_listo(a, "P")) return 1;
    mover_un_eje((uint8_t)(a - 1), (float)b, "pulso");
  } else if (es_j) {
    if (l->n != 3 || !entero(l, 1, &a) || !entero(l, 2, &b)) { LOG("!! uso: J,eje,angulo (decimas, 0-1800)\n"); return 1; }
    if (b < 0 || b > 1800) { LOG("!! J: %ld fuera de 0-1800 decimas de grado\n", (long)b); return 1; }
    if (!eje_listo(a, "J")) return 1;
    mover_un_eje((uint8_t)(a - 1), ang_a_us((uint8_t)(a - 1), b), "angulo");
  } else if (es_move) {
    int32_t ang[ACT_EJES], t_ms;
    if (l->n != 7) { LOG("!! uso: MOVE,a1,a2,a3,a4,a5,t_ms (decimas de grado)\n"); return 1; }
    for (int i = 0; i < ACT_EJES; i++)
      if (!entero(l, 1 + i, &ang[i]) || ang[i] < 0 || ang[i] > 1800) { LOG("!! MOVE: angulo %d fuera de 0-1800\n", i + 1); return 1; }
    if (!entero(l, 6, &t_ms) || t_ms < 0 || t_ms > 60000) { LOG("!! MOVE: t_ms fuera de 0-60000\n"); return 1; }
    if (!todos_energizados()) { LOG("!! MOVE: hay ejes sueltos. Primero HOME\n"); return 1; }
    float obj[ACT_EJES];
    int rec = 0;
    for (int i = 0; i < ACT_EJES; i++) obj[i] = recortar((uint8_t)i, ang_a_us((uint8_t)i, ang[i]), &rec);
    uint32_t dur = mover(obj, (uint32_t)t_ms, ACT_VEL_MOVE);
    LOG("# MOVE -> %u %u %u %u %u us en %lu ms%s\n", (unsigned)obj[0], (unsigned)obj[1], (unsigned)obj[2],
        (unsigned)obj[3], (unsigned)obj[4], (unsigned long)dur, rec ? "  (RECORTADO a los limites)" : "");
  } else {
    if (l->n != 3 || !entero(l, 1, &a) || !entero(l, 2, &b) || a < 0 || a > 1 || b < 0 || b > 1) {
      LOG("!! uso: VAC,bomba,valvula (0 o 1 cada una)\n");
      return 1;
    }
    act_vac((uint8_t)a, (uint8_t)b);
    LOG("# bomba %s, valvula %s\n", a ? "ENCENDIDA" : "apagada", b ? "ABIERTA" : "cerrada");
  }
  return 1;
}
