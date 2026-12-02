/*
  fsm.h — Iris Pick · B1.4 + B4.2 + B6 (D2–D5, 11 nov 2026) · Comandos del protocolo v2 y máquina de estados
  con la LÓGICA DE BÚSQUEDA v3 (memoria, sección 5)
  ---------------------------------------------------------------------------------------------------------
  Comandos (memoria, sección 4):
    $PICK,SEQ,...  $STEP,SEQ,...  $RETRY,SEQ   -> ACK (y ERR si no se puede ejecutar)
    $HOME   $STOP                               -> sin SEQ, sin ACK
  Reglas de SEQ: repetido -> ACK sin ejecutar. Al aceptar un $STEP el estado deja de ser IDLE
  ANTES de enviar el ACK. Al arrancar, SEQ = 0 (la PC detecta el reinicio).

  MODO DEL BRAZO (D2) — $SIM,BRAZO,0|1 (por la consola o por la ESP32; responde $CFG, ver abajo):
    0 (por defecto, siempre al arrancar): fases por tiempo proporcional a T_MS, NO se mueve nada; el
      ultrasonido es simulado (contenido de las casillas / KEY).
    1: la FSM MUEVE LOS SERVOS (30°/s) y usa el ultrasonido real. Solo se acepta con los 5 ejes
      energizados ($HOME hecho en la consola) y en IDLE; si no -> $CFG,BRAZO,0,ERR,NOHOME|OCUPADO.
    El color se elige aparte: $SIM,SENSOR,0|1 (simulado / TCS34725) -> $CFG,SENSOR,v,OK|ERR,NOSENSOR|OCUPADO.
    $SIM,US,0|1 -> $CFG,US,v,OK|ERR,OCUPADO. 1 (por defecto, siempre al arrancar): el
      ultrasonido decide si hay cubo. 0: se salta la medida; la FSM baja a PICK(k) en cada casilla y decide el
      color (N -> sube y WAIT,NO_CUBE). Para el HC-SR04 dañado; la interfaz lo envía al conectar y en cada trabajo.
  Respuesta $CFG,QUE,valor_actual,OK  o  $CFG,QUE,valor_actual,ERR,motivo.
  Con el brazo real, $P/$J/$MOVE/$OFF de la consola se rechazan mientras hay un paso en marcha.

  Ángulos (D2): cada ángulo de $PICK/$STEP debe estar en 0–1800 Y dentro de los topes medidos de su eje
  (B3.2; J3 0–1300, J4 0–1750 décimas) -> si no, ERR,RANGO. $STEP con el brazo real y ejes sueltos -> ERR,NOHOME;
  con la bomba encendida (cubo agarrado tras un STOP) -> ERR,OCUPADO.

  PASO (D4). Poses que manda la PC: SCAN(k) = transporte con el J1 de la casilla, PICK_APP = PICK(k).
    VERIFICAR(k):
      a) girar J1 a la casilla k: desde reposo solo J1 (la postura no cambia); si no, a SCAN(k) (transporte).
      b) ultrasonido: hay cubo si 2 medianas seguidas = D_MM(k) ± TOL_MM(k) (máximo 3 medianas).
         $PICK,SEQ,SLOT,COLOR,D_MM,TOL_MM,<15 ángulos>: TOL_MM calibrada por casilla
         (tools/calibrar_b3_2.py, comando us X), 5–300 mm; si no -> ERR,RANGO. Antes era ±30 mm fijo.
         Sin cubo   -> $EVT,SEQ,WAIT,NO_CUBE,k y quieto AHÍ. $RETRY mide la misma k (conserva fallos).
         [B4.4] "lejos" (eco largo: nada delante) es SIN CUBO -> WAIT,NO_CUBE,k como cualquier otra fuera de ventana.
         Sin pulso (mayoría de lecturas sin ECHO: sensor caído) -> $EVT,SEQ,WAIT,SENSOR,US y quieto AHÍ. $RETRY mide otra vez.
      c) bajar a PICK(k) y leer el color ($EVT LEYENDO / LEIDO; X se relee hasta 2 veces).
         TCS perdido -> $EVT,SEQ,WAIT,SENSOR,COLOR en PICK(k). $RETRY lee otra vez.
      d) coincide -> AGARRAR: bomba ON en PICK(k), ~400 ms, subir a transporte (mismo J1) · LLEVAR: girar J1
         a PLACE_APP (transporte + J1 de la celda) y bajar a PLACE · SOLTAR: bomba OFF + válvula ~800 ms,
         válvula OFF, subir a PLACE_APP -> $EVT DONE. Queda en transporte.
      e) otro color -> subir a transporte, fallos++, siguiente casilla. Con 3 fallos -> WAIT,COLOR en
         TRANSPORTE; $RETRY -> casilla asignada con fallos = 0. (Color N = sin cubo: sube y WAIT,NO_CUBE,k.)
    Reposo solo al terminar el último paso (IDX+1 = TOTAL) o con $HOME. Reposo = vertical
    con J1 a 90° (antes: vertical con el mismo J1), por el camino seguro de abajo.
    Ningún tiempo de espera cancela el trabajo: solo $STOP.

  MOVIMIENTO SEGURO (D3): mover_seguro(destino). Si cambia J1 y el brazo está abajo, primero sube a
  transporte (J2..J5 de SCAN, J1 actual), luego gira SOLO J1 y luego baja al destino. Reposo (vertical,
  cualquier J1) y transporte cuentan como "arriba". J1 NUNCA se mueve en el mismo tramo que J2..J5.
  Cada tramo espera "movimiento terminado". La consola registra cada tramo: "# MOV i/n J1=.. J5=.. us [CON CUBO]".
  $HOME y reposo (B6, 11 nov): mover_a_vertical(). Si J1 tiene que girar y el brazo está abajo: 1) sube a
  transporte (J2..J5 de SCAN, J1 actual; sin ningún $PICK cargado, solo J2..J4 a la vertical, J1 y J5 quietos),
  2) gira SOLO J1 a 90°, 3) va a la vertical. El $HOME de la consola con los ejes ya energizados usa este camino
  aunque la FSM esté en modo simulado (antes movía los 5 ejes juntos); no toca la bomba. Mientras dura: $STEP y
  $SIM,BRAZO|SENSOR -> OCUPADO, $J/$P/$MOVE/$OFF rechazados; $STOP lo corta. Termina con "# HOME terminado".

  $STOP (D5) congela el movimiento y cancela el paso (-> IDLE), pero NO toca la bomba ni
  la válvula: un cubo agarrado sigue agarrado. Para soltarlo a propósito: $VAC,0,1 en la consola (y luego
  $VAC,0,0). $STAT informa el estado real de la bomba (VAC 1 = sigue succionando).

  MODO MANUAL (M1) $MAN,SEQ,VAC,b,v -> ACK
  (por la ESP32 con checksum obligatorio; también por la consola). VAC,1,0 agarrar · VAC,0,1 soltar como la FSM
  (bomba OFF + válvula 800 ms + válvula OFF, sin bloquear) · VAC,0,0 todo apagado. Errores $EVT,SEQ,ERR,FMT
  (trama mal armada, VAC,1,1) y $EVT,SEQ,ERR,OCUPADO (FSM fuera de IDLE). Funciona aunque la FSM esté en modo
  simulado (toca la bomba real, igual que $VAC). $STAT informa el estado real de la bomba si no hay paso simulado.
  $MAN,SEQ,MOVE,j1,j2,j3,j4,j5 (décimas, 0–1800 y topes de cada eje) -> mover_seguro a FSM_VEL
  (si cambia J1: sube, gira solo J1, baja; en el manual "sube" = SIEMPRE J2..J4 a la vertical, sin usar el
  transporte de los $PICK guardados; si J1 no cambia, un solo tramo directo). $MAN,SEQ,HOME -> a la vertical
  por el camino seguro, pero subiendo SIEMPRE con J2..J4 a la vertical (el $HOME de la consola, sin cambios, con
  $PICK cargados sube a transporte). Mueven los servos aunque la FSM esté en modo simulado; no tocan la bomba
  ni la válvula; terminan con "# MAN MOVE terminado" / "# MAN HOME terminado: pose vertical"; $STOP los corta.
  Errores: FMT · RANGO (no mueve nada) · OCUPADO (FSM fuera de IDLE o ya en movimiento) · NOHOME (ejes sueltos: el
  primer $HOME sigue siendo solo por la consola).

  Fallas simuladas (sin sensores; solo afectan a los sensores simulados):
    KEY (PA0) presionado mientras se verifica una casilla -> el ultrasonido simulado no ve cubo -> WAIT,NO_CUBE,k
    $SIM,COLOR             el próximo paso no encuentra el color pedido   -> WAIT,COLOR,...
    $SIM,CASILLAS,x,y,z    contenido de las casillas (R, G, B o - vacía). Ej.: G,B,R = intercambiados
    $SIM,LIBRE             las casillas vuelven a tener el color de su $PICK
    $SIM,FALLA,US          la próxima mediana simulada sale sin pulso     -> WAIT,SENSOR,US
    $SIM,FALLA,COLOR       la próxima lectura simulada no encuentra el TCS -> WAIT,SENSOR,COLOR
  Tiempos en modo simulado (fracción de T_MS): girar 0,15 · cada mediana 0,05 · bajar 0,10 · leer 0,15 ·
  subir 0,10 · bomba 0,10 · llevar 0,10 + bajar 0,10 · válvula 0,10 · subir 0,10 · reposo 0,15.
  Al recibir $RETRY en ESPERA, el "operario" corrige (pone el cubo pedido en la casilla que toca).
  Desde la CONSOLA (USART1) se aceptan líneas sin checksum; desde la ESP32 (USART2) el checksum es obligatorio.
*/
#ifndef FSM_H
#define FSM_H

#include <stdint.h>
#include "lineas.h"
#include "protocolo.h"

void fsm_iniciar(uint32_t ahora_ms);
void fsm_comando(canal_t origen, const proto_linea_t *l);  // una línea con '$'
void fsm_tick(uint32_t ahora_ms);                          // cada 20 ms: avanza las fases
void fsm_latido(uint32_t ahora_ms);                        // en cada vuelta: $STAT cada 1 s exacto
void fsm_imprimir_estado(canal_t destino);                 // para el comando '?'

#endif
