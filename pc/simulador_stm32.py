"""simulador_stm32.py — Simula la STM32 (tarea T1.6.2; lógica de búsqueda v3 desde D, 11 nov 2026).

Responde por MQTT igual que la STM32 real con el protocolo v2: valida checksum y SEQ, responde $ACK,
guarda las 3 casillas ($PICK), ejecuta $STEP con la MISMA máquina de estados que firmware_stm32/.../fsm.c
(lógica de búsqueda v3, memoria sección 5) y envía $EVT FASE/LEYENDO/LEIDO/WAIT/DONE/ERR, $STAT cada
segundo y $CFG a $SIM,BRAZO / $SIM,SENSOR. No mueve nada: cada sub-paso dura una fracción de T_MS (las
mismas que el firmware en modo simulado).

Paso (fsm.h): a) girar J1 a la casilla k (desde reposo solo J1; si no, a SCAN = transporte) · b) ultrasonido:
2 medianas seguidas = D_MM ± TOL_MM (de la casilla) -> hay cubo (sin cubo -> WAIT,NO_CUBE,k; sin eco -> WAIT,SENSOR,US; quieto
ahí) · c) bajar a PICK y leer el color (TCS perdido -> WAIT,SENSOR,COLOR) · d) coincide -> bomba, subir a
transporte, girar J1 a la celda, bajar, soltar, subir -> DONE · e) otro color -> subir, fallos++, siguiente;
3 fallos -> WAIT,COLOR en transporte. Reposo solo al terminar el último paso. $STOP NO apaga la bomba.

MOVIMIENTO SEGURO (igual que el firmware): si cambia J1 y el brazo está abajo, sube a transporte con el mismo
J1, gira SOLO J1 y luego baja. Cada tramo queda en self.movimientos (desde, hacia, con cubo) para que las
pruebas comprueben que J1 nunca cambia con el brazo abajo ni junto con J2..J5.

MODO MANUAL (M3, 17 nov; igual que cmd_man de fsm.c): $MAN,SEQ,VAC,b,v (1,0 agarrar · 0,1 soltar: válvula 800 ms
y se cierra sola · 0,0 apagar) y $MAN,SEQ,MOVE,j1..j5 / $MAN,SEQ,HOME (camino seguro a 30°/s; si cambia J1 sube
SIEMPRE con J2..J4 a la vertical, no usa los $PICK; un tramo si J1 no cambia). ACK y luego $EVT,SEQ,ERR,x con el
mismo orden que el firmware: FMT -> RANGO -> OCUPADO -> NOHOME. Para mover hace falta 'home' (o --energizado).

También hace de ESP32: publica brazo/conexion online/offline. Con él se prueba toda la parte de la
PC (secuenciador e interfaz) sin ninguna placa.

Uso:
    python pc/simulador_stm32.py                        (broker en localhost)
    python pc/simulador_stm32.py --host 10.158.72.141 --escala 0.5

Comandos en la consola del simulador (escribe y Enter) para provocar situaciones:
    estado                    muestra el estado interno
    casillas R G B            fija qué hay en cada casilla ('-' = vacía). Ej.: casillas G R B (intercambiados)
    casillas libre            vuelve a llenar las casillas según los $PICK
    nocube                    el próximo paso encuentra vacía su casilla  -> WAIT,NO_CUBE
    color                     el próximo paso no encuentra su color      -> WAIT,COLOR
    sinpulso (o sineco)       la próxima mediana del ultrasonido sale SIN PULSO (sensor caído) -> WAIT,SENSOR,US
    desconectar on|off        HC-SR04 desconectado: todas las lecturas sin pulso -> WAIT,SENSOR,US hasta 'off'
    vacia lejos|fondo         casilla vacía: 'lejos' = eco largo, nada delante (B4.4) · 'fondo' = D_MM + TOL + 100
    sintcs                    la próxima lectura de color no encuentra el TCS -> WAIT,SENSOR,COLOR
    home                      como $HOME en la consola de la STM32: ejes energizados (permite $SIM,BRAZO,1); si ya
                              lo estaban, a la vertical por el camino seguro (B6: sube, gira solo J1 a 90°, vertical)
    perder-cmd [n]            ignora los próximos n comandos (como si se cortara el cable de bajada)
    perder-ack [n]            ejecuta pero no responde los próximos n ACK (corte en la subida)
    perder-done [n]           no envía los próximos n DONE (la PC debe recuperarse por el STAT)
    mudo S                    corta la comunicación S segundos (entrada y salida; la "STM32" sigue trabajando)
    reset                     simula un reinicio de la STM32 (pierde $PICK y SEQ)
    reponer on|off            si on (por defecto) la casilla se vuelve a llenar sola después de agarrar
    corregir on|off           si on (por defecto) al recibir $RETRY el "operario" pone el cubo correcto
    salir
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path
from typing import Callable

sys.path.insert(0, str(Path(__file__).resolve().parent))
import protocolo as P  # noqa: E402

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")

LIMITES_MEDIDOS = Path(__file__).resolve().parent.parent / "logs" / "calibracion_B3.2.json"
VERTICAL = [900, 900, 0, 900, 900]        # pose vertical = HOME = reposo, en décimas (1500 1500 500 1500 1500 µs)
TOL_POSE = 13                             # "misma postura": 15 µs del firmware ≈ 13 décimas


def _us(decimas: int) -> int:
    return round(500 + decimas * 2000 / 1800)


def cargar_limites_us(ruta: Path = LIMITES_MEDIDOS) -> list[tuple[int, int]]:
    """Topes por eje en µs (los mismos que la tabla cal[] de actuadores.c). Sin archivo: 500–2500."""
    try:
        ejes = list(json.loads(ruta.read_text(encoding="utf-8"))["ejes"].values())[:5]
        return [(int(e["min_us"]), int(e["max_us"])) for e in ejes]
    except (OSError, ValueError, KeyError):
        return [(500, 2500)] * 5


def postura_igual(a: list[int], b: list[int]) -> bool:
    """J2..J5 iguales (con la tolerancia del firmware)."""
    return all(abs(x - y) <= TOL_POSE for x, y in zip(a[1:], b[1:]))


def es_vertical(pose: list[int]) -> bool:
    return postura_igual(pose, VERTICAL)


def j2_j4_verticales(pose: list[int]) -> bool:
    return all(abs(x - y) <= TOL_POSE for x, y in zip(pose[1:4], VERTICAL[1:4]))


def tramos_a_vertical(cur: list[int], transporte: list[int] | None) -> list[list[int]]:
    """mover_a_vertical() de fsm.c (B6, $HOME y reposo): si J1 tiene que girar y el brazo está abajo, 1) sube con
    el mismo J1 a transporte (J2..J5 de SCAN; sin $PICK, solo J2..J4 a la vertical), 2) gira SOLO J1 a 90°,
    3) va a la vertical."""
    cur, tramos = list(cur), []
    if abs(cur[0] - VERTICAL[0]) > TOL_POSE:
        arriba = (es_vertical(cur) or j2_j4_verticales(cur)
                  or (transporte is not None and postura_igual(cur, transporte)))
        if not arriba:
            cur = [cur[0]] + (list(transporte[1:]) if transporte is not None else VERTICAL[1:4] + [cur[4]])
            tramos.append(list(cur))
        cur = [VERTICAL[0]] + cur[1:]
        tramos.append(list(cur))
    if not tramos or not postura_igual(cur, VERTICAL):
        tramos.append(list(VERTICAL))
    return tramos


def tramos_manual(cur: list[int], dest: list[int]) -> list[list[int]]:
    """mover_seguro_r(..., manual = 1) de fsm.c (M2, $MAN MOVE): si J1 tiene que girar y el brazo está abajo,
    1) sube con el mismo J1 llevando J2..J4 a la vertical (J5 quieto; NUNCA a la postura de transporte),
    2) gira SOLO J1, 3) va al destino. Si J1 no cambia, un solo tramo directo."""
    cur, tramos = list(cur), []
    if abs(dest[0] - cur[0]) > TOL_POSE:
        if not (es_vertical(cur) or j2_j4_verticales(cur)):
            cur = [cur[0]] + VERTICAL[1:4] + [cur[4]]
            tramos.append(list(cur))
        cur = [dest[0]] + cur[1:]
        tramos.append(list(cur))
    if not tramos or not postura_igual(cur, dest):
        tramos.append(list(dest))
    return tramos


def duracion_tramos(desde: list[int], tramos: list[list[int]], vel_grados_s: float = 30.0) -> float:
    """Segundos del recorrido como el interpolador de actuadores.c (pico 1,5 veces la media, mínimo 20 ms)."""
    total, cur = 0.0, desde
    for t in tramos:
        delta = max(abs(a - b) for a, b in zip(cur, t)) / 10.0
        total += max(0.02, 1.5 * delta / vel_grados_s)
        cur = t
    return total


T_VALVULA_S = 0.8                          # M1: soltar = válvula abierta 800 ms (T_VALVULA_MS de fsm.c)
T_ESPERA_SOLTAR_S = 2.0                    # quieto tras soltar (T_ESPERA_SOLTAR_MS de fsm.c)


# B4.4: lecturas del HC-SR04 y mediana, igual que us.c
US_SIN_PULSO, US_LEJOS, US_CERCA = -1, -2, -3


def mediana_us(lect: list[int]) -> int:
    """5 lecturas (mm, US_LEJOS, US_CERCA o US_SIN_PULSO) -> mediana como us.c: con 3 o más en mm, su mediana;
    si no, SIN_PULSO solo si la MAYORÍA fue sin pulso (sensor caído); si no, LEJOS (o CERCA) = sin cubo."""
    v = sorted(x for x in lect if x >= 0)
    if len(v) >= 3:
        return v[len(v) // 2]
    if 2 * lect.count(US_SIN_PULSO) > len(lect):
        return US_SIN_PULSO
    return US_CERCA if lect.count(US_CERCA) > lect.count(US_LEJOS) else US_LEJOS


def texto_us(mm: int) -> str:
    return f"{mm} mm" if mm >= 0 else {US_SIN_PULSO: "sin pulso", US_LEJOS: "lejos", US_CERCA: "cerca"}[mm]


class SimuladorSTM32:
    """Núcleo del simulador. `enviar(texto)` manda una línea hacia la PC; `entrada(texto)` recibe una."""

    def __init__(self, enviar: Callable[[str], None], escala: float = 1.0,
                 log: Callable[[str], None] = print, depuracion: bool = False):
        self._enviar_crudo = enviar
        self.escala = escala
        self.log = log
        self.depuracion = depuracion            # acepta líneas sin checksum (como el modo depuración real)
        self.lock = threading.RLock()
        # estado del protocolo
        self.ultimo_seq = 0
        self.estado = "IDLE"
        self.vac = 0
        self.picks: dict[int, dict] = {}          # slot -> {'color','d_mm','poses'}
        self.casillas = ["-", "-", "-"]           # contenido físico simulado de cada casilla
        # D2: modo del brazo y sensores
        self.brazo_real = False                   # $SIM,BRAZO (el simulador nunca mueve nada de verdad)
        self.usar_sensor = False                  # $SIM,SENSOR
        self.usar_us = True                       # US0: $SIM,US (False = baja a cada casilla y decide el color)
        self.energizado = False                   # 'home' en la consola del simulador
        self.tcs_presente = True
        self.limites_us = cargar_limites_us()
        self.pose = list(VERTICAL)                # dónde está el brazo (décimas)
        self.movimientos: list[dict] = []         # D3: registro de tramos (desde, hacia, cubo, seq)
        self.sub = "-"                            # sub-paso actual (igual que fsm.c)
        # M3: modo manual ($MAN)
        self.mov_manual: str | None = None        # "MAN MOVE" / "MAN HOME" mientras se mueve (mov.activo + mov.que)
        self._hilo_man: threading.Thread | None = None
        self._timer_valvula: threading.Timer | None = None   # soltar manual en curso (válvula abierta)
        self.vel_grados_s = 30.0                  # FSM_VEL del firmware
        # paso en curso
        self._hilo_paso: threading.Thread | None = None
        self._abortar = threading.Event()
        self._retry = threading.Event()
        # fallas y opciones
        self.reponer = True
        self.corregir = True
        self.falla_nocube_prox = False
        self.falla_color_prox = False
        self.falla_us_prox = False                # D: próxima mediana sin pulso -> WAIT,SENSOR,US
        self.us_desconectado = False              # B4.4: todas las lecturas sin pulso
        self.us_vacia = "fondo"                   # B4.4: qué ve el sensor en una casilla vacía: 'fondo' o 'lejos'
        self.falla_tcs_prox = False               # D: próxima lectura sin TCS -> WAIT,SENSOR,COLOR
        self.fallas_por_idx: dict[int, str] = {}  # idx -> 'nocube' | 'color' (para pruebas automáticas)
        self.casillas_forzadas: list[str] | None = None   # si se fija, $PICK no cambia el contenido
        self.perder_cmd = 0
        self.perder_ack = 0
        self.perder_done = 0
        self.mudo_hasta = 0.0
        self.ejecuciones: dict[int, int] = {}     # seq de STEP -> veces que se ejecutó (detecta duplicados)
        self.cs_malos = 0
        # latido
        self._vivo = threading.Event()
        self._hilo_stat = threading.Thread(target=self._latido, daemon=True)

    # ------------------------------------------------------------------ ciclo de vida
    def iniciar(self) -> None:
        self._vivo.set()
        self._hilo_stat.start()
        self.log("[sim] STM32 simulada lista (lógica de búsqueda v3, brazo simulado)")

    def detener(self) -> None:
        self._vivo.clear()
        self._abortar.set()
        self._retry.set()

    # ------------------------------------------------------------------ salida
    def _mudo(self) -> bool:
        return time.monotonic() < self.mudo_hasta

    def _enviar(self, texto: str) -> None:
        if self._mudo():
            self.log(f"[sim] (mudo, se pierde) {texto}")
            return
        self._enviar_crudo(texto)

    def _latido(self) -> None:
        while self._vivo.is_set():
            time.sleep(1.0)
            if self._vivo.is_set():
                # Se arma Y se envía con el candado puesto: si no, un STAT viejo (SEQ anterior) podía
                # salir DESPUÉS de un ACK nuevo y la PC lo tomaba como reinicio (falló así en Windows, 7 nov).
                with self.lock:
                    self._enviar(P.stat(self.estado, self.ultimo_seq, self.vac))

    # ------------------------------------------------------------------ entrada
    def entrada(self, texto: str) -> None:
        if self._mudo():
            self.log(f"[sim] (mudo, no llega) {texto}")
            return
        l = P.parsear(texto)
        if l is None:
            self.log(f"[sim] línea sin '$' ignorada: {texto!r}")
            return
        if self.perder_cmd > 0:
            self.perder_cmd -= 1
            self.log(f"[sim] FALLA: comando perdido (no llegó): {l.cruda}")
            return
        if not l.cs_ok and not (self.depuracion and not l.tenia_cs):
            self.cs_malos += 1
            self.log(f"[sim] CS malo, sin ACK: {l.cruda}")
            return

        if l.cmd == "STOP":
            self.log("[sim] STOP (la bomba queda como estaba)")
            self._parar_paso()
            return
        if l.cmd == "HOME":
            self.log("[sim] HOME por el enlace rechazado: en la STM32 solo se acepta por la consola ('home' aquí)")
            return
        if l.cmd == "SIM":
            self._cmd_sim(l)
            return
        if l.cmd not in ("PICK", "STEP", "RETRY", "MAN"):
            self.log(f"[sim] comando desconocido o de diagnóstico (no simulado): {l.cruda}")
            return

        seq = l.entero(0)
        if seq is None or seq <= 0:
            self.log(f"[sim] SEQ inválido, sin ACK: {l.cruda}")
            return
        with self.lock:
            if seq == self.ultimo_seq:
                self.log(f"[sim] SEQ {seq} repetido: ACK sin ejecutar")
                self._responder_ack(seq)
                return
            self.ultimo_seq = seq
            if l.cmd == "STEP":
                # el estado deja de ser IDLE ANTES del ACK (así un STAT nunca dice IDLE con este SEQ por error)
                aceptar = self.estado == "IDLE" and len(self.picks) == 3
                if aceptar:
                    self.estado = "BUSCAR"
            self._responder_ack(seq)          # dentro del candado: ningún STAT se cuela entre medio

        if l.cmd == "PICK":
            self._cmd_pick(seq, l)
        elif l.cmd == "STEP":
            self._cmd_step(seq, l)
        elif l.cmd == "MAN":
            self._cmd_man(seq, l)
        else:
            self._cmd_retry(seq)

    def _responder_ack(self, seq: int) -> None:
        if self.perder_ack > 0:
            self.perder_ack -= 1
            self.log(f"[sim] FALLA: se ejecuta pero el ACK {seq} se pierde")
            return
        self._enviar(P.ack(seq))

    def _cmd_sim(self, l: P.Linea) -> None:
        c = l.campos
        if len(c) == 2 and c[0] == "US" and c[1] in ("0", "1"):     # US0
            with self.lock:
                err = "OCUPADO" if (self.estado != "IDLE" or self.mov_manual) else None
                if err is None:
                    self.usar_us = c[1] == "1"
                actual = int(self.usar_us)
            self.log(f"[sim] SIM,US,{c[1]} -> " + (f"ERR {err}" if err else "OK"))
            self._enviar(P.cfg("US", actual, err))
        elif len(c) == 2 and c[0] in ("BRAZO", "SENSOR") and c[1] in ("0", "1"):
            v = int(c[1])
            with self.lock:
                actual = self.brazo_real if c[0] == "BRAZO" else self.usar_sensor
                if self.estado != "IDLE" or self.mov_manual:
                    err = "OCUPADO"
                elif c[0] == "BRAZO" and v and not self.energizado:
                    err = "NOHOME"
                elif c[0] == "SENSOR" and v and not self.tcs_presente:
                    err = "NOSENSOR"
                else:
                    err = None
                    if c[0] == "BRAZO":
                        self.brazo_real = bool(v)
                    else:
                        self.usar_sensor = bool(v)
                    actual = v
            self.log(f"[sim] SIM,{c[0]},{v} -> " + (f"ERR {err}" if err else "OK"))
            self._enviar(P.cfg(c[0], int(actual), err))
        elif c == ["FALLA", "US"]:
            self.falla_us_prox = True
        elif c == ["FALLA", "COLOR"]:
            self.falla_tcs_prox = True
        elif c == ["COLOR"]:
            self.falla_color_prox = True
        else:
            self.log(f"[sim] SIM no simulado: {l.cruda}")

    def _angulos_ok(self, campos: list[str]) -> bool:
        """0–1800 y dentro de los topes medidos de cada eje (igual que act_ang_en_limites del firmware)."""
        try:
            v = [int(c) for c in campos]
        except ValueError:
            return False
        return all(P.ANGULO_MIN <= a <= P.ANGULO_MAX and lo <= _us(a) <= hi
                   for i, a in enumerate(v) for lo, hi in [self.limites_us[i % 5]])

    def _cmd_pick(self, seq: int, l: P.Linea) -> None:
        if len(l.campos) != P.N_CAMPOS_PICK:
            self._enviar(P.evt(seq, "ERR", "FMT"))
            return
        slot, color, d_mm, tol = l.entero(1), l.campos[2], l.entero(3), l.entero(4)
        if slot not in (1, 2, 3) or color not in P.COLORES or d_mm is None or tol is None:
            self._enviar(P.evt(seq, "ERR", "FMT"))
            return
        if not all(x.lstrip("-").isdigit() for x in l.campos[5:]):
            self._enviar(P.evt(seq, "ERR", "FMT"))
            return
        if not self._angulos_ok(l.campos[5:]) or not P.TOL_MM_MIN <= tol <= P.TOL_MM_MAX:
            self._enviar(P.evt(seq, "ERR", "RANGO"))
            return
        with self.lock:
            if self.estado != "IDLE":
                self._enviar(P.evt(seq, "ERR", "OCUPADO"))
                return
            self.picks[slot] = {"color": color, "d_mm": d_mm, "tol_mm": tol, "poses": [int(x) for x in l.campos[5:]]}
            if self.casillas_forzadas:
                self.casillas = list(self.casillas_forzadas)
            else:
                self.casillas[slot - 1] = color
        self.log(f"[sim] casilla {slot} configurada: {color}, D_MM={d_mm} ± {tol}")

    def _cmd_step(self, seq: int, l: P.Linea) -> None:
        with self.lock:
            estado, n_picks = self.estado, len(self.picks)
        if len(l.campos) != P.N_CAMPOS_STEP:
            self._volver_idle_si_buscar()
            self._enviar(P.evt(seq, "ERR", "FMT"))
            return
        if n_picks < 3:
            self._enviar(P.evt(seq, "ERR", "NOPICK"))
            return
        if estado != "BUSCAR":
            self._enviar(P.evt(seq, "ERR", "OCUPADO"))
            return
        # El hilo del paso anterior puede seguir vivo unos instantes DESPUÉS de enviar su DONE: se le espera.
        self._esperar_hilo_anterior()
        if self.mov_manual or self._timer_valvula is not None:   # M3: $MAN moviendo o soltando (como fsm.c)
            self._volver_idle_si_buscar()
            self._enviar(P.evt(seq, "ERR", "OCUPADO"))
            return
        if self.brazo_real and not self.energizado:
            self._volver_idle_si_buscar()
            self._enviar(P.evt(seq, "ERR", "NOHOME"))
            return
        if self.brazo_real and self.vac == 1:            # D5: cubo agarrado tras un STOP
            self._volver_idle_si_buscar()
            self._enviar(P.evt(seq, "ERR", "OCUPADO"))
            return
        idx, color, t_ms = l.entero(2), l.campos[4], l.entero(6)
        if idx is None or color not in P.COLORES or t_ms is None or t_ms <= 0:
            self._volver_idle_si_buscar()
            self._enviar(P.evt(seq, "ERR", "FMT"))
            return
        if not self._angulos_ok(l.campos[7:]):
            self._volver_idle_si_buscar()
            self._enviar(P.evt(seq, "ERR", "RANGO"))
            return
        total = l.entero(3) or 0
        place = [int(x) for x in l.campos[7:]]
        self.ejecuciones[seq] = self.ejecuciones.get(seq, 0) + 1
        self._abortar.clear()
        self._retry.clear()
        self._hilo_paso = threading.Thread(target=self._ejecutar_paso,
                                           args=(seq, idx, total, color, t_ms, place[:5], place[5:]), daemon=True)
        self._hilo_paso.start()

    def _esperar_hilo_anterior(self) -> None:
        if self._hilo_paso and self._hilo_paso.is_alive() and self._hilo_paso is not threading.current_thread():
            self._hilo_paso.join(timeout=1.0)

    def _volver_idle_si_buscar(self) -> None:
        self._esperar_hilo_anterior()
        with self.lock:
            if self.estado == "BUSCAR" and not (self._hilo_paso and self._hilo_paso.is_alive()):
                self.estado = "IDLE"

    def _cmd_retry(self, seq: int) -> None:
        with self.lock:
            en_espera = self.estado == "ESPERA"
        if en_espera:
            self.log("[sim] RETRY: el operario corrigió, vuelvo a verificar")
            self._retry.set()
        else:
            self.log("[sim] RETRY ignorado (no estoy en ESPERA)")

    # ------------------------------------------------------------------ modo manual (M3 = cmd_man de fsm.c)
    def _err_man(self, seq: int, codigo: str, motivo: str = "") -> None:
        self.log(f"[sim] MAN: ERR {codigo}{(' (' + motivo + ')') if motivo else ''}")
        self._enviar(P.evt(seq, "ERR", codigo))

    def _cmd_man(self, seq: int, l: P.Linea) -> None:
        c = l.campos
        que = c[1] if len(c) > 1 else ""
        if que == "VAC":
            b, v = l.entero(2), l.entero(3)
            if len(c) != P.N_CAMPOS_MAN["VAC"] or b not in (0, 1) or v not in (0, 1) or (b and v):
                self._err_man(seq, "FMT")
                return
            with self.lock:
                if self.estado != "IDLE":
                    self._err_man(seq, "OCUPADO", f"trabajo en curso ({self.estado})")
                    return
                if self._timer_valvula is not None and (b or v):
                    self._err_man(seq, "OCUPADO", "todavía soltando")
                    return
                if self._timer_valvula is not None:
                    self._timer_valvula.cancel()
                    self._timer_valvula = None
                if b:
                    self.vac = 1
                    self.log("[sim] MAN: bomba ENCENDIDA, válvula cerrada (agarrar)")
                elif v:
                    self.vac = 2
                    self._timer_valvula = threading.Timer(T_VALVULA_S, self._cerrar_valvula)
                    self._timer_valvula.daemon = True
                    self._timer_valvula.start()
                    self.log("[sim] MAN: bomba apagada, válvula ABIERTA 800 ms (soltar)")
                else:
                    self.vac = 0
                    self.log("[sim] MAN: todo apagado")
            return
        if que in ("MOVE", "HOME"):
            if len(c) != P.N_CAMPOS_MAN[que]:
                self._err_man(seq, "FMT")
                return
            dest = list(VERTICAL)
            if que == "MOVE":
                if not all(x.lstrip("-").isdigit() for x in c[2:7]):
                    self._err_man(seq, "FMT")
                    return
                if not self._angulos_ok(c[2:7]):
                    self._err_man(seq, "RANGO", "fuera de los topes del eje")
                    return
                dest = [int(x) for x in c[2:7]]
            with self.lock:
                if self.estado != "IDLE" or self.mov_manual:
                    self._err_man(seq, "OCUPADO", self.mov_manual or self.estado)
                    return
                if not self.energizado:
                    self._err_man(seq, "NOHOME", "ejes sueltos: el primer HOME es solo por la consola")
                    return
                tramos = tramos_manual(self.pose, dest) if que == "MOVE" else tramos_a_vertical(self.pose, None)
                self.mov_manual = f"MAN {que}"
                self.sub = self.mov_manual
                self._abortar.clear()
                dur = duracion_tramos(self.pose, tramos, self.vel_grados_s)
            self.log(f"[sim] MAN {que}: {len(tramos)} tramos {tramos} ({dur:.1f} s)")
            self._hilo_man = threading.Thread(target=self._ejecutar_man, args=(seq, tramos, dur), daemon=True)
            self._hilo_man.start()
            return
        self._err_man(seq, "FMT", "use MAN,SEQ,VAC,b,v / MOVE,j1..j5 / HOME")

    def _ejecutar_man(self, seq: int, tramos: list[list[int]], dur: float) -> None:
        ok = self._recorrer(tramos, dur, None, seq)
        with self.lock:
            que, self.mov_manual = self.mov_manual, None
            self.sub = "-"
        if ok:
            self.log(f"[sim] {que} terminado" + ("" if que == "MAN MOVE" else ": pose vertical"))

    def _cerrar_valvula(self) -> None:
        with self.lock:
            self._timer_valvula = None
            if self.vac == 2:                    # si mientras tanto se encendió la bomba, no se toca
                self.vac = 0
                self.log("[sim] MAN: válvula cerrada, cubo soltado")

    # ------------------------------------------------------------------ movimiento seguro (D3)
    def _dormir(self, s: float) -> bool:
        """Espera s segundos (escalados). Devuelve False si hay que abortar."""
        return not self._abortar.wait(s * self.escala)

    def _poner(self, estado: str, vac: int | None = None) -> None:
        with self.lock:
            self.estado = estado
            if vac is not None:
                self.vac = vac

    def _scan(self, k: int) -> list[int]:
        return list(self.picks[k]["poses"][0:5])

    def _pick(self, k: int) -> list[int]:
        return list(self.picks[k]["poses"][10:15])

    def _mover(self, dest: list[int], duracion_s: float, k: int, seq: int) -> bool:
        """mover_seguro() de fsm.c: hasta 3 tramos; J1 solo cambia con el brazo arriba y nunca junto con J2..J5."""
        cur = list(self.pose)
        tramos = []
        if abs(dest[0] - cur[0]) > TOL_POSE:
            if not (postura_igual(cur, self._scan(k)) or es_vertical(cur)):
                cur = [cur[0]] + self._scan(k)[1:]          # 1) subir a transporte con el mismo J1
                tramos.append(list(cur))
            cur = [dest[0]] + cur[1:]                        # 2) girar solo J1
            tramos.append(list(cur))
        if not tramos or not postura_igual(cur, dest):
            tramos.append(list(dest))                        # 3) bajar / ajustar J2..J5
        return self._recorrer(tramos, duracion_s, k, seq)

    def _transporte(self, k: int | None = None) -> list[int] | None:
        """J2..J5 de transporte: SCAN de la casilla k o de cualquier $PICK cargado (None si no hay ninguno)."""
        if k in self.picks:
            return self._scan(k)
        return self._scan(min(self.picks)) if self.picks else None

    def _recorrer(self, tramos: list[list[int]], duracion_s: float, k: int | None, seq: int) -> bool:
        for tr in tramos:
            self.movimientos.append({"seq": seq, "k": k, "desde": list(self.pose), "hacia": tr,
                                     "cubo": self.vac == 1, "sub": self.sub, "t": time.monotonic()})
            if not self._dormir(duracion_s / len(tramos)):
                return False                                 # STOP: se queda donde iba (como act_detener)
            self.pose = tr
        return True

    def _esperar_retry(self) -> bool:
        self._retry.clear()
        while not self._retry.wait(0.1):
            if self._abortar.is_set() or not self._vivo.is_set():
                return False
        return True

    # ------------------------------------------------------------------ máquina de estados del paso (D4)
    def _ejecutar_paso(self, seq: int, idx: int, total: int, pedido: str, t_ms: int,
                       place_app: list[int], place: list[int]) -> None:
        t = t_ms / 1000.0
        with self.lock:
            asignada = next((s for s, p in sorted(self.picks.items()) if p["color"] == pedido), 1)
            falla = self.fallas_por_idx.pop(idx, None)
            if self.falla_nocube_prox:
                falla, self.falla_nocube_prox = "nocube", False
            elif self.falla_color_prox:
                falla, self.falla_color_prox = "color", False
            if falla == "nocube":
                self.casillas[asignada - 1] = "-"
            elif falla == "color":
                otro = "G" if pedido != "G" else "B"
                self.casillas = [otro if c == pedido else c for c in self.casillas]
        if falla:
            self.log(f"[sim] FALLA programada en paso {idx}: {falla}")

        k, fallos, leidos, motivo, sin_cubo = asignada, 0, {}, "", False
        self._poner("BUSCAR", 0)
        self._enviar(P.evt(seq, "FASE", "BUSCAR"))
        self.sub = "GIRAR"
        while True:
            if self.sub == "GIRAR":                              # a) J1 a la casilla k
                dest = ([self._scan(k)[0]] + self.pose[1:]) if es_vertical(self.pose) else self._scan(k)
                if not self._mover(dest, 0.15 * t, k, seq):
                    return
                self.sub = "US"
            elif self.sub == "US":                               # b) 2 medianas seguidas = D_MM ± TOL_MM
                bien = mal = n = 0
                resultado = ""
                if not self.usar_us:                             # US0: se salta; decide el color en PICK
                    self.log(f"[sim] casilla {k}: ultrasonido DESACTIVADO: se baja y decide el color")
                    resultado = "CUBO"
                while not resultado:
                    if not self._dormir(0.05 * t):
                        return
                    with self.lock:
                        d = self.picks[k]["d_mm"]
                        if self.falla_us_prox or self.us_desconectado:
                            self.falla_us_prox, lect = False, [US_SIN_PULSO] * 5
                        elif self.casillas[k - 1] != "-":
                            lect = [d] * 5
                        elif self.us_vacia == "lejos":
                            lect = [US_LEJOS] * 5
                        else:
                            lect = [d + self.picks[k]["tol_mm"] + 100] * 5
                    mm = mediana_us(lect)
                    self.log(f"[sim] casilla {k}: US {lect} -> {texto_us(mm)}")
                    n += 1
                    if mm == US_SIN_PULSO:                       # solo sin pulso = sensor caído
                        resultado = "SIN_PULSO"
                    elif mm >= 0 and abs(mm - d) <= self.picks[k]["tol_mm"]:
                        bien, mal = bien + 1, 0
                    else:
                        mal, bien = mal + 1, 0
                    if not resultado:
                        resultado = "CUBO" if bien >= 2 else ("NO" if (mal >= 2 or n >= 3) else "")
                if resultado == "CUBO":
                    self.sub = "BAJAR_PICK"
                else:
                    motivo, self.sub = ("SENSOR_US" if resultado == "SIN_PULSO" else "NO_CUBE"), "ESPERA"
            elif self.sub == "BAJAR_PICK":                       # c) bajar a PICK(k)
                if not self._mover(self._pick(k), 0.10 * t, k, seq):
                    return
                self.sub = "LEER"
            elif self.sub == "LEER":
                relecturas, c = 0, ""
                while True:
                    self._enviar(P.evt(seq, "LEYENDO", k))
                    with self.lock:
                        caido = self.falla_tcs_prox or not self.tcs_presente
                        self.falla_tcs_prox = False
                    if caido:
                        c = ""
                        break
                    if not self._dormir(0.15 * t):
                        return
                    with self.lock:
                        contenido = self.casillas[k - 1]
                    c = "N" if contenido == "-" else contenido
                    self._enviar(P.evt(seq, "LEIDO", k, c))
                    if c == "X" and relecturas < 2:
                        relecturas += 1
                        continue
                    break
                if not c:
                    motivo, self.sub = "SENSOR_COLOR", "ESPERA"
                elif c == pedido:
                    self.sub = "SUCCION"
                elif c == "N":
                    sin_cubo, self.sub = True, "SUBIR"
                else:
                    leidos[k] = c
                    fallos += 1
                    sin_cubo, self.sub = False, "SUBIR"
            elif self.sub == "SUBIR":                            # e) subir a transporte, mismo J1
                if not self._mover(self._scan(k), 0.10 * t, k, seq):
                    return
                if sin_cubo:
                    sin_cubo, motivo, self.sub = False, "NO_CUBE", "ESPERA"
                elif fallos >= 3:
                    motivo, self.sub = "COLOR", "ESPERA"         # espera en TRANSPORTE
                else:
                    k, self.sub = k % 3 + 1, "GIRAR"
            elif self.sub == "ESPERA":
                self._poner("ESPERA")
                if motivo == "NO_CUBE":
                    self._enviar(P.evt(seq, "WAIT", "NO_CUBE", k))
                elif motivo == "SENSOR_US":
                    self._enviar(P.evt(seq, "WAIT", "SENSOR", "US"))
                elif motivo == "SENSOR_COLOR":
                    self._enviar(P.evt(seq, "WAIT", "SENSOR", "COLOR"))
                else:
                    s1, s2, s3 = (leidos.get(i, "?") for i in (1, 2, 3))
                    self._enviar(P.evt(seq, "WAIT", "COLOR", pedido, s1, s2, s3))
                self.log(f"[sim] WAIT {motivo} (casilla {k}, fallos {fallos}); espero $RETRY")
                if not self._esperar_retry():
                    return
                self._poner("BUSCAR")
                if motivo == "NO_CUBE":                          # mide la MISMA casilla (conserva fallos)
                    if self.corregir:
                        with self.lock:
                            if self.casillas[k - 1] == "-":
                                self.casillas[k - 1] = pedido
                    self.sub = "US"
                elif motivo == "SENSOR_US":
                    self.sub = "US"
                elif motivo == "SENSOR_COLOR":
                    self.sub = "LEER"
                else:                                            # COLOR: desde la asignada, fallos = 0
                    if self.corregir:
                        with self.lock:
                            self.casillas[asignada - 1] = pedido
                    k, fallos, leidos, self.sub = asignada, 0, {}, "GIRAR"
            elif self.sub == "SUCCION":                          # d) bomba ON en PICK(k)
                self._poner("AGARRAR", 1)
                self._enviar(P.evt(seq, "FASE", "AGARRAR"))
                if not self._dormir(0.10 * t):
                    return
                self.sub = "SUBIR_CUBO"
            elif self.sub == "SUBIR_CUBO":
                if not self._mover(self._scan(k), 0.10 * t, k, seq):
                    return
                with self.lock:
                    self.casillas[k - 1] = pedido if self.reponer else "-"
                self.sub = "LLEVAR"
            elif self.sub == "LLEVAR":
                self._poner("LLEVAR", 1)
                self._enviar(P.evt(seq, "FASE", "LLEVAR"))
                if not self._mover(place_app, 0.10 * t, k, seq):
                    return
                self.sub = "BAJAR_PLACE"
                if not self._mover(place, 0.10 * t, k, seq):
                    return
                self.sub = "SOLTAR"
            elif self.sub == "SOLTAR":
                self._poner("SOLTAR", 2)
                self._enviar(P.evt(seq, "FASE", "SOLTAR"))
                if not self._dormir(0.10 * t):
                    return
                self._poner("SOLTAR", 0)                         # válvula cerrada, bomba apagada
                self.sub = "ESPERA_SOLTAR"                       # quieto: se va el vacío residual
                self.log(f"[sim] espera {T_ESPERA_SOLTAR_S * 1000:.0f} ms antes de subir (vacio residual)")
                if not self._dormir(T_ESPERA_SOLTAR_S):
                    return
                self.sub = "SUBIR_VACIO"
                if not self._mover(place_app, 0.10 * t, k, seq):
                    return
                if idx + 1 >= total:                             # reposo solo al terminar el trabajo
                    self.sub = "REPOSO"
                    if not self._recorrer(tramos_a_vertical(self.pose, self._transporte(k)), 0.15 * t, k, seq):
                        return                                   # B6: reposo = vertical con J1 a 90°
                break

        self.log(f"[sim] paso {idx + 1}/{total} terminado (casilla {k})"
                 + ("  -> último: en reposo" if idx + 1 >= total else "  -> queda en transporte"))
        self._poner("IDLE", 0)                     # IDLE antes del DONE, y el DONE es lo último del hilo
        self.sub = "-"
        if self.perder_done > 0:
            self.perder_done -= 1
            self.log(f"[sim] FALLA: el DONE del SEQ {seq} se pierde")
            return
        self._enviar(P.evt(seq, "DONE", k))

    def _parar_paso(self) -> None:
        """STOP congela y cancela el paso, pero la bomba queda como estaba."""
        self._abortar.set()
        self._retry.set()
        if self._hilo_paso:
            self._hilo_paso.join(timeout=2)
        if self._hilo_man:                                   # M3: STOP corta también un $MAN MOVE/HOME
            self._hilo_man.join(timeout=2)
        self._poner("IDLE")
        self.sub = "-"

    # ------------------------------------------------------------------ fallas / consola
    def reset(self) -> None:
        self._parar_paso()
        with self.lock:
            if self._timer_valvula is not None:
                self._timer_valvula.cancel()
                self._timer_valvula = None
            self.ultimo_seq = 0
            self.picks.clear()
            self.estado, self.vac = "IDLE", 0
            self.brazo_real = self.usar_sensor = self.energizado = False
            self.usar_us = True
        self.log("[sim] RESET: la STM32 se reinició (sin $PICK, SEQ = 0, brazo simulado, ejes sueltos)")

    def mudo(self, segundos: float) -> None:
        self.mudo_hasta = time.monotonic() + segundos
        self.log(f"[sim] comunicación cortada {segundos} s")

    def resumen(self) -> str:
        with self.lock:
            return (f"estado={self.estado}/{self.sub} seq={self.ultimo_seq} vac={self.vac} casillas={self.casillas} "
                    f"picks={sorted(self.picks)} brazo={'REAL' if self.brazo_real else 'simulado'} "
                    f"sensor={'TCS' if self.usar_sensor else 'simulado'} energizado={self.energizado} "
                    f"pose={self.pose} tramos={len(self.movimientos)} reponer={self.reponer} corregir={self.corregir} "
                    f"perder_cmd={self.perder_cmd} perder_ack={self.perder_ack} cs_malos={self.cs_malos}")

    def comando_consola(self, texto: str) -> bool:
        p = texto.strip().split()
        if not p:
            return True
        c, a = p[0].lower(), p[1:]
        if c == "salir":
            return False
        if c == "estado":
            self.log("[sim] " + self.resumen())
        elif c == "casillas" and len(a) == 3 and all(x in ("R", "G", "B", "-") for x in a):
            with self.lock:
                self.casillas = list(a)
                self.casillas_forzadas = list(a)      # se mantiene aunque lleguen nuevos $PICK
            self.log(f"[sim] casillas = {a} (se mantienen en el próximo trabajo; 'casillas libre' para soltar)")
        elif c == "casillas" and a == ["libre"]:
            self.casillas_forzadas = None
            self.log("[sim] las casillas vuelven a llenarse según los $PICK")
        elif c == "nocube":
            self.falla_nocube_prox = True
            self.log("[sim] el próximo paso encontrará vacía su casilla")
        elif c == "color":
            self.falla_color_prox = True
            self.log("[sim] el próximo paso no encontrará su color")
        elif c in ("sinpulso", "sineco"):
            self.falla_us_prox = True
            self.log("[sim] la próxima mediana del ultrasonido sale sin pulso")
        elif c in ("desconectar on", "desconectar off"):
            self.us_desconectado = c.endswith("on")
            self.log(f"[sim] HC-SR04 {'DESCONECTADO' if self.us_desconectado else 'conectado'}")
        elif c in ("vacia lejos", "vacia fondo"):
            self.us_vacia = c.split()[1]
            self.log(f"[sim] casilla vacía = {self.us_vacia}")
        elif c == "sintcs":
            self.falla_tcs_prox = True
            self.log("[sim] la próxima lectura de color no encuentra el TCS34725")
        elif c == "home":
            with self.lock:
                if self.estado != "IDLE":
                    self.log(f"[sim] HOME ignorado: ocupado en {self.estado}")
                elif self.mov_manual:
                    self.log(f"[sim] HOME ignorado: ya hay un movimiento en curso ({self.mov_manual})")
                elif not self.energizado:
                    self.energizado, self.pose = True, list(VERTICAL)
                    self.log("[sim] HOME: ejes energizados en la pose vertical")
                else:                                        # B6: camino seguro, la bomba no se toca
                    tr = tramos_a_vertical(self.pose, self._transporte())
                    k = min(self.picks) if self.picks else None
                    for x in tr:
                        self.movimientos.append({"seq": 0, "k": k, "desde": list(self.pose), "hacia": x,
                                                 "cubo": self.vac == 1, "sub": "HOME"})
                        self.pose = x
                    self.log(f"[sim] HOME: a la vertical en {len(tr)} tramos {tr}")
        elif c in ("perder-cmd", "perder-ack", "perder-done"):
            n = int(a[0]) if a else 1
            setattr(self, c.replace("-", "_"), n)
            self.log(f"[sim] {c} = {n}")
        elif c == "mudo" and a:
            self.mudo(float(a[0]))
        elif c == "reset":
            self.reset()
        elif c in ("reponer", "corregir") and a and a[0] in ("on", "off"):
            setattr(self, c, a[0] == "on")
            self.log(f"[sim] {c} = {a[0]}")
        else:
            self.log("[sim] comandos: estado | casillas R G B | nocube | color | sineco | sintcs | home | "
                     "perder-cmd n | perder-ack n | perder-done n | mudo S | reset | reponer on/off | "
                     "corregir on/off | salir")
        return True


def revisar_movimientos(movimientos: list[dict], scans: dict[int, list[int]]) -> list[str]:
    """Regla de movimiento seguro (D3) sobre el registro de tramos. 'scans' = pose SCAN (transporte + J1) de
    cada casilla, tal como la mandó la PC. Devuelve las violaciones (lista vacía = bien):
       - J1 nunca cambia en el mismo tramo que J2..J5;
       - J1 solo cambia con el brazo ARRIBA: postura de transporte (J2..J5 de SCAN) o vertical (B6: basta J2..J4
         verticales, el HOME sin $PICK sube así), con o sin cubo."""
    malos = []
    for i, m in enumerate(movimientos):
        d, h = m["desde"], m["hacia"]
        if abs(h[0] - d[0]) <= TOL_POSE:
            continue
        cubo = " CON CUBO" if m["cubo"] else ""
        if not postura_igual(d, h):
            malos.append(f"tramo {i} ({m['sub']}{cubo}): J1 {d[0]}->{h[0]} junto con J2..J5 {d[1:]}->{h[1:]}")
        elif not (es_vertical(d) or j2_j4_verticales(d) or (m["k"] in scans and postura_igual(d, scans[m["k"]]))):
            malos.append(f"tramo {i} ({m['sub']}{cubo}): J1 {d[0]}->{h[0]} con el brazo abajo {d}")
    return malos


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost", help="broker MQTT (por defecto localhost)")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--escala", type=float, default=1.0, help="factor de tiempo de las fases (0,5 = el doble de rápido)")
    ap.add_argument("--depuracion", action="store_true", help="acepta líneas sin checksum")
    ap.add_argument("--energizado", action="store_true",
                    help="arranca con los ejes energizados en la vertical (como tras 'home'; para probar $MAN)")
    a = ap.parse_args()

    from transporte import TransporteMQTT
    t = TransporteMQTT(a.host, a.port, rol="brazo", cliente="iris-simulador-stm32")
    sim = SimuladorSTM32(t.enviar, escala=a.escala, depuracion=a.depuracion,
                         log=lambda s: print(time.strftime("%H:%M:%S"), s, flush=True))
    sim.energizado = a.energizado
    t.on_linea = lambda texto: (print(time.strftime("%H:%M:%S"), "<-", texto, flush=True), sim.entrada(texto))
    try:
        t.iniciar()
    except Exception as e:  # noqa: BLE001
        print(f"No se pudo conectar al broker {a.host}:{a.port}: {e}")
        print("¿Abriste tools\\iniciar_broker.bat?")
        return 2
    sim.iniciar()
    print(f"Simulador conectado a {a.host}:{a.port} como 'brazo' (online). Escribe 'ayuda' para ver comandos.")
    try:
        for linea in sys.stdin:
            if not sim.comando_consola(linea):
                break
    except KeyboardInterrupt:
        pass
    finally:
        sim.detener()
        t.cerrar()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
