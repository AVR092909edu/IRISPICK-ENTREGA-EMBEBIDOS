"""secuenciador.py — Capa 1: convierte un trabajo (modo + patrón) en comandos y los envía uno a uno (T1.6.1).

Reglas (conocimiento V2, secciones 3 y 4):
  - Al empezar: espera el primer $STAT (sabe que el brazo vive y cuál fue su último SEQ) y envía las
    3 líneas $PICK. Después, un $STEP por cubo.
  - Cada comando lleva un SEQ nuevo. Si el $ACK no llega en 1 s, reenvía el MISMO comando con el MISMO
    SEQ hasta 3 veces (la STM32 responde ACK sin repetir si ya lo tenía).
  - Después del ACK de un $STEP espera $EVT DONE sin límite de tiempo (puede haber standby).
  - $EVT LEYENDO / LEIDO (B4.2) -> solo informan a la interfaz qué casilla se lee y qué color dio.
  - $EVT WAIT  -> avisa (la interfaz muestra la advertencia) y espera "Corrección hecha" -> $RETRY.
                 Motivos: NO_CUBE,k · COLOR,P,S1,S2,S3 · SENSOR,US|COLOR (D, 11 nov: sensor caído).
  - Trabajo.brazo_real (D6): True -> $SIM,BRAZO,1 y $SIM,SENSOR,1 antes del primer $PICK (si la STM32 responde
    $CFG,...,ERR -> el trabajo no empieza y se dice por qué); False -> $SIM,BRAZO,0 (no se mueve nada).
  - $EVT ERR   -> detiene el trabajo y avisa el código.
  - 3 s sin $STAT -> aviso "sin comunicación" (sigue esperando; si vuelve, continúa).
  - Si un $STAT dice SEQ = 0 después de haber recibido ACKs -> la STM32 se reinició: se detiene el
    trabajo y se avisa (no reintenta solo, por seguridad: podría tener un cubo en la ventosa).
  - Si se perdió el DONE pero un $STAT dice IDLE con el SEQ del paso (o uno posterior), el paso se da
    por terminado y se avisa.

Uso por terminal (la interfaz lo usará como librería en B1.7):
    python pc/secuenciador.py --host 10.158.72.141 --modo paletizar --patron RGBR
    python pc/secuenciador.py --host localhost --modo apilar --patron RGB          (R = base)
    python pc/secuenciador.py --serie COM16 --modo paletizar --patron "R-G-"       (por cable)
    --auto-retry 2   responde "Corrección hecha" sola a los 2 s (pruebas)
Patrón: PALETIZAR = 4 letras R/G/B/- por filas de la matriz 2x2 (antes 3x3):
        letra 1 = celda 00, 2 = 01, 3 = 10, 4 = 11 (= celda1_dep..celda4_dep de la calibración).
        APILAR = 3 letras desde la base (torre de 3).
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import queue
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

sys.path.insert(0, str(Path(__file__).resolve().parent))
import protocolo as P  # noqa: E402

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")

RAIZ = Path(__file__).resolve().parent.parent
POSES_POR_DEFECTO = Path(__file__).resolve().parent / "poses.json"                 # ejemplo (ficticias)
POSES_CALIBRADAS = Path(__file__).resolve().parent / "poses_calibradas.json"       # medidas (calibrar_b3_2.py)
LIMITES_MEDIDOS = RAIZ / "logs" / "calibracion_B3.2.json"                          # topes por eje (B3.2)

T_ACK_S = 1.0           # espera del ACK
REINTENTOS = 3          # reenvíos con el mismo SEQ
T_STAT_S = 3.0          # sin STAT más que esto = sin comunicación
SEQ_MAX = 9000          # se reinicia a 1 antes de llegar aquí

LADO_MATRIZ = 2         # PALETIZAR: matriz 2x2 (antes 3x3)
CELDAS_PALETIZAR = [f"{f}{c}" for f in range(LADO_MATRIZ) for c in range(LADO_MATRIZ)]   # 00, 01, 10, 11
# orden en que se COLOCAN los cubos al paletizar (la asignación letra -> celda sigue siendo
# CELDAS_PALETIZAR): primero celda2 (01) y después celda1 (00), para que el cubo de la celda 1 no choque con el
# de la celda 2 al bajar; luego celda3 (10) y celda4 (11).
ORDEN_COLOCACION_PALETIZAR = ["01", "00", "10", "11"]
NIVELES_TORRE = 3       # APILAR: torre de 3 (la base es el nivel 1)


# ----------------------------------------------------------------------------- trabajo
@dataclass
class Paso:
    idx: int
    color: str
    celda: str
    place_app: list
    place: list


@dataclass
class Trabajo:
    modo: str
    picks: list           # [(slot, color, d_mm, tol_mm, scan, pick_app, pick)] x3  (tol_mm: B4.4)
    pasos: list           # [Paso]
    t_ms: int
    brazo_real: bool | None = None   # D6: True = $SIM,BRAZO,1 + $SIM,SENSOR,1 al empezar; False = $SIM,BRAZO,0; None = nada
    usar_us: bool | None = None      # US0: False = $SIM,US,0 al empezar (obligatorio); True = $SIM,US,1 (solo avisa); None = nada


def _us_a_grados(us: float) -> float:
    """Convención del proyecto: 0° = 500 µs, 180° = 2500 µs (los 5 ejes)."""
    return (float(us) - 500.0) * 180.0 / 2000.0


def _grados_de(pose: dict) -> list[float]:
    """Pose de poses_calibradas.json -> 5 ángulos en grados. 'us' (CCR reales) manda; si no, 'deg'."""
    if "us" in pose:
        return [_us_a_grados(u) for u in pose["us"]]
    return [float(d) for d in pose["deg"]]


def poses_desde_calibradas(cal: dict, base: dict) -> dict:
    """poses_calibradas.json (calibrar_b3_2.py) -> la estructura de poses.json que usa armar_trabajo.

    Lógica de búsqueda v3 (10 nov) sin cambiar el protocolo:
      $PICK casilla k (color C):  SCAN = transporte con el J1 de rec_C_pick · PICK_APP = PICK = rec_C_pick
      $STEP celda/nivel:          PLACE_APP = transporte con el J1 de celdaN_dep / torreN_dep · PLACE = esa pose
    Celdas 2x2: celda1 = 00, celda2 = 01, celda3 = 10, celda4 = 11. Torre: torre1_dep = base (T1).
    Ultrasonido d_mm y tol_mm de cada casilla salen de cal["casillas"][COLOR] (los escribe
    calibrar_b3_2.py, comando 'us X'). Si faltan, la casilla queda sin ellos y armar_trabajo no arranca y dice cuál.
    Lo que no esté medido NO se completa con poses ficticias: queda fuera y armar_trabajo avisa qué falta."""
    medidas = cal.get("poses", {})
    if "transporte" not in medidas:
        raise ValueError("poses_calibradas.json no tiene la pose 'transporte' (hace falta para SCAN y PLACE_APP)")
    tr = _grados_de(medidas["transporte"])

    def con_transporte(g: list[float]) -> list[float]:
        return [g[0]] + tr[1:]                       # J1 de la pose, J2..J5 de transporte

    us = cal.get("casillas", {})
    casillas = {}
    for k, c in base["casillas"].items():
        nombre = f"rec_{c['color']}_pick"
        if nombre not in medidas:
            raise ValueError(f"falta la pose calibrada '{nombre}' (casilla {k}, color {c['color']})")
        pick = _grados_de(medidas[nombre])
        u = us.get(c["color"], {})
        casillas[k] = {"color": c["color"], "d_mm": u.get("d_mm"), "tol_mm": u.get("tol_mm"),
                       "scan": con_transporte(pick), "pick_app": pick, "pick": pick}
    celdas, torre, nombres = {}, {}, {}
    for i, celda in enumerate(CELDAS_PALETIZAR, start=1):
        nombres[celda] = f"celda{i}_dep"
        if nombres[celda] in medidas:
            g = _grados_de(medidas[nombres[celda]])
            celdas[celda] = {"place_app": con_transporte(g), "place": g}
    for n in range(1, NIVELES_TORRE + 1):
        nombres[f"T{n}"] = f"torre{n}_dep"
        if nombres[f"T{n}"] in medidas:
            g = _grados_de(medidas[nombres[f"T{n}"]])
            torre[f"T{n}"] = {"place_app": con_transporte(g), "place": g}
    return {"t_ms": base.get("t_ms", 900), "casillas": casillas, "celdas": celdas, "torre": torre,
            "_nombres": nombres}


def cargar_limites(ruta: Path = LIMITES_MEDIDOS) -> list[tuple[float, float]] | None:
    """Topes medidos por eje (logs/calibracion_B3.2.json) -> [(min°, max°)] x5, o None si no hay archivo."""
    try:
        ejes = list(json.loads(Path(ruta).read_text(encoding="utf-8"))["ejes"].values())
        return [(float(e.get("min_deg") or 0.0), float(e.get("max_deg") or 180.0)) for e in ejes[:5]]
    except (OSError, ValueError, KeyError):
        return None


def cargar_poses(ruta: Path | None = None, calibradas: Path = POSES_CALIBRADAS,
                 ejemplo: Path = POSES_POR_DEFECTO, limites: Path = LIMITES_MEDIDOS,
                 avisar: Callable[[str], None] = print) -> dict:
    """Poses del trabajo. Sin 'ruta': pc/poses_calibradas.json si existe; si no, pc/poses.json (ficticias)
    con un aviso. 'ruta' puede ser de cualquiera de los dos formatos. Agrega '_origen' y '_limites'."""
    base = json.loads(Path(ejemplo).read_text(encoding="utf-8"))
    if ruta is None:
        ruta = calibradas if Path(calibradas).exists() else ejemplo
        if ruta == ejemplo:
            avisar(f"AVISO: no existe {Path(calibradas).name}; se usan las poses de EJEMPLO de {Path(ejemplo).name} "
                   "(ficticias: no sirven para el brazo real)")
    datos = json.loads(Path(ruta).read_text(encoding="utf-8"))
    if "poses" in datos:                         # formato calibrado (su "casillas" es la del ultrasonido, B4.4)
        poses = poses_desde_calibradas(datos, base)
        poses["_origen"] = f"{Path(ruta).name} (medidas)"
    else:
        poses = datos
        poses["_origen"] = f"{Path(ruta).name} (ejemplo)"
    poses["_limites"] = cargar_limites(limites)
    return poses


def _revisar_limites(nombre: str, pose: list[float], limites) -> None:
    """Topes medidos de cada eje. Desde B6 (D2) el firmware también los revisa (ERR,RANGO); aquí se revisan ANTES
    de enviar, para decir qué pose y qué eje fallan."""
    if not limites:
        return
    for j, (g, (lo, hi)) in enumerate(zip(pose, limites), start=1):
        d = P.a_decimas(g) / 10.0                   # lo que viaja por el protocolo
        if d < lo - 0.05 or d > hi + 0.05:
            raise ValueError(f"{nombre}: J{j} = {d:.1f}° fuera de los límites medidos {lo:.1f}–{hi:.1f}° "
                             f"(logs/calibracion_B3.2.json)")


def armar_trabajo(modo: str, patron: str, poses: dict) -> Trabajo:
    """Valida el patrón y arma la lista de comandos. Lanza ValueError con un mensaje claro si algo no cuadra."""
    modo = modo.lower()
    patron = patron.upper().replace(" ", "")
    if any(c not in "RGB-" for c in patron):
        raise ValueError("el patrón solo puede tener R, G, B o '-'")
    nombres = poses.get("_nombres", {})
    origen = poses.get("_origen", "poses")

    def destino(grupo: str, celda: str) -> dict:
        if celda not in poses.get(grupo, {}):
            raise ValueError(f"falta la pose de {celda} ('{nombres.get(celda, celda)}') en {origen}")
        return poses[grupo][celda]

    picks, sin_us = [], []
    for slot in ("1", "2", "3"):
        c = poses["casillas"][slot]
        d, tol = c.get("d_mm"), c.get("tol_mm")
        if d is None or tol is None:
            sin_us.append(f"casilla {slot} ({c['color']})")
        elif not P.TOL_MM_MIN <= int(tol) <= P.TOL_MM_MAX:
            raise ValueError(f"casilla {slot} ({c['color']}): tol_mm = {tol} fuera de {P.TOL_MM_MIN}–{P.TOL_MM_MAX} mm")
        picks.append((int(slot), c["color"], d, tol, c["scan"], c["pick_app"], c["pick"]))
    if sin_us:                                  # B4.4: sin calibración del ultrasonido no se arranca
        raise ValueError(f"falta la calibración del ultrasonido (d_mm/tol_mm) de: {', '.join(sin_us)} en {origen}. "
                         "Mídela con tools/calibrar_b3_2.py, comando 'us R|G|B'")
    pasos = []
    if modo == "paletizar":
        n = len(CELDAS_PALETIZAR)
        if len(patron) != n:
            raise ValueError(f"PALETIZAR necesita {n} posiciones (matriz {LADO_MATRIZ}x{LADO_MATRIZ}: "
                             f"celdas {', '.join(CELDAS_PALETIZAR)}); llegaron {len(patron)}")
        color_de = dict(zip(CELDAS_PALETIZAR, patron))       # letra i -> celda i (no cambia)
        for celda in ORDEN_COLOCACION_PALETIZAR:              # orden de los $STEP: 01, 00, 10, 11
            col = color_de[celda]
            if col != "-":
                cel = destino("celdas", celda)
                pasos.append(Paso(len(pasos), col, celda, cel["place_app"], cel["place"]))
    elif modo == "apilar":
        if len(patron) != NIVELES_TORRE:
            raise ValueError(f"APILAR necesita {NIVELES_TORRE} niveles (el primero es la base); llegaron {len(patron)}")
        if patron[0] == "-":
            raise ValueError("APILAR: falta la base (nivel 1)")
        if patron[1] == "-" and patron[2] != "-":
            raise ValueError("APILAR: el nivel 3 necesita el nivel 2")
        for n, col in enumerate(patron, start=1):
            if col != "-":
                celda = f"T{n}"
                cel = destino("torre", celda)
                pasos.append(Paso(len(pasos), col, celda, cel["place_app"], cel["place"]))
    else:
        raise ValueError("modo debe ser 'paletizar' o 'apilar'")
    if not pasos:
        raise ValueError("el patrón no tiene cubos")
    # Se validan todos los ángulos ANTES de empezar (no a mitad del trabajo): 0–180° del protocolo y,
    # si existe logs/calibracion_B3.2.json, los topes medidos de cada eje.
    limites = poses.get("_limites")
    for slot, _, _, _, *ps in picks:
        for nombre, pose in zip(("SCAN", "PICK_APP", "PICK"), ps):
            P.pose_a_campos(pose)
            _revisar_limites(f"casilla {slot} {nombre}", pose, limites)
    for paso in pasos:
        for nombre, pose in (("PLACE_APP", paso.place_app), ("PLACE", paso.place)):
            P.pose_a_campos(pose)
            _revisar_limites(f"{paso.celda} {nombre}", pose, limites)
    return Trabajo(modo, picks, pasos, int(poses.get("t_ms", 900)))


# ----------------------------------------------------------------------------- secuenciador
class Cancelado(Exception):
    pass


class FallaTrabajo(Exception):
    pass


class Secuenciador:
    """Envía un trabajo paso a paso sobre un transporte (MQTT, serie o memoria).

    Eventos para la interfaz (dict con 'tipo'):
      conexion{valor} · stat{estado,seq,vac} · inicio{total,modo} · fase{idx,fase} ·
      wait{idx,motivo:'NO_CUBE',casilla} / wait{idx,motivo:'COLOR',pedido,casillas} /
      wait{idx,motivo:'SENSOR',sensor:'US'|'COLOR'} · config{que,valor} ·
      done{idx,total,casilla} · aviso{texto} · error{texto} · fin{estado:'completo'|'cancelado'|'error'} ·
      log{dir:'TX'|'RX',linea}
    """

    def __init__(self, transporte, al_evento: Callable[[dict], None] | None = None,
                 auto_retry_s: float | None = None, archivo_log: Path | None = None):
        self.t = transporte
        self.al_evento = al_evento or (lambda e: None)
        self.auto_retry_s = auto_retry_s
        self._cola: "queue.Queue[P.Linea]" = queue.Queue()
        self._acks: set[int] = set()
        self._cv = threading.Condition()
        self._ultimo_stat = 0.0
        self._stat: tuple[str, int, int] | None = None
        self._sin_stat_avisado = False
        self._ultimo_ack = 0
        self._ultimo_seq_enviado = 0
        self._reset = False
        self._cancelar = threading.Event()
        self._pedido_retry = threading.Event()
        self._corriendo = threading.Event()
        self._seq = 0
        self._job = 0
        self._cfg: dict[str, tuple[int, str | None]] = {}   # D6: última respuesta $CFG por QUE (valor, error)
        self._errs: dict[int, str] = {}                     # M4: $EVT,SEQ,ERR,x por SEQ (para $MAN)
        self._man_lock = threading.Lock()                   # M4: un $MAN a la vez
        self._log_f = None
        if archivo_log:
            archivo_log.parent.mkdir(parents=True, exist_ok=True)
            self._log_f = open(archivo_log, "a", encoding="utf-8")
        self._t0 = time.monotonic()
        self.t.on_linea = self._al_recibir
        self.t.on_conexion = lambda v: self._emitir({"tipo": "conexion", "valor": v})

    # ------------------------------------------------------------------ utilidades
    def _emitir(self, e: dict) -> None:
        if self._log_f and e["tipo"] != "log":
            self._log_f.write(f"[{time.monotonic() - self._t0:8.3f}] EVENTO {e}\n")
            self._log_f.flush()
        try:
            self.al_evento(e)
        except Exception as ex:  # noqa: BLE001  la interfaz no debe tumbar el secuenciador
            print("error en al_evento:", ex)

    def _registrar(self, direccion: str, linea: str) -> None:
        if self._log_f:
            self._log_f.write(f"[{time.monotonic() - self._t0:8.3f}] {direccion}: {linea}\n")
            self._log_f.flush()
        self._emitir({"tipo": "log", "dir": direccion, "linea": linea})

    def _enviar(self, linea: str) -> None:
        self._registrar("TX", linea)
        self.t.enviar(linea)

    def _nuevo_seq(self) -> int:
        self._seq = 1 if self._seq >= SEQ_MAX else self._seq + 1
        return self._seq

    # ------------------------------------------------------------------ recepción (hilo del transporte)
    def _al_recibir(self, texto: str) -> None:
        self._registrar("RX", texto)
        l = P.parsear(texto)
        if l is None:
            return
        if not l.cs_ok:
            self._emitir({"tipo": "aviso", "texto": f"línea con checksum malo ignorada: {texto}"})
            return
        if l.cmd == "ACK":
            s = l.entero(0)
            if s is not None:
                with self._cv:
                    self._acks.add(s)
                    self._cv.notify_all()
        elif l.cmd == "STAT" and len(l.campos) >= 3:
            estado, s, vac = l.campos[0], l.entero(1), l.entero(2)
            if s is None:
                return
            self._ultimo_stat = time.monotonic()
            self._stat = (estado, s, vac or 0)
            if s == 0 and self._ultimo_ack > 0 and self._corriendo.is_set():
                self._reset = True
            self._emitir({"tipo": "stat", "estado": estado, "seq": s, "vac": vac or 0})
            self._cola.put(l)
        elif l.cmd == "EVT":
            if len(l.campos) >= 3 and l.campos[1] == "ERR" and l.entero(0) is not None:   # M4: errores de $MAN
                with self._cv:
                    self._errs[l.entero(0)] = l.campos[2]
                    self._cv.notify_all()
            self._cola.put(l)
        elif l.cmd == "CFG" and len(l.campos) >= 3:              # D6: respuesta a $SIM,BRAZO / $SIM,SENSOR
            error = l.campos[3] if l.campos[2] == "ERR" and len(l.campos) > 3 else None
            with self._cv:
                self._cfg[l.campos[0]] = (l.entero(1) or 0, error)
                self._cv.notify_all()

    # ------------------------------------------------------------------ envío con ACK
    def _enviar_con_ack(self, hacer_linea: Callable[[int], str], que: str) -> int:
        seq = self._nuevo_seq()
        linea = hacer_linea(seq)
        self._ultimo_seq_enviado = seq
        for intento in range(REINTENTOS + 1):
            if self._cancelar.is_set():
                raise Cancelado()
            if intento:
                self._emitir({"tipo": "aviso", "texto": f"sin ACK de {que} (SEQ {seq}): reintento {intento}/{REINTENTOS}"})
            self._enviar(linea)
            limite = time.monotonic() + T_ACK_S
            with self._cv:
                while seq not in self._acks:
                    resta = limite - time.monotonic()
                    if resta <= 0:
                        break
                    self._cv.wait(resta)
                if seq in self._acks:
                    self._ultimo_ack = seq
                    return seq
        raise FallaTrabajo(f"el brazo no respondió a {que} (SEQ {seq}) después de {REINTENTOS} reintentos")

    def _configurar(self, que: str, valor: int, obligatorio: bool) -> None:
        """D6: envía $SIM,QUE,valor y espera $CFG. Con 'obligatorio', un ERR o la falta de respuesta detienen el
        trabajo (por ejemplo, el brazo real sin $HOME). Sin 'obligatorio' solo se avisa."""
        explicacion = {"NOHOME": "los servos están sueltos: haz $HOME en la consola de la STM32 (COM16) con el brazo "
                                 "sostenido en vertical",
                       "NOSENSOR": "el sensor de color TCS34725 no responde (revisa PB8/PB9, VIN, GND)",
                       "OCUPADO": "la STM32 está ejecutando un paso (STOP primero)"}
        for intento in range(REINTENTOS + 1):
            if self._cancelar.is_set():
                raise Cancelado()
            with self._cv:
                self._cfg.pop(que, None)
            self._enviar(P.cmd_sim(que, valor))
            limite = time.monotonic() + T_ACK_S
            with self._cv:
                while que not in self._cfg and time.monotonic() < limite:
                    self._cv.wait(max(0.0, limite - time.monotonic()))
                r = self._cfg.get(que)
            if r is not None:
                vigente, error = r
                if error:
                    texto = f"la STM32 no aceptó $SIM,{que},{valor}: {error} ({explicacion.get(error, '')})"
                    if obligatorio:
                        raise FallaTrabajo(texto)
                    self._emitir({"tipo": "aviso", "texto": texto})
                else:
                    self._emitir({"tipo": "config", "que": que, "valor": vigente})
                return
        texto = f"la STM32 no respondió a $SIM,{que},{valor} (¿firmware anterior a B6?)"
        if obligatorio:
            raise FallaTrabajo(texto)
        self._emitir({"tipo": "aviso", "texto": texto})

    # ------------------------------------------------------------------ modo manual (M4)
    def manual(self, hacer_linea: Callable[[int], str], que: str, t_err_s: float = 0.5) -> str | None:
        """M4: envía un $MAN (hacer_linea(seq) -> línea) con el mismo SEQ y los mismos reintentos que $PICK, y
        espera t_err_s un posible $EVT,SEQ,ERR,x. Devuelve None (aceptado) o el código (FMT, RANGO, OCUPADO,
        NOHOME). FallaTrabajo si hay un trabajo en curso, no llega $STAT o no hay ACK. Bloquea (~0,1–5 s):
        la interfaz lo llama desde otro hilo. Queda en el registro (logs/interfaz_*.txt) como TX/RX."""
        if self._corriendo.is_set():
            raise FallaTrabajo("hay un trabajo en curso: el modo manual está desactivado")
        with self._man_lock:
            limite = time.monotonic() + T_STAT_S          # recién conectado: esperar el primer $STAT
            while self._stat is None and time.monotonic() < limite:
                time.sleep(0.05)
            with self._cv:
                st = self._stat
            if st is None or time.monotonic() - self._ultimo_stat > T_STAT_S:
                raise FallaTrabajo("no llega $STAT del brazo: revisa que la ESP32 esté online y la STM32 encendida")
            if st[1] >= self._seq:                       # el próximo SEQ debe ser distinto al último de la STM32
                self._seq = st[1] if st[1] < SEQ_MAX else 0
            self._cancelar.clear()                       # sin trabajo en curso: un STOP viejo no aplica aquí
            try:
                seq = self._enviar_con_ack(hacer_linea, que)
            except Cancelado:
                raise FallaTrabajo(f"{que}: cancelado") from None
            limite = time.monotonic() + t_err_s
            with self._cv:
                while seq not in self._errs and time.monotonic() < limite:
                    self._cv.wait(max(0.0, limite - time.monotonic()))
                return self._errs.pop(seq, None)

    # ------------------------------------------------------------------ control desde la interfaz
    def corregido(self) -> None:
        """Botón 'Corrección hecha'."""
        self._pedido_retry.set()

    def cancelar(self) -> None:
        """Botón 'Cancelar trabajo' / STOP."""
        self._cancelar.set()

    def iniciar(self, trabajo: Trabajo) -> threading.Thread:
        """Ejecuta el trabajo en otro hilo (para la interfaz)."""
        h = threading.Thread(target=self.ejecutar, args=(trabajo,), daemon=True)
        h.start()
        return h

    # ------------------------------------------------------------------ trabajo completo
    def ejecutar(self, trabajo: Trabajo) -> dict:
        self._cancelar.clear()
        self._reset = False
        self._ultimo_ack = 0          # la detección de reinicio vale desde el primer ACK de ESTE trabajo
        self._stat = None             # se exige un STAT nuevo para empezar
        self._corriendo.set()
        self._job += 1
        resultado = {"estado": "error", "dones": [], "avisos": []}
        try:
            self._esperar_primer_stat()
            if trabajo.brazo_real:                                  # D6: el brazo se mueve de verdad
                self._configurar("BRAZO", 1, obligatorio=True)
                self._configurar("SENSOR", 1, obligatorio=True)
            elif trabajo.brazo_real is False:                       # garantiza que NO se mueve
                self._configurar("BRAZO", 0, obligatorio=False)
            if trabajo.usar_us is False:                            # US0: HC-SR04 dañado -> decide el color
                self._configurar("US", 0, obligatorio=True)
            elif trabajo.usar_us:
                self._configurar("US", 1, obligatorio=False)
            self._emitir({"tipo": "inicio", "total": len(trabajo.pasos), "modo": trabajo.modo})
            for slot, color, d_mm, tol_mm, scan, pick_app, pick in trabajo.picks:
                self._enviar_con_ack(lambda s: P.cmd_pick(s, slot, color, d_mm, tol_mm, scan, pick_app, pick),
                                     f"PICK casilla {slot}")
            total = len(trabajo.pasos)
            for paso in trabajo.pasos:
                seq = self._enviar_con_ack(
                    lambda s: P.cmd_step(s, self._job, paso.idx, total, paso.color, paso.celda,
                                         trabajo.t_ms, paso.place_app, paso.place),
                    f"STEP {paso.idx + 1}/{total}")
                casilla = self._esperar_done(seq, paso.idx)
                resultado["dones"].append((paso.idx, casilla))
                self._emitir({"tipo": "done", "idx": paso.idx, "total": total, "casilla": casilla})
            resultado["estado"] = "completo"
        except Cancelado:
            self._enviar(P.STOP)
            resultado["estado"] = "cancelado"
        except FallaTrabajo as e:
            self._emitir({"tipo": "error", "texto": str(e)})
            resultado["error"] = str(e)
        except Exception as e:  # noqa: BLE001  error de programa: se informa y se detiene el brazo
            try:
                self._enviar(P.STOP)
            except Exception:  # noqa: BLE001
                pass
            self._emitir({"tipo": "error", "texto": f"error interno del secuenciador: {e!r}"})
            resultado["error"] = repr(e)
        finally:
            self._corriendo.clear()
            self._emitir({"tipo": "fin", "estado": resultado["estado"]})
        return resultado

    def _esperar_primer_stat(self) -> None:
        limite = time.monotonic() + T_STAT_S
        while self._stat is None:
            if self._cancelar.is_set():
                raise Cancelado()
            if time.monotonic() > limite:
                raise FallaTrabajo("no llega $STAT del brazo: revisa que la ESP32 esté online y la STM32 encendida")
            time.sleep(0.05)
        _, s, _ = self._stat
        self._seq = s if s < SEQ_MAX else 0        # el próximo SEQ será distinto al último que conoce la STM32

    def _vigilar(self) -> None:
        if self._reset:
            raise FallaTrabajo("la STM32 se reinició a mitad del trabajo (STAT con SEQ 0). "
                               "Revisa el brazo (¿cubo en la ventosa?) y empieza el trabajo de nuevo")
        if self._ultimo_stat and time.monotonic() - self._ultimo_stat > T_STAT_S:
            if not self._sin_stat_avisado:
                self._sin_stat_avisado = True
                self._emitir({"tipo": "aviso", "texto": f"sin comunicación con el brazo (más de {T_STAT_S:.0f} s sin STAT)"})
        elif self._sin_stat_avisado:
            self._sin_stat_avisado = False
            self._emitir({"tipo": "aviso", "texto": "comunicación recuperada"})

    def _esperar_done(self, seq_paso: int, idx: int) -> int:
        en_espera = False
        t_wait = 0.0
        while True:
            if self._cancelar.is_set():
                raise Cancelado()
            self._vigilar()
            if en_espera and (self._pedido_retry.is_set() or
                              (self.auto_retry_s is not None and time.monotonic() - t_wait >= self.auto_retry_s)):
                self._pedido_retry.clear()
                en_espera = False
                self._enviar_con_ack(P.cmd_retry, "RETRY")
            try:
                l = self._cola.get(timeout=0.1)
            except queue.Empty:
                continue
            if l.cmd == "STAT":
                estado, s = l.campos[0], l.entero(1) or 0
                # DONE perdido: la STM32 ya está en IDLE con el SEQ de este paso (o de un RETRY posterior)
                if estado == "IDLE" and seq_paso <= s <= self._ultimo_seq_enviado and not en_espera:
                    self._emitir({"tipo": "aviso", "texto": f"no llegó el DONE del paso {idx + 1}; el STAT confirma que terminó"})
                    return 0
                continue
            if l.entero(0) != seq_paso or len(l.campos) < 2:
                continue                                        # evento de otro paso (viejo o repetido)
            tipo = l.campos[1]
            if tipo == "FASE" and len(l.campos) >= 3:
                self._emitir({"tipo": "fase", "idx": idx, "fase": l.campos[2]})
            elif tipo == "LEYENDO" and len(l.campos) >= 3:              # B4.2
                self._emitir({"tipo": "leyendo", "idx": idx, "casilla": l.entero(2)})
            elif tipo == "LEIDO" and len(l.campos) >= 4:                # B4.2
                self._emitir({"tipo": "leido", "idx": idx, "casilla": l.entero(2), "color": l.campos[3]})
            elif tipo == "WAIT" and len(l.campos) >= 4:
                if en_espera:
                    continue                                    # mismo WAIT repetido
                en_espera, t_wait = True, time.monotonic()
                self._pedido_retry.clear()
                if l.campos[2] == "NO_CUBE":
                    self._emitir({"tipo": "wait", "idx": idx, "motivo": "NO_CUBE", "casilla": l.entero(3)})
                elif l.campos[2] == "SENSOR":                   # D6: US (ultrasonido) o COLOR (TCS34725)
                    self._emitir({"tipo": "wait", "idx": idx, "motivo": "SENSOR", "sensor": l.campos[3]})
                else:
                    self._emitir({"tipo": "wait", "idx": idx, "motivo": "COLOR", "pedido": l.campos[3],
                                  "casillas": l.campos[4:7]})
            elif tipo == "DONE":
                return l.entero(2) or 0
            elif tipo == "ERR":
                codigo = l.campos[2] if len(l.campos) > 2 else "?"
                explicacion = {"NOPICK": "la STM32 no tiene configuradas las casillas (¿se reinició?)",
                               "FMT": "la línea tiene campos de más o de menos",
                               "RANGO": "algún ángulo está fuera de los límites",
                               "OCUPADO": "la STM32 todavía estaba ejecutando otro paso (o la bomba sigue "
                                          "encendida tras un STOP: suelta el cubo con $VAC,0,1 en la consola)",
                               "NOHOME": "brazo real con servos sueltos: $HOME en la consola de la STM32"}.get(codigo, "")
                raise FallaTrabajo(f"el brazo rechazó el paso {idx + 1}: ERR {codigo} {explicacion}".strip())


# ----------------------------------------------------------------------------- terminal
NOMBRE_COLOR = {"R": "ROJO", "G": "VERDE", "B": "AZUL", "?": "sin leer", "-": "vacía", "N": "sin cubo",
                "X": "no identificado"}


TEXTO_SENSOR = {"US": "el ultrasonido no responde (sin eco): revisa el HC-SR04 (TRIG PB12, ECHO PB13, 5 V, GND)",
                "COLOR": "el sensor de color no responde: revisa el TCS34725 (SCL PB8, SDA PB9, VIN, GND)"}


def texto_evento(e: dict) -> str | None:
    t = e["tipo"]
    if t == "inicio":
        return f"Trabajo {e['modo'].upper()}: {e['total']} cubo(s)"
    if t == "fase":
        return f"  paso {e['idx'] + 1}: {e['fase']}"
    if t == "leyendo":
        return f"  paso {e['idx'] + 1}: leyendo el color de la casilla {e['casilla']}..."
    if t == "leido":
        return f"  paso {e['idx'] + 1}: casilla {e['casilla']} = {NOMBRE_COLOR.get(e['color'], e['color'])}"
    if t == "done":
        return f"  [OK] cubo {e['idx'] + 1} de {e['total']} colocado (casilla {e['casilla'] or '?'})"
    if t == "wait":
        if e["motivo"] == "NO_CUBE":
            return f"  [STANDBY] falta el cubo en la casilla {e['casilla']}"
        if e["motivo"] == "SENSOR":
            return f"  [STANDBY] {TEXTO_SENSOR.get(e['sensor'], e['sensor'])}"
        det = ", ".join(f"{i}={NOMBRE_COLOR.get(c, c)}" for i, c in enumerate(e["casillas"], start=1))
        return f"  [STANDBY] no se encontró {NOMBRE_COLOR.get(e['pedido'])}: {det}"
    if t in ("aviso", "error"):
        return f"  [{t.upper()}] {e['texto']}"
    if t == "conexion":
        return f"  brazo {e['valor']}"
    if t == "config":
        return f"  STM32: {e['que']} = {'REAL' if e['valor'] else 'simulado'}"
    if t == "fin":
        return f"Fin del trabajo: {e['estado']}"
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--host", help="broker MQTT (IP de la PC o localhost)")
    g.add_argument("--serie", help="puerto serie si la PC va por cable a la STM32 (ej. COM16)")
    ap.add_argument("--modo", required=True, choices=["paletizar", "apilar"])
    ap.add_argument("--patron", required=True,
                    help="PALETIZAR: 4 letras R/G/B/- (celdas 00,01,10,11). APILAR: 3 letras desde la base")
    ap.add_argument("--poses", default=None,
                    help="archivo de poses (por defecto pc/poses_calibradas.json si existe; si no, pc/poses.json)")
    ap.add_argument("--auto-retry", type=float, default=None, help="segundos para responder 'Corrección hecha' solo")
    ap.add_argument("--brazo-real", action="store_true",
                    help="envía $SIM,BRAZO,1 y $SIM,SENSOR,1 al empezar: EL BRAZO SE MUEVE (requiere $HOME en la consola). "
                         "Sin esta opción se envía $SIM,BRAZO,0")
    ap.add_argument("--ver-lineas", action="store_true", help="muestra cada línea TX/RX")
    ap.add_argument("--t-ms", type=int, default=None, help="duración de cada paso en ms (reemplaza la de poses.json; p. ej. 3000 para tener tiempo de provocar fallas a mano)")
    a = ap.parse_args()

    poses = cargar_poses(Path(a.poses) if a.poses else None)
    if a.t_ms is not None:
        poses["t_ms"] = a.t_ms
    try:
        trabajo = armar_trabajo(a.modo, a.patron, poses)
        trabajo.brazo_real = a.brazo_real
    except ValueError as e:
        print(f"Trabajo no válido ({poses['_origen']}): {e}")
        return 2
    print(f"Poses: {poses['_origen']} · límites por eje: "
          f"{'logs/calibracion_B3.2.json' if poses.get('_limites') else 'sin archivo (solo 0–180°)'}")
    from transporte import TransporteMQTT, TransporteSerie
    t = TransporteSerie(a.serie) if a.serie else TransporteMQTT(a.host or "localhost", rol="pc")
    log = RAIZ / "logs" / f"secuenciador_{dt.datetime.now():%Y%m%d_%H%M%S}.txt"

    sec_ref: list[Secuenciador] = []

    def al_evento(e: dict) -> None:
        if e["tipo"] == "log":
            if a.ver_lineas:
                print(f"    {e['dir']}: {e['linea']}")
            return
        txt = texto_evento(e)
        if txt:
            print(txt, flush=True)
        if e["tipo"] == "wait" and a.auto_retry is None:
            print("  -> Corrige y presiona Enter = 'Corrección hecha'   (escribe c + Enter para cancelar)", flush=True)

    sec = Secuenciador(t, al_evento, auto_retry_s=a.auto_retry, archivo_log=log)
    sec_ref.append(sec)
    try:
        t.iniciar()
    except Exception as e:  # noqa: BLE001
        print(f"No se pudo abrir la conexión: {e}")
        return 2

    def teclado() -> None:
        for linea in sys.stdin:
            if linea.strip().lower() == "c":
                sec.cancelar()
            else:
                sec.corregido()

    threading.Thread(target=teclado, daemon=True).start()
    try:
        r = sec.ejecutar(trabajo)
    except KeyboardInterrupt:
        sec.cancelar()
        r = {"estado": "cancelado"}
    finally:
        time.sleep(0.3)
        t.cerrar()
    print(f"Log: {log}")
    return 0 if r["estado"] == "completo" else 1


if __name__ == "__main__":
    raise SystemExit(main())
