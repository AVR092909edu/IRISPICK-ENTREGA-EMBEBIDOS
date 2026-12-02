"""calibrar_b3_2.py — B3.2 / B3.4: límites de cada eje y mapa de poses EN EL BRAZO, paso a paso.

Parte 1 (B3.2, límites): mueve UN eje a la vez con $J (rampa a 30°/s del interpolador B3.3), en pasos
pequeños, y anota los topes mecánicos reales -> logs/calibracion_B3.2.json y la tabla para actuadores.c.
Parte 2 (B3.4, poses): mueve varios ejes a la vez con una TRAMA, maneja el vacío y guarda poses con
nombre en pc/poses_calibradas.json.

Plan de poses (9 nov 2026):
  - Depósito PALETIZAR = matriz 2x2 (4 celdas; antes 3x3). APILAR sigue siendo torre de 3.
  - REPOSO = pose vertical del $HOME (1500,1500,500,1500,1500 µs = J1 90, J2 90, J3 0, J4 90, J5 90
    en nuestra convención 0–180°). Solo al inicio, al final y en standby. J3 vertical =
    0° = 500 µs (antes 180° = 2500 µs: con 2500 el brazo se iba hacia abajo).
  - TRANSPORTE: J2..J5 fijos y solo gira J1 (la PC pone J1 según la casilla o la celda). Entre cubos el
    brazo se queda en transporte, no vuelve a reposo.
  - El COLOR se lee en la pose de PICK (con la ventosa apoyada, el sensor queda a ~1 cm del cubo):
    no hay poses de lectura aparte.

Convenciones: nuestra = 0–180° con 0° = 500 µs y 180° = 2500 µs en los 5 ejes. Robótica: J1, J2, J4, J5
en −90…+90 (robótica = nuestra − 90); J3 en 0…180 (igual a la nuestra).

ANTES DE EMPEZAR (seguridad):
  - Firmware con la HOME nueva (J3 = 0° = 500 µs) cargado. Brazo en la POSE VERTICAL (J3 recto, 0°)
    y una persona SOSTENIÉNDOLO: el $HOME energiza los 5 ejes de golpe en esa pose.
  - Rieles de 6 V (J1–J3) y 5 V (J4–J5, bomba, válvula) encendidos, GND común con la Black Pill.
  - Mano cerca del interruptor de la fuente. En la consola: 'stop' congela, 'off' suelta todo.

Uso:
    python tools/calibrar_b3_2.py [--puerto COM16]
Toda la sesión (lo escrito, lo impreso y lo que contesta la placa) se agrega a logs/B3.2_consola.txt.
En pantalla no sale el volcado del '?' que la herramienta usa por dentro (USART1/USART2/FSM/PWM/COLOR/CAL,
'# pines (PCB v3)' y '# US medidas='):
solo los avisos '!!', '# MOVE', '# movimiento terminado', las respuestas del vacío y la trama final.
Si existe logs/calibracion_B3.2.json, sus límites se cargan al empezar.

Comandos (escribe y Enter; '?' o 'ayuda' muestra esta lista):
  Básicos
    home            HOME: energiza la pose vertical (1500 1500 500 1500 1500 µs). SIEMPRE lo primero
    stop            congela el movimiento SIN soltar el cubo (desde B6/D5 el $STOP del firmware ya no
                    apaga la bomba; igual se reenvía $VAC,1,0 por si la placa tiene un firmware anterior)
    off             suelta los 5 servos y apaga bomba y válvula (el cubo CAE)
    salir
  Límites (B3.2)
    1 .. 5          elige el eje (J1 base, J2 hombro, J3 codo, J4 pitch, J5 rotación)
    +  /  -         mueve el eje elegido 5° (para buscar el tope rápido)
    ++ /  --        mueve 1° (para acercarse al tope con cuidado)
    a 120           lleva el eje elegido a 120,0° (con rampa)
    min / max       anota la posición actual como límite inferior / superior del eje
    ver             muestra los límites anotados
    guardar         escribe logs/calibracion_B3.2.json y la tabla para actuadores.c
  Trama (varios ejes a la vez)
    J1=90 J2=85 J3=120 J4=60 J5=90 B=1 V=0
                    espacios o comas; mayúsculas o minúsculas; también BOMBA= y VALVULA=. Grados de
                    nuestra convención (0–180, decimales con punto). Los ejes que no vienen se quedan.
                    Un solo $MOVE, t = mayor diferencia / 30°/s (mínimo 500 ms). B y V se aplican
                    cuando el brazo quedó quieto ("llego y agarro"). Fuera de 0–180 o de min/max: no
                    mueve nada. Después imprime la trama completa para copiar y editar.
  Vacío
    vac 1 0         $VAC,bomba,valvula
    g               agarrar: bomba ON, válvula cerrada
    s               soltar como la FSM: bomba OFF + válvula ON 800 ms + válvula OFF
                    Con la bomba encendida todo sigue permitido; el prompt muestra [VAC ON].
  Poses (pc/poses_calibradas.json)
    pose NOMBRE     guarda la pose actual (lee los CCR reales con "?"; si ya existe pide confirmación)
    ir NOMBRE       va a esa pose con un $MOVE
    poses           lista las guardadas y las que faltan de: home, transporte, rec_R_pick, rec_G_pick,
                    rec_B_pick, celda1_dep..celda4_dep, torre1_dep, torre2_dep, torre3_dep
                    Celdas de PALETIZAR (matriz 2x2, vistas DESDE EL OPERARIO, por filas):
                        celda1 = 00 (fila 0, col 0)   celda2 = 01 (fila 0, col 1)
                        celda3 = 10 (fila 1, col 0)   celda4 = 11 (fila 1, col 1)
                    Torre de APILAR: torre1 = nivel de la base, torre2 = encima, torre3 = arriba.
                    rec_X_pick = ventosa apoyada sobre el cubo X en su casilla (ahí también se lee
                    el color). La PC arma SCAN y PLACE_APP con 'transporte' + el J1 de cada pose.
    borrar NOMBRE
    t               a transporte dejando J1 donde está (J2..J5 de la pose "transporte")
    t NOMBRE        a transporte con el J1 de la pose NOMBRE (ej.: t celda3_dep)
  Ultrasonido (B4.4, 11 nov: la ventana sale de muestras, como el color)
    us R|G|B        calibra el HC-SR04 en la casilla del color (exige las poses transporte y rec_X_pick):
                    a) va a transporte (J2..J5) y luego gira SOLO J1 al de rec_X_pick
                    b) "PON el cubo" -> 20 x $US; "QUITA el cubo" -> 20 x $US (cada $US = mediana de 5
                       lecturas, lo mismo que compara la FSM)
                    c) d_mm = mediana con cubo; disp = rango intercuartil con cubo; vacio_mm = mediana sin
                       cubo o "lejos" (eco largo: nada delante; antes "sin_eco", se acepta al leer);
                       tol_mm = max(3*disp, 10) y <= |vacio_mm - d_mm| / 2. Si sin cubo la mayoría es
                       "sin pulso" (sensor caído) no guarda
                       Si |vacio_mm - d_mm| < 20 mm: "NO SE DISTINGUE" y no guarda
                    d) 10 x $US con cubo en postura de REPOSO (mismo J1): avisa si difiere más que tol_mm
                       (la FSM mide la primera casilla del trabajo en reposo)
                    e) validación en transporte: 5 con cubo y 5 sin cubo en el orden que pide, decididas
                       como la FSM (2 medianas seguidas en d_mm ± tol_mm). Solo con 10/10 guarda:
                    f) pc/poses_calibradas.json -> "casillas": {"R": {d_mm, tol_mm, vacio_mm, fecha,
                       muestras_con, muestras_sin}} y todo el detalle en logs/calibracion_US_B4.json
                    El secuenciador usa d_mm/tol_mm de ahí ($PICK,...,D_MM,TOL_MM,...): sin ellos no arranca.
  Ciclo de ejemplo: ir rec_R_pick, g, t, t celda1_dep, ir celda1_dep, s, t
  Torre: ir rec_G_pick, g, t, t torre1_dep, ir torre1_dep, s, t   (torre2/torre3 = niveles de encima)

Regla: al acercarte a un tope usa pasos de 1°. Si el servo ZUMBA o se calienta quieto, está empujando
contra la mecánica: retrocede 2–3° y anota ahí el límite.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import re
import statistics
import sys
import threading
import time
from pathlib import Path
from typing import Callable

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")

RAIZ = Path(__file__).resolve().parent.parent
SALIDA = RAIZ / "logs" / "calibracion_B3.2.json"
CONSOLA_TXT = RAIZ / "logs" / "B3.2_consola.txt"
POSES_JSON = RAIZ / "pc" / "poses_calibradas.json"
NOMBRES = ["J1 base", "J2 hombro", "J3 codo", "J4 pitch", "J5 rot"]
VERTICAL_DEG = [90.0, 90.0, 0.0, 90.0, 90.0]
VEL_TRAMA = 30.0            # °/s para calcular el t_ms del $MOVE
T_MIN_MS = 500
POSES_ESPERADAS = ["home", "transporte", "rec_R_pick", "rec_G_pick", "rec_B_pick",
                   "celda1_dep", "celda2_dep", "celda3_dep", "celda4_dep",
                   "torre1_dep", "torre2_dep", "torre3_dep"]
US_JSON = RAIZ / "logs" / "calibracion_US_B4.json"   # B4.4: detalle de la calibración del ultrasonido
US_MUESTRAS = 20            # $US con cubo y otros 20 sin cubo (cada $US = mediana de 5 lecturas)
US_MUESTRAS_REPOSO = 10
US_VALIDAR = "CSSCSCCSCS"   # orden de la validación: C = con cubo, S = sin cubo (5 y 5)
US_TOL_PISO = 10            # tol_mm = max(3*disp, 10)
US_SEPARACION_MIN = 20      # |vacio_mm - d_mm| menor que esto: no se distingue
US_TOL_FW = (5, 300)        # lo que acepta el firmware en $PICK (fuera -> ERR,RANGO)
US_SEGUIDAS, US_MAX_MEDIANAS = 2, 3     # igual que fsm.c (D4)
US_SIN_PULSO, US_LEJOS, US_CERCA = -1, -2, -3   # igual que us.h (B4.4)


def texto_us(mm: int) -> str:
    return str(mm) if mm >= 0 else {US_SIN_PULSO: "sin_pulso", US_LEJOS: "lejos", US_CERCA: "cerca"}.get(mm, "?")


def vacio_normalizado(v):
    """vacio_mm del JSON: mm, "lejos" o el nombre viejo "sin_eco" (antes de B4.4 'sin eco' = 'lejos')."""
    return "lejos" if v in ("sin_eco", "lejos") else v
# Líneas del volcado de '?' (la herramienta lo usa por dentro para leer los PWM): no se muestran en
# pantalla, pero van completas a logs/B3.2_consola.txt.
OCULTAS = ("# USART1", "# USART2", "# FSM", "# PWM", "# COLOR", "# CAL",
           "# pines (PCB v3)", "# US medidas=")            # B6: también los pines y el contador del ultrasonido
AYUDA = __doc__.split("Comandos (")[1].split("\nRegla:")[0]
AYUDA = "Comandos (" + AYUDA


def us_a_deg(us: int) -> float:
    return (us - 500) * 180.0 / 2000.0


def deg_a_us(deg: float) -> int:
    return round(500 + deg * 2000.0 / 180.0)


def deg_robotica(deg: list[float]) -> list[float]:
    """J1, J2, J4, J5: robótica = nuestra − 90; J3 igual."""
    return [round(d if i == 2 else d - 90.0, 1) for i, d in enumerate(deg)]


# ----------------------------------------------------------------------------- registro
class Registro:
    """Imprime y copia todo a logs/B3.2_consola.txt."""

    def __init__(self, ruta: Path | None):
        self.f = None
        if ruta:
            ruta.parent.mkdir(exist_ok=True)
            self.f = open(ruta, "a", encoding="utf-8")
            self.f.write(f"\n===== sesión {dt.datetime.now():%Y-%m-%d %H:%M:%S} =====\n")

    def escribir(self, texto: str) -> None:
        if self.f:
            self.f.write(texto + "\n")
            self.f.flush()

    def __call__(self, texto: str = "") -> None:
        print(texto)
        self.escribir(texto)

    def cerrar(self) -> None:
        if self.f:
            self.f.close()


# ----------------------------------------------------------------------------- puerto
class Consola:
    def __init__(self, s, reg: Registro, k_tiempo: float = 1.0):
        self.s = s                      # serial.Serial o un objeto con read()/write()
        self.reg = reg
        self.k = k_tiempo               # factor de las esperas (las pruebas sin placa lo achican)
        self.lineas: list[str] = []
        self.lock = threading.Lock()
        self.vivo = True
        self.bomba = 0
        self.valvula = 0
        threading.Thread(target=self._leer, daemon=True).start()

    def _leer(self) -> None:
        resto = b""
        while self.vivo:
            try:
                d = self.s.read(4096)
            except Exception:
                return
            if d:
                resto += d
                while b"\n" in resto:
                    l, resto = resto.split(b"\n", 1)
                    texto = l.decode("ascii", errors="replace").rstrip("\r")
                    with self.lock:
                        self.lineas.append(texto)
                    if not texto.startswith("$STAT"):
                        self.reg.escribir(f"   << {texto}")

    def enviar(self, texto: str, espera: float = 0.3, mostrar: bool = True) -> list[str]:
        with self.lock:
            i = len(self.lineas)
        self.reg.escribir(f"   >> {texto}")
        self.s.write((texto + "\n").encode("ascii"))
        time.sleep(espera * self.k)
        with self.lock:
            nuevas = [x for x in self.lineas[i:] if not x.startswith("$STAT")]
        if mostrar:
            for x in nuevas:
                if x.startswith(("#", "!!")) and not x.startswith(OCULTAS):
                    print(f"   {x}")
        return nuevas

    def pwm(self):
        """-> (lista de 5 µs, moviendo). Actualiza también bomba/válvula."""
        for x in reversed(self.enviar("?", 0.4)):
            m = re.search(r"# PWM J1=(\d+) J2=(\d+) J3=(\d+) J4=(\d+) J5=(\d+)(?: BOMBA=(\d+) VALVULA=(\d+))?.*mov=(SI|NO)", x)
            if m:
                if m.group(6) is not None:
                    self.bomba = int(int(m.group(6)) > 1500)
                    self.valvula = int(int(m.group(7)) > 1500)
                return [int(v) for v in m.groups()[:5]], m.group(8) == "SI"
        return None, False

    def esperar_quieto(self, max_s: float = 15.0):
        fin = time.time() + max_s
        while time.time() < fin:
            v, mov = self.pwm()
            if v and not mov:
                return v
            time.sleep(0.2 * self.k)
        return self.pwm()[0]

    def vac(self, b: int, v: int) -> None:
        self.enviar(f"$VAC,{b},{v}", 0.2)
        self.bomba, self.valvula = b, v

    def medir_us(self, max_s: float = 2.0):
        """Un $US -> (lecturas, mediana). lecturas = 5 valores (mm, 'lejos', 'cerca' o 'sin_pulso');
        mediana = mm o US_SIN_PULSO (-1) / US_LEJOS (-2) / US_CERCA (-3), como us.c (B4.4).
        RuntimeError si la placa no contesta."""
        for _ in range(3):
            with self.lock:
                i = len(self.lineas)
            self.enviar("$US", 0.0, mostrar=False)
            fin = time.time() + max_s
            ocupado = False
            while time.time() < fin and not ocupado:
                with self.lock:
                    nuevas = self.lineas[i:]
                for x in nuevas:
                    if x.startswith("# US lecturas:"):
                        izq, _, der = x.split(":", 1)[1].partition("|")
                        lect = [int(t) if t.lstrip("-").isdigit() else t for t in izq.split()]
                        m = re.search(r"mediana (\d+) mm", der)
                        if m:
                            return lect, int(m.group(1))
                        der = der.strip()
                        return lect, (US_SIN_PULSO if der.startswith("sin pulso")
                                      else US_CERCA if der.startswith("cerca") else US_LEJOS)
                    if x.startswith("!! US"):
                        ocupado = True              # la FSM está midiendo o la línea se rechazó: otra vez
                time.sleep(0.02)
            time.sleep(0.3 * self.k)
        raise RuntimeError("la placa no contestó a $US")


# ----------------------------------------------------------------------------- ultrasonido (B4.4)
def analizar_us(con: list[int], sin: list[int]) -> dict:
    """Medianas de $US con y sin cubo (mm; < 0 = lejos, cerca o sin pulso) -> d_mm, disp_mm, vacio_mm, tol_mm.
    'ok' = False con 'motivo' si no sirve (no se guarda)."""
    vc = sorted(x for x in con if x >= 0)
    vs = sorted(x for x in sin if x >= 0)
    r: dict = {"validas_con": len(vc), "validas_sin": len(vs)}
    if len(vc) < max(4, len(con) / 2):
        r.update(ok=False, motivo=f"con el cubo solo {len(vc)} de {len(con)} medidas tienen eco: "
                                  "revisa apuntado del sensor")
        return r
    d = statistics.median(vc)
    q1, _, q3 = statistics.quantiles(vc, n=4, method="inclusive")
    disp = q3 - q1                                         # rango intercuartil: no lo mueve un eco suelto
    tol = max(3 * disp, US_TOL_PISO)
    r.update(d_mm=int(round(d)), disp_mm=round(disp, 1))
    if vs and len(vs) >= len(sin) / 2:
        vacio = statistics.median(vs)
        sep = abs(vacio - d)
        r.update(vacio_mm=int(round(vacio)), separacion_mm=round(sep, 1))
        if sep < US_SEPARACION_MIN:
            r.update(ok=False, motivo=f"NO SE DISTINGUE: con cubo {d:.0f} mm y sin cubo {vacio:.0f} mm "
                                      f"(diferencia {sep:.0f} < {US_SEPARACION_MIN} mm): revisa apuntado del sensor")
            return r
        tol = min(tol, sep / 2)                            # la ventana no alcanza al fondo
    elif 2 * sum(x == US_SIN_PULSO for x in sin) > len(sin):
        r.update(ok=False, motivo="sin cubo el sensor casi nunca dio pulso (sensor caído o desconectado): "
                                  "revisa TRIG=PB12, ECHO=PB13, 5 V y GND")
        return r
    else:
        r["vacio_mm"] = "lejos"                            # sin cubo: eco largo, nada delante -> cualquier mm = cubo
    r.update(ok=True, motivo="", tol_mm=int(min(max(round(tol), US_TOL_FW[0]), US_TOL_FW[1])))
    return r


def decidir_us(medir: Callable[[], int], d_mm: int, tol_mm: int) -> tuple[str, list[int]]:
    """Igual que fsm.c (D4): 2 medianas seguidas en d_mm ± tol_mm = 'cubo'; 2 seguidas fuera o 3 en total =
    'vacio' (lejos y cerca cuentan como fuera); sin pulso = 'sin_pulso' (la FSM daría WAIT,SENSOR,US)."""
    bien = mal = 0
    vistas: list[int] = []
    while True:
        mm = medir()
        vistas.append(mm)
        if mm == US_SIN_PULSO:
            return "sin_pulso", vistas
        if mm >= 0 and abs(mm - d_mm) <= tol_mm:
            bien, mal = bien + 1, 0
        else:
            mal, bien = mal + 1, 0
        if bien >= US_SEGUIDAS:
            return "cubo", vistas
        if mal >= US_SEGUIDAS or len(vistas) >= US_MAX_MEDIANAS:
            return "vacio", vistas


# ----------------------------------------------------------------------------- trama
_CLAVES = {"J1": 0, "J2": 1, "J3": 2, "J4": 3, "J5": 4, "B": "B", "BOMBA": "B", "V": "V", "VALVULA": "V"}


def leer_trama(texto: str) -> dict:
    """'J1=90 J2=85,b=1' -> {0: 90.0, 1: 85.0, 'B': 1}. ValueError con el motivo si algo no sirve."""
    res: dict = {}
    for tok in re.split(r"[\s,]+", texto.strip()):
        if not tok:
            continue
        if "=" not in tok:
            raise ValueError(f"'{tok}' no es CLAVE=VALOR")
        k, val = tok.split("=", 1)
        k = k.strip().upper().replace("Á", "A")
        if k not in _CLAVES:
            raise ValueError(f"clave desconocida '{k}' (J1..J5, B/BOMBA, V/VALVULA)")
        try:
            num = float(val)
        except ValueError:
            raise ValueError(f"'{val}' no es un número en {k}") from None
        dest = _CLAVES[k]
        if dest in ("B", "V"):
            if num not in (0, 1):
                raise ValueError(f"{k} solo acepta 0 o 1")
            res[dest] = int(num)
        else:
            res[dest] = num
    if not res:
        raise ValueError("trama vacía")
    return res


def fmt_trama(us: list[int], b: int, v: int) -> str:
    deg = [us_a_deg(x) for x in us]
    ejes = " ".join(f"J{i + 1}={d:.1f}" for i, d in enumerate(deg))
    return f"{ejes} B={b} V={v}   ({' '.join(str(x) for x in us)} µs)"


# ----------------------------------------------------------------------------- sesión
class Sesion:
    def __init__(self, c: Consola, reg: Registro, preguntar: Callable[[str], str] = input,
                 poses_json: Path = POSES_JSON, salida_lim: Path = SALIDA, us_json: Path = US_JSON):
        self.c = c
        self.p = reg
        self.preguntar = preguntar
        self.poses_json = poses_json
        self.salida_lim = salida_lim
        self.us_json = us_json
        self.eje = 1
        self.lim: dict[int, dict[str, float]] = {i: {} for i in range(1, 6)}
        self.historial: list[str] = []
        self._cargar_limites()

    # --------------------------------------------------------------- utilidades
    def _cargar_limites(self) -> None:
        if not self.salida_lim.exists():
            return
        try:
            d = json.loads(self.salida_lim.read_text(encoding="utf-8"))
            for i in range(1, 6):
                e = d.get("ejes", {}).get(NOMBRES[i - 1], {})
                for k in ("min", "max"):
                    if e.get(f"{k}_deg") is not None:
                        self.lim[i][k] = float(e[f"{k}_deg"])
            self.p(f"   límites cargados de {self.salida_lim.name} ({d.get('fecha', '?')})")
        except (OSError, ValueError) as e:
            self.p(f"   no se pudo leer {self.salida_lim.name}: {e}")

    def prompt(self) -> str:
        vac = " [VAC ON]" if self.c.bomba else ""
        return f"[J{self.eje} {NOMBRES[self.eje - 1]}]{vac} > "

    def _pose_actual(self):
        v, mov = self.c.pwm()
        if not v:
            self.p("   la placa no contestó a '?'")
            return None
        if 0 in v:
            self.p("   hay ejes sueltos: primero 'home'")
            return None
        return v

    def _validar(self, cambios: dict) -> list[str]:
        """Revisa solo los ejes pedidos: los que se quedan donde están no se tocan."""
        errores = []
        for i, d in sorted(cambios.items()):
            if not 0.0 <= d <= 180.0:
                errores.append(f"J{i + 1}={d:g} fuera de 0–180")
                continue
            lo, hi = self.lim[i + 1].get("min"), self.lim[i + 1].get("max")
            if lo is not None and d < lo - 0.05:
                errores.append(f"J{i + 1}={d:g} por debajo del min anotado {lo:.1f}")
            if hi is not None and d > hi + 0.05:
                errores.append(f"J{i + 1}={d:g} por encima del max anotado {hi:.1f}")
        return errores

    def mover(self, cambios: dict, b: int | None = None, v: int | None = None) -> bool:
        """cambios = {indice_eje: grados}. Un solo $MOVE; luego B/V con el brazo quieto."""
        actual = self._pose_actual()
        if actual is None:
            return False
        ahora = [us_a_deg(x) for x in actual]
        destino = list(ahora)
        for i, d in cambios.items():
            destino[i] = float(d)
        errores = self._validar(cambios)
        if errores:
            for e in errores:
                self.p(f"   !! {e}")
            self.p("   no se movió nada")
            return False
        dif = max(abs(destino[i] - ahora[i]) for i in range(5))
        if dif >= 0.05:
            t_ms = max(T_MIN_MS, round(dif / VEL_TRAMA * 1000))
            dec = ",".join(str(round(d * 10)) for d in destino)
            self.c.enviar(f"$MOVE,{dec},{t_ms}", 0.2)
            actual = self.c.esperar_quieto(t_ms / 1000 + 5)
        if b is not None or v is not None:
            nb = self.c.bomba if b is None else b
            nv = self.c.valvula if v is None else v
            self.c.vac(nb, nv)
        final, _ = self.c.pwm()
        if final:
            self.p(f"   {fmt_trama(final, self.c.bomba, self.c.valvula)}")
        return True

    def _leer_poses(self) -> dict:
        if self.poses_json.exists():
            try:
                return json.loads(self.poses_json.read_text(encoding="utf-8"))
            except ValueError as e:
                self.p(f"   !! {self.poses_json.name} dañado ({e}); no se toca")
                raise
        return {}

    def _escribir_poses(self, datos: dict) -> None:
        datos["_nota"] = ("Poses medidas en el brazo con tools/calibrar_b3_2.py (B3.4). 'us' = CCR reales; "
                          "'deg' = nuestra convención 0–180 (0° = 500 µs, 180° = 2500 µs); 'deg_robotica' = "
                          "J1, J2, J4, J5 en −90…+90 (nuestra − 90) y J3 igual. Orden [J1 base, J2 hombro, "
                          "J3 codo, J4 pitch, J5 rotación]. Depósito PALETIZAR 2x2: celda1 = 00, celda2 = 01, "
                          "celda3 = 10, celda4 = 11 (filas vistas desde el operario); APILAR torre de 3: "
                          "torre1_dep = nivel de la base. 'transporte' guarda los 5 ejes pero solo se usan "
                          "J2..J5: J1 lo pone la PC según la casilla o la celda. Reposo = home (pose vertical). "
                          "'casillas' (B4.4) = ultrasonido por color de casilla: d_mm ± tol_mm = hay cubo; "
                          "lo escribe el comando 'us R|G|B' (no se edita a mano). "
                          "Lo lee pc/secuenciador.py.")
        datos.setdefault("poses", {})
        self.poses_json.parent.mkdir(exist_ok=True)
        tmp = self.poses_json.with_suffix(".tmp")
        tmp.write_text(json.dumps(datos, indent=2, ensure_ascii=False), encoding="utf-8")
        tmp.replace(self.poses_json)

    def _pose(self, nombre: str):
        try:
            p = self._leer_poses().get("poses", {}).get(nombre)
        except ValueError:
            return None
        if p is None:
            self.p(f"   no existe la pose '{nombre}' (mira 'poses')")
        return p

    # --------------------------------------------------------------- comandos
    def ejecutar(self, linea: str) -> bool:
        """Devuelve False para terminar."""
        crudo = linea.strip()
        cmd = crudo.lower()
        self.historial.append(crudo)
        partes = cmd.split()
        if cmd in ("salir", "q"):
            return False
        if cmd in ("?", "ayuda"):
            self.p(AYUDA)
        elif "=" in cmd:
            try:
                t = leer_trama(crudo)
            except ValueError as e:
                self.p(f"   !! {e}; no se movió nada")
                return True
            ejes = {k: val for k, val in t.items() if isinstance(k, int)}
            self.mover(ejes, t.get("B"), t.get("V"))
        elif cmd == "home":
            self.c.enviar("$HOME", 0.5)
            v = self.c.esperar_quieto()
            self.p(f"   pulsos: {v}")
        elif cmd in ("1", "2", "3", "4", "5"):
            self.eje = int(cmd)
            v, _ = self.c.pwm()
            if v:
                self.p(f"   J{self.eje} en {v[self.eje - 1]} us = {us_a_deg(v[self.eje - 1]):.1f}°")
        elif cmd in ("+", "-", "++", "--") or cmd.startswith("a "):
            self._paso(cmd)
        elif cmd in ("min", "max"):
            v, _ = self.c.pwm()
            if v and v[self.eje - 1]:
                self.lim[self.eje][cmd] = us_a_deg(v[self.eje - 1])
                self.p(f"   J{self.eje} {cmd} = {self.lim[self.eje][cmd]:.1f}° ({v[self.eje - 1]} us)")
        elif cmd == "ver":
            for i in range(1, 6):
                self.p(f"   J{i} {NOMBRES[i - 1]:10s} min={self.lim[i].get('min', '-')} max={self.lim[i].get('max', '-')}")
        elif cmd == "stop":
            bomba = self.c.bomba
            self.c.enviar("$STOP*18", 0.05)
            if bomba:
                self.c.vac(1, 0)        # el $STOP del firmware apaga la bomba: se reenciende para no soltar
                self.p("   movimiento congelado; bomba reencendida (el cubo sigue agarrado)")
        elif cmd == "off":
            self.c.enviar("$OFF")
            self.c.bomba = self.c.valvula = 0
        elif cmd == "guardar":
            self._guardar_limites()
        elif partes and partes[0] == "vac":
            if len(partes) != 3 or partes[1] not in ("0", "1") or partes[2] not in ("0", "1"):
                self.p("   uso: vac B V   (0 o 1 cada uno; ej.: vac 1 0)")
            else:
                self.c.vac(int(partes[1]), int(partes[2]))
        elif cmd == "g":
            self.c.vac(1, 0)
        elif cmd == "s":
            self.c.vac(0, 1)
            time.sleep(0.8 * self.c.k)
            self.c.vac(0, 0)
        elif partes and partes[0] == "pose":
            self._guardar_pose(crudo.split()[1:])
        elif partes and partes[0] == "ir":
            if len(partes) != 2:
                self.p("   uso: ir NOMBRE")
            else:
                p = self._pose(crudo.split()[1])
                if p:
                    self.mover({i: us_a_deg(x) for i, x in enumerate(p["us"])})
        elif cmd == "poses":
            self._listar_poses()
        elif partes and partes[0] == "borrar":
            self._borrar_pose(crudo.split()[1:])
        elif partes and partes[0] == "t":
            self._transporte(crudo.split()[1:])
        elif partes and partes[0] == "us":
            try:
                self._us(crudo.split()[1:])
            except RuntimeError as e:
                self.p(f"   !! {e}; no se guardó nada")
        else:
            self.p("   comando desconocido; '?' o 'ayuda' muestra la lista")
        return True

    def _paso(self, cmd: str) -> None:
        v, _ = self.c.pwm()
        eje = self.eje
        if not v or v[eje - 1] == 0:
            self.p("   ese eje está suelto: primero 'home'")
            return
        actual = us_a_deg(v[eje - 1])
        if cmd.startswith("a "):
            try:
                nuevo = float(cmd[2:].replace(",", "."))
            except ValueError:
                self.p("   uso: a 120")
                return
        else:
            paso = 5.0 if len(cmd) == 1 else 1.0
            nuevo = actual + (paso if cmd[0] == "+" else -paso)
        nuevo = max(0.0, min(180.0, nuevo))
        self.c.enviar(f"$J,{eje},{round(nuevo * 10)}", 0.2)
        v = self.c.esperar_quieto()
        if v:
            self.p(f"   J{eje}: {us_a_deg(v[eje - 1]):.1f}° ({v[eje - 1]} us)")

    def _guardar_limites(self) -> None:
        lim = self.lim
        datos = {"fecha": f"{dt.datetime.now():%Y-%m-%d %H:%M}", "convencion": "0° = 500 us, 180° = 2500 us",
                 "ejes": {NOMBRES[i - 1]: {"min_deg": lim[i].get("min"), "max_deg": lim[i].get("max"),
                                           "min_us": deg_a_us(lim[i]["min"]) if "min" in lim[i] else None,
                                           "max_us": deg_a_us(lim[i]["max"]) if "max" in lim[i] else None}
                          for i in range(1, 6)}, "comandos": self.historial}
        self.salida_lim.parent.mkdir(exist_ok=True)
        self.salida_lim.write_text(json.dumps(datos, indent=2, ensure_ascii=False), encoding="utf-8")
        self.p(f"   guardado en {self.salida_lim}\n   Tabla para actuadores.c (lim_min, lim_max en us):")
        for i in range(1, 6):
            lo = deg_a_us(lim[i]["min"]) if "min" in lim[i] else 500
            hi = deg_a_us(lim[i]["max"]) if "max" in lim[i] else 2500
            self.p(f'     {{"{NOMBRES[i - 1]}", 500, 2500, {lo}, {hi}}},')

    def _guardar_pose(self, args: list[str]) -> None:
        if len(args) != 1 or not re.fullmatch(r"[A-Za-z0-9_]+", args[0]):
            self.p("   uso: pose NOMBRE   (letras, números y _; ej.: pose rec_R_pick)")
            return
        nombre = args[0]
        v, mov = self.c.pwm()
        if not v or 0 in v:
            self.p("   hay ejes sueltos o la placa no contesta: no se guardó")
            return
        if mov:
            self.p("   el brazo se está moviendo: espera a que quede quieto")
            return
        try:
            datos = self._leer_poses()
        except ValueError:
            return
        poses = datos.setdefault("poses", {})
        if nombre in poses:
            r = self.preguntar(f"   '{nombre}' ya existe ({poses[nombre]['us']}). ¿Reemplazar? (s/n): ")
            self.p.escribir(f"   ¿Reemplazar? -> {r}")
            if r.strip().lower() != "s":
                self.p("   no se guardó")
                return
        deg = [round(us_a_deg(x), 1) for x in v]
        poses[nombre] = {"us": v, "deg": deg, "deg_robotica": deg_robotica(deg),
                         "fecha": f"{dt.datetime.now():%Y-%m-%d %H:%M}"}
        if nombre == "transporte":
            poses[nombre]["nota"] = "solo se usan J2..J5; J1 lo pone la PC según la casilla o la celda"
        self._escribir_poses(datos)
        self.p(f"   pose '{nombre}' guardada: {fmt_trama(v, self.c.bomba, self.c.valvula)}")

    def _listar_poses(self) -> None:
        try:
            datos = self._leer_poses()
        except ValueError:
            return
        poses = datos.get("poses", {})
        for col, u in sorted(datos.get("casillas", {}).items()):          # B4.4: ultrasonido por casilla
            self.p(f"   US casilla {col}: d_mm={u.get('d_mm')} tol_mm={u.get('tol_mm')} "
                   f"vacio_mm={vacio_normalizado(u.get('vacio_mm'))}  {u.get('fecha', '')}")
        if not poses:
            self.p("   no hay poses guardadas")
        for n, p in poses.items():
            self.p(f"   {n:15s} {' '.join(f'{d:6.1f}' for d in p['deg'])}   ({' '.join(map(str, p['us']))} µs)  {p.get('fecha', '')}")
        faltan = [n for n in POSES_ESPERADAS if n not in poses]
        self.p(f"   faltan: {', '.join(faltan) if faltan else 'ninguna'}")

    def _borrar_pose(self, args: list[str]) -> None:
        if len(args) != 1:
            self.p("   uso: borrar NOMBRE")
            return
        try:
            datos = self._leer_poses()
        except ValueError:
            return
        if args[0] not in datos.get("poses", {}):
            self.p(f"   no existe la pose '{args[0]}'")
            return
        del datos["poses"][args[0]]
        self._escribir_poses(datos)
        self.p(f"   pose '{args[0]}' borrada")

    def _transporte(self, args: list[str]) -> None:
        if len(args) > 1:
            self.p("   uso: t   o   t NOMBRE")
            return
        tr = self._pose("transporte")
        if not tr:
            return
        cambios = {i: us_a_deg(tr["us"][i]) for i in range(1, 5)}       # J2..J5
        if args:
            otra = self._pose(args[0])
            if not otra:
                return
            cambios[0] = us_a_deg(otra["us"][0])                        # J1 de esa pose
        self.mover(cambios)

    # --------------------------------------------------------------- ultrasonido (B4.4)
    def _muestras(self, n: int, etiqueta: str) -> list[dict]:
        res = []
        for _ in range(n):
            lect, med = self.c.medir_us()
            res.append({"lecturas": lect, "mediana": med})
        meds = [r["mediana"] for r in res]
        txt = " ".join(texto_us(m) for m in meds)
        self.p(f"   {etiqueta} ({n} x $US, medianas en mm): {txt}")
        return res

    def _us(self, args: list[str]) -> None:
        if len(args) != 1 or args[0].upper() not in ("R", "G", "B"):
            self.p("   uso: us R   (o G, B: la casilla de ese color)")
            return
        x = args[0].upper()
        try:
            poses = self._leer_poses().get("poses", {})
        except ValueError:
            return
        faltan = [n for n in ("transporte", f"rec_{x}_pick") if n not in poses]
        if faltan:
            self.p(f"   !! faltan las poses {', '.join(faltan)}: guárdalas primero ('pose NOMBRE'); no se movió nada")
            return
        if self.c.bomba:
            self.p("   !! la bomba está encendida: suelta el cubo ('s') antes de calibrar; no se movió nada")
            return
        j1 = us_a_deg(poses[f"rec_{x}_pick"]["us"][0])
        tr = {i: us_a_deg(poses["transporte"]["us"][i]) for i in range(1, 5)}
        det: dict = {"color": x, "fecha": f"{dt.datetime.now():%Y-%m-%d %H:%M}", "j1_deg": round(j1, 1),
                     "transporte_us": poses["transporte"]["us"], "guardado": False}

        # a) transporte con el J1 de la casilla: primero sube (J2..J5), luego gira SOLO J1 (movimiento seguro)
        self.p(f"   a) a transporte con el J1 de rec_{x}_pick ({j1:.1f}°): primero J2..J5, luego solo J1")
        if not self.mover(tr) or not self.mover({0: j1}):
            self.p("   !! no se pudo llevar el brazo a transporte; no se midió")
            return
        # b) 20 con cubo y 20 sin cubo
        self.preguntar(f"   b) PON el cubo {x} en su casilla y pulsa Enter: ")
        con = self._muestras(US_MUESTRAS, "con cubo")
        self.preguntar(f"   b) QUITA el cubo {x} de su casilla y pulsa Enter: ")
        sin = self._muestras(US_MUESTRAS, "sin cubo")
        det.update(con=con, sin=sin)
        # c) d_mm, dispersión, vacío y tolerancia
        a = analizar_us([m["mediana"] for m in con], [m["mediana"] for m in sin])
        det["analisis"] = a
        if not a["ok"]:
            self.p(f"   !! {a['motivo']}. No se guardó en {self.poses_json.name}")
            self._guardar_us_detalle(det)
            return
        d, tol = a["d_mm"], a["tol_mm"]
        self.p(f"   c) d_mm = {d} · dispersión (IQR) = {a['disp_mm']} mm · vacio_mm = {a['vacio_mm']} · "
               f"tol_mm = {tol}   -> hay cubo si {d - tol}..{d + tol} mm")
        # d) misma casilla en postura de reposo (vertical, mismo J1)
        self.p("   d) postura de REPOSO con el mismo J1 (la FSM mide ahí la primera casilla del trabajo)")
        if not self.mover({i: VERTICAL_DEG[i] for i in range(1, 5)}):
            self.p("   !! no se pudo ir a reposo; no se guardó")
            self._guardar_us_detalle(det)
            return
        self.preguntar(f"   d) PON el cubo {x} en su casilla y pulsa Enter: ")
        rep = self._muestras(US_MUESTRAS_REPOSO, "reposo con cubo")
        mr = [m["mediana"] for m in rep if m["mediana"] >= 0]
        med_rep = int(round(statistics.median(mr))) if len(mr) >= US_MUESTRAS_REPOSO / 2 else None
        dif = None if med_rep is None else abs(med_rep - d)
        det["reposo"] = {"muestras": rep, "mediana_mm": med_rep, "diferencia_mm": dif,
                         "aviso": med_rep is None or dif > tol}
        if med_rep is None or dif > tol:
            self.p(f"   !! AVISO: en REPOSO la mediana es {med_rep if med_rep is not None else 'sin medida'} mm y en "
                   f"TRANSPORTE {d} mm (diferencia {dif if dif is not None else '?'} > tol {tol}). La FSM mide la "
                   "primera casilla del trabajo en reposo: ahí podría no ver el cubo")
        else:
            self.p(f"   d) reposo {med_rep} mm vs transporte {d} mm: diferencia {dif} <= tol {tol}, sirve igual")
        self.mover(tr)                                     # de vuelta a transporte (solo J2..J5)
        # e) validación como la FSM, en transporte
        aciertos, val = 0, []
        for i, e in enumerate(US_VALIDAR, start=1):
            accion = "PON" if e == "C" else "QUITA"
            self.preguntar(f"   e) validación {i}/{len(US_VALIDAR)}: {accion} el cubo {x} y pulsa Enter: ")
            res, vistas = decidir_us(lambda: self.c.medir_us()[1], d, tol)
            bien = (res == "cubo") == (e == "C")
            aciertos += bien
            val.append({"esperado": "cubo" if e == "C" else "vacio", "resultado": res, "medianas": vistas,
                        "bien": bien})
            nota = " (la FSM daría WAIT,SENSOR,US)" if res == "sin_pulso" else ""
            self.p(f"      {'bien ' if bien else 'MAL  '} esperado {val[-1]['esperado']:5s} -> {res}{nota}  {vistas}")
        det["validacion"] = {"aciertos": aciertos, "total": len(US_VALIDAR), "detalle": val}
        if aciertos != len(US_VALIDAR):
            self.p(f"   !! validación {aciertos}/{len(US_VALIDAR)}: NO se guardó. Revisa el apuntado del sensor y "
                   "que el cubo quede siempre en el mismo sitio; repite 'us " + x + "'")
            self._guardar_us_detalle(det)
            return
        # f) guardar
        try:
            datos = self._leer_poses()
        except ValueError:
            return
        datos.setdefault("casillas", {})[x] = {
            "d_mm": d, "tol_mm": tol, "vacio_mm": a["vacio_mm"], "fecha": det["fecha"],
            "muestras_con": [m["mediana"] for m in con], "muestras_sin": [m["mediana"] for m in sin]}
        self._escribir_poses(datos)
        det["guardado"] = True
        self._guardar_us_detalle(det)
        self.p(f"   validación {aciertos}/{len(US_VALIDAR)} -> casilla {x}: d_mm = {d}, tol_mm = {tol} guardado en "
               f"{self.poses_json.name} (detalle en {self.us_json.name})")

    def _guardar_us_detalle(self, det: dict) -> None:
        try:
            todo = json.loads(self.us_json.read_text(encoding="utf-8")) if self.us_json.exists() else {}
        except ValueError:
            todo = {}
        todo[det["color"]] = det
        self.us_json.parent.mkdir(exist_ok=True)
        self.us_json.write_text(json.dumps(todo, indent=1, ensure_ascii=False), encoding="utf-8")


# ----------------------------------------------------------------------------- main
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="COM16")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()
    try:
        import serial
    except ImportError:
        print("Falta pyserial:  python -m pip install pyserial")
        return 1
    print(__doc__.split("Uso:")[0])
    if input("¿Brazo en vertical (J3 recto = 0°), sostenido, rieles encendidos y GND común? (s/n): ").strip().lower() != "s":
        return 1
    reg = Registro(CONSOLA_TXT)
    c = Consola(serial.Serial(a.puerto, a.baud, timeout=0.05), reg)
    ses = Sesion(c, reg)
    reg("\nEscribe 'home' para empezar ('?' = ayuda).")
    while True:
        try:
            linea = input(ses.prompt())
        except (EOFError, KeyboardInterrupt):
            linea = "salir"
        reg.escribir(ses.prompt() + linea)
        if not ses.ejecutar(linea):
            break
    c.vivo = False
    reg.cerrar()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
