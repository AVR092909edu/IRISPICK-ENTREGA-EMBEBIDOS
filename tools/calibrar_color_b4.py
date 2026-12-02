"""calibrar_color_b4.py — B4.1: calibración del sensor de color TCS34725 con los cubos pintados.

Hace lo mismo que se hacía a mano en el parcial (mirar los porcentajes de cada cubo y ajustar los
márgenes), pero midiendo muchas muestras y calculando los números:
  - MULTIPLICADORES kR, kG, kB: igualan la respuesta del sensor a los tres colores (balance).
  - MÁRGENES mR, mG, mB: cuántos puntos de % debe sacarle el color ganador a los otros dos. Se ponen
    a mitad de camino entre "lo peor que dio ese cubo" y "lo mejor que dio cualquier otro".
  - CMIN: brillo mínimo (canal C) para decir que hay un cubo delante (separa "vacía" de "cubo").
Luego los envía a la STM32 y VALIDA: cada cubo se mide varias veces con $RGB y debe dar su color.

Montaje: firmware B4 cargado; sensor en I2C1 (SCL PB8, SDA PB9, VIN 3V3, GND); consola en COM16.
         El sensor fijo apuntando a donde se pone el cubo, A LA MISMA DISTANCIA a la que leerá en el
         brazo (pose SCAN). Luz del cuarto normal y constante. Hercules CERRADO.
Uso:
    python tools/calibrar_color_b4.py                 calibración completa + validación
    python tools/calibrar_color_b4.py --tiempos       además compara 2, 4 y 8 muestras (0,5 / 1 / 2 s); solo informa
    python tools/calibrar_color_b4.py --solo-validar  solo la validación con lo que tenga la STM32
    python tools/calibrar_color_b4.py --desde-json logs/calibracion_color_B4_muestras.json
                                                      recalcula con las últimas muestras (sin medir otra vez)
Opciones: --puerto COM16  --tomas 3 (veces que se pone cada cubo)  --muestras 10 (por toma)
Resultado: logs/calibracion_color_B4.json y logs/B4.1.txt
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import re
import statistics as st
import sys
import threading
import time
from pathlib import Path

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")

try:
    import serial
except ImportError:
    print("Falta pyserial:  python -m pip install pyserial")
    raise SystemExit(1)

RAIZ = Path(__file__).resolve().parent.parent
LOG = RAIZ / "logs" / "B4.1.txt"
JSON = RAIZ / "logs" / "calibracion_color_B4.json"
MUESTRAS_JSON = RAIZ / "logs" / "calibracion_color_B4_muestras.json"
NOMBRE = {"N": "VACIA (nada delante)", "R": "ROJO", "G": "VERDE", "B": "AZUL", "X": "NO IDENTIFICADO"}
CLASES = ["N", "R", "G", "B"]
TIEMPOS = [(240, 2), (240, 4), (240, 8)]   # (integración ms, muestras): 0,5 s, 1 s y 2 s. Misma integración
                                           # siempre: el brillo C (y por tanto CMIN) depende de ella
RE_RGBC = re.compile(r"# RGBC (\d+) (\d+) (\d+) (\d+) \|")
RE_RGB = re.compile(r"# RGB r=(\d+) g=(\d+) b=(\d+) c=(\d+) \| %R=(\d+) %G=(\d+) %B=(\d+) -> (\w) .*\((\d+)/(\d+) "
                    r"muestras iguales, (\d+) ms\)")
RE_CAL = re.compile(r"# CAL COLOR kR=(\d+) kG=(\d+) kB=(\d+) mR=(\d+) mG=(\d+) mB=(\d+) cmin=(\d+) \| TIEMPO (\d+) ms x (\d+)")
registro: list[str] = []


def log(t: str = "") -> None:
    print(t, flush=True)
    registro.append(t)


class Consola:
    def __init__(self, puerto: str, baud: int):
        self.s = serial.Serial(puerto, baud, timeout=0.02)
        self.lineas: list[str] = []
        self.lock = threading.Lock()
        self.vivo = True
        threading.Thread(target=self._leer, daemon=True).start()

    def _leer(self) -> None:
        resto = b""
        while self.vivo:
            try:
                d = self.s.read(4096)
            except serial.SerialException:
                return
            if d:
                resto += d
                while b"\n" in resto:
                    l, resto = resto.split(b"\n", 1)
                    with self.lock:
                        self.lineas.append(l.decode("ascii", errors="replace").rstrip("\r"))

    def marca(self) -> int:
        with self.lock:
            return len(self.lineas)

    def desde(self, i: int) -> list[str]:
        with self.lock:
            return [x for x in self.lineas[i:] if not x.startswith("$STAT")]

    def enviar(self, texto: str, espera: float = 0.3) -> list[str]:
        i = self.marca()
        self.s.write((texto + "\n").encode("ascii"))
        time.sleep(espera)
        return self.desde(i)

    def esperar(self, i: int, patron: re.Pattern, timeout: float):
        fin = time.monotonic() + timeout
        while time.monotonic() < fin:
            for x in self.desde(i):
                m = patron.search(x)
                if m:
                    return m
            time.sleep(0.02)
        return None

    def cerrar(self) -> None:
        try:
            self.s.write(b"$COLOR,STREAM,0\n")
        except serial.SerialException:
            pass
        self.vivo = False
        time.sleep(0.1)
        self.s.close()


# ----------------------------------------------------------------------------- cálculos (igual que color.c)
def porcentajes(r: int, g: int, b: int, k: tuple[int, int, int]) -> tuple[int, int, int]:
    R, G, B = r * k[0], g * k[1], b * k[2]
    s = R + G + B
    if s == 0:
        return 0, 0, 0
    return R * 100 // s, G * 100 // s, B * 100 // s


def ventaja(p: tuple[int, int, int], color: str) -> int:
    """Cuántos puntos le saca 'color' al mayor de los otros dos (negativo = no gana)."""
    i = "RGB".index(color)
    return min(p[i] - p[j] for j in range(3) if j != i)


def clasificar(r, g, b, c, k, m, cmin) -> str:
    if c < cmin:
        return "N"
    p = porcentajes(r, g, b, k)
    for col, mc in zip("RGB", m):
        if ventaja(p, col) >= mc:
            return col
    return "X"


def calcular(muestras: dict[str, list[tuple[int, int, int, int]]]):
    cubos = [s for col in "RGB" for s in muestras[col]]
    medias = [st.mean(s[i] for s in cubos) for i in range(3)]
    ref = st.mean(medias)
    k = tuple(max(10, min(1000, round(100 * ref / m))) for m in medias)
    avisos = []

    # CMIN: el umbral que deja MENOS muestras del lado equivocado (vacías por encima o cubos por
    # debajo). Si hay varios igual de buenos, el del medio. Así una muestra rara no lo arruina todo.
    c_vacia = max(s[3] for s in muestras["N"])
    c_cubo = min(s[3] for s in cubos)
    holgura_c = c_cubo - c_vacia
    cn, cc = [s[3] for s in muestras["N"]], [s[3] for s in cubos]
    candidatos = sorted(set(cn + cc + [c_vacia + 1]))
    errores_c = {t: sum(x >= t for x in cn) + sum(x < t for x in cc) for t in candidatos}
    menor = min(errores_c.values())
    if menor == 0 and holgura_c > 0:
        cmin = (c_vacia + c_cubo) // 2
    else:
        mejores = [t for t in candidatos if errores_c[t] == menor]
        cmin = (mejores[0] + mejores[-1]) // 2
        vac_arriba = sum(x >= cmin for x in cn)
        cub_abajo = sum(x < cmin for x in cc)
        avisos.append(f"VACIA y CUBO se solapan en brillo (vacía hasta C={c_vacia}, cubo desde C={c_cubo}). Con "
                      f"CMIN={cmin} quedan {vac_arriba} muestras de VACIA por encima y {cub_abajo} de cubos por debajo. "
                      "Mira el min de cada toma: una toma con min muy bajo = cubo corrido o la mano encima. "
                      "Acercar el sensor al cubo (~1 cm) aumenta la diferencia")

    margenes, holguras = [], {}
    for col in "RGB":
        propias = [ventaja(porcentajes(*s[:3], k), col) for s in muestras[col]]
        otras = [ventaja(porcentajes(*s[:3], k), col) for oc in CLASES if oc != col for s in muestras[oc]
                 if oc != "N" or s[3] >= cmin]
        peor_propia, mejor_otra = min(propias), max(otras) if otras else -100
        if peor_propia > mejor_otra and peor_propia >= 1:
            # a mitad de camino, pero nunca menos de la mitad de la ventaja propia: así un objeto dudoso
            # (otro tono, sombra) da 'X' y se relee, en vez de confundirse con este color
            mc = min(peor_propia, max(1, (peor_propia + mejor_otra + 1) // 2, peor_propia // 2))
        else:
            mc = max(1, peor_propia)
            avisos.append(f"{NOMBRE[col]}: no se separa bien (peor propia {peor_propia}, mejor de otro color "
                          f"{mejor_otra}). Revisa la luz/distancia o la pintura del cubo")
        margenes.append(mc)
        holguras[col] = (peor_propia, mejor_otra)
    return k, tuple(margenes), cmin, holguras, holgura_c, avisos


# ----------------------------------------------------------------------------- pasos
def leer_cal(c: Consola):
    i = c.marca()
    c.s.write(b"$CAL?\n")
    m = c.esperar(i, RE_CAL, 1.5)
    return [int(x) for x in m.groups()] if m else None


def tomar(c: Consola, n: int) -> list[tuple[int, int, int, int]]:
    """Toma n muestras del stream (descarta las 3 primeras: el cubo o la mano se acaban de mover)."""
    i = c.marca()
    datos: list[tuple[int, int, int, int]] = []
    fin = time.monotonic() + 3 + (n + 3) * 1.0
    while len(datos) < n + 3 and time.monotonic() < fin:
        datos = [tuple(int(v) for v in m.groups()) for m in (RE_RGBC.search(x) for x in c.desde(i)) if m]
        time.sleep(0.05)
    return datos[3:n + 3]


def medir(c: Consola, timeout: float):
    i = c.marca()
    c.s.write(b"$RGB\n")
    m = c.esperar(i, RE_RGB, timeout)
    if not m:
        return None
    g = m.groups()
    return {"r": int(g[0]), "g": int(g[1]), "b": int(g[2]), "c": int(g[3]), "pr": int(g[4]), "pg": int(g[5]),
            "pb": int(g[6]), "color": g[7], "iguales": int(g[8]), "n": int(g[9]), "ms": int(g[10])}


def pedir(col: str, extra: str = "") -> None:
    if col == "N":
        texto = "Deja la casilla VACIA (nada delante del sensor)"
    else:
        texto = f"Pon el cubo {NOMBRE[col]} delante del sensor"
    input(f"\n  >>> {texto}{extra}, retira la mano y pulsa Enter... ")


def validar(c: Consola, veces: int, it_ms: int, n: int) -> tuple[bool, dict]:
    log(f"\n== VALIDACION: {veces} medidas $RGB por clase (cada medida ~{n * (it_ms + 12)} ms) ==")
    res, todo_ok = {}, True
    for col in CLASES:
        pedir(col)
        time.sleep(1.5)                     # como el brazo: primero llega y se queda quieto, luego lee
        lecturas = []
        for _ in range(veces):
            m = medir(c, n * (it_ms + 12) / 1000 + 2)
            lecturas.append(m["color"] if m else "-")
            if m:
                log(f"    {NOMBRE[col]:22s} -> {m['color']}  %R={m['pr']:2d} %G={m['pg']:2d} %B={m['pb']:2d} "
                    f"C={m['c']:5d}  {m['iguales']}/{m['n']} iguales  {m['ms']} ms")
            else:
                log(f"    {NOMBRE[col]:22s} -> sin respuesta")
        bien = sum(x == col for x in lecturas)
        res[col] = {"lecturas": lecturas, "bien": bien}
        todo_ok &= bien == veces
        log(f"    {NOMBRE[col]}: {bien}/{veces} correctas")
    return todo_ok, res


def comparar_tiempos(c: Consola, veces: int) -> tuple[int, int] | None:
    log("\n== TIEMPO DE MEDIDA: cada cubo con cada configuración ==")
    aciertos = {t: 0 for t in TIEMPOS}
    duracion = {t: [] for t in TIEMPOS}
    for col in CLASES:
        pedir(col, " (no lo muevas hasta el siguiente aviso)")
        for t in TIEMPOS:
            c.enviar(f"$CAL,TIEMPO,{t[0]},{t[1]}", 0.4)
            for _ in range(veces):
                m = medir(c, t[1] * (t[0] + 12) / 1000 + 2)
                if m and m["color"] == col:
                    aciertos[t] += 1
                if m:
                    duracion[t].append(m["ms"])
    total = veces * len(CLASES)
    log("    integracion x muestras   duracion media   aciertos")
    buenas = []
    for t in TIEMPOS:
        d = st.mean(duracion[t]) if duracion[t] else 0
        log(f"    {t[0]:4d} ms x {t[1]}           {d:6.0f} ms        {aciertos[t]}/{total}")
        if aciertos[t] == total:
            buenas.append(t)
    if not buenas:
        log("    !! ninguna configuración acertó todo: revisa luz/distancia antes de seguir")
    else:
        log(f"    La más corta que acierta todo es {buenas[0][1]} muestras (~{buenas[0][1] * (buenas[0][0] + 12)} ms). "
            "Se deja la de ~2 s (8 muestras que deben coincidir): margen contra errores.")
    return None


def medir_muestras(c: Consola, a, fecha: str, it_ms: int):
    """Pide cada clase y toma las muestras del stream. None si no llegan."""
    c.enviar("$COLOR,STREAM,1", 0.3)
    muestras: dict[str, list] = {k: [] for k in CLASES}
    log(f"\n== MUESTRAS: {a.tomas} tomas x {a.muestras} muestras por clase ==")
    log("   Entre tomas: saca el cubo y vuelve a ponerlo (otra cara), CENTRADO bajo el sensor (máx. 1 cm corrido), como lo dejaría el brazo.")
    for col in CLASES:
        for t in range(a.tomas):
            pedir(col, f" (toma {t + 1}/{a.tomas})")
            m = tomar(c, a.muestras)
            muestras[col] += m
            if m:
                prom = [round(st.mean(s[i] for s in m)) for i in range(4)]
                log(f"    {NOMBRE[col]:22s} toma {t + 1}: r={prom[0]} g={prom[1]} b={prom[2]} C={prom[3]} "
                    f"(C min {min(x[3] for x in m)}, max {max(x[3] for x in m)}; {len(m)} muestras)")
            else:
                log("    !! no llegaron muestras: ¿sensor desconectado?")
                return None
    c.enviar("$COLOR,STREAM,0", 0.3)
    MUESTRAS_JSON.parent.mkdir(exist_ok=True)               # se guardan YA: no se pierden si algo falla
    MUESTRAS_JSON.write_text(json.dumps({"fecha": fecha, "it_ms": it_ms, "muestras": muestras}),
                             encoding="utf-8")
    log(f"    (muestras guardadas en {MUESTRAS_JSON})")

    return muestras


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="COM16")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--tomas", type=int, default=3)
    ap.add_argument("--muestras", type=int, default=10)
    ap.add_argument("--validar", type=int, default=5, help="medidas $RGB por clase en la validación")
    ap.add_argument("--tiempos", action="store_true")
    ap.add_argument("--solo-validar", action="store_true")
    ap.add_argument("--desde-json", metavar="ARCHIVO",
                    help="no mide: recalcula con las muestras guardadas (logs/calibracion_color_B4_muestras.json)")
    a = ap.parse_args()

    log(f"CALIBRACION COLOR B4.1 · {dt.datetime.now():%Y-%m-%d %H:%M:%S} · {a.puerto}")
    try:
        c = Consola(a.puerto, a.baud)
    except serial.SerialException as e:
        log(f"No se pudo abrir {a.puerto}: {e} (¿Hercules abierto?)")
        return 1
    try:
        r = c.enviar("?", 0.6)
        if not any("# COLOR sensor=OK" in x for x in r):
            log("!! La STM32 no ve el sensor (o no tiene el firmware B4). En la consola debería salir "
                "'# COLOR sensor=OK'.\n   Revisa: VIN->3V3, GND->G, SCL->PB8, SDA->PB9 y presiona RESET.")
            for x in r:
                if "COLOR" in x or "TCS" in x:
                    log("   " + x)
            return 1
        cal = leer_cal(c)
        log(f"Calibración actual en la STM32: {cal}")
        it_ms, n = (cal[7], cal[8]) if cal else (240, 8)
        datos: dict = {"fecha": f"{dt.datetime.now():%Y-%m-%d %H:%M}"}

        if not a.solo_validar:
            if a.desde_json:
                guardadas = json.loads(Path(a.desde_json).read_text(encoding="utf-8"))["muestras"]
                muestras = {col: [tuple(x) for x in guardadas[col]] for col in CLASES}
                log(f"\n== MUESTRAS: leídas de {a.desde_json} ({sum(len(v) for v in muestras.values())}) ==")
            else:
                muestras = medir_muestras(c, a, datos["fecha"], it_ms)
                if muestras is None:
                    return 1

            k, m, cmin, holguras, holgura_c, avisos = calcular(muestras)
            log("\n== RESULTADO ==")
            log(f"    Multiplicadores: kR={k[0] / 100:.2f} kG={k[1] / 100:.2f} kB={k[2] / 100:.2f}")
            for col, mc in zip("RGB", m):
                pp, mo = holguras[col]
                log(f"    {NOMBRE[col]:6s}: peor ventaja propia {pp:3d} pts · mejor de otro color {mo:3d} pts "
                    f"-> margen {mc} (holgura {pp - mo} pts)")
            log(f"    CMIN = {cmin} (holgura de brillo vacía/cubo {holgura_c})")
            log("    Brillo C por clase (min-max): " + " · ".join(
                f"{NOMBRE[col].split()[0]} {min(x[3] for x in muestras[col])}-{max(x[3] for x in muestras[col])}"
                for col in CLASES))
            malas = {col: sum(clasificar(*x, k, m, cmin) != col for x in muestras[col]) for col in CLASES}
            log("    Mal clasificadas por clase: " + " · ".join(f"{NOMBRE[col].split()[0]} {malas[col]}/{len(muestras[col])}"
                                                            for col in CLASES))
            sat = max(s[3] for v in muestras.values() for s in v)
            if sat > 60000:
                avisos.append(f"el canal C llegó a {sat}: está SATURANDO. Aleja un poco el sensor")
            if min(s[3] for col in "RGB" for s in muestras[col]) < 200:
                avisos.append("muy poca luz en algún cubo (C<200): acerca el sensor o sube el tiempo")
            for x in avisos:
                log(f"    !! {x}")
            # Cómo quedaría cada muestra con estos números
            errores = sum(clasificar(*s, k, m, cmin) != col for col in CLASES for s in muestras[col])
            total = sum(len(v) for v in muestras.values())
            log(f"    Con estos números, de las {total} muestras se clasificarían mal {errores}")
            linea = f"$CAL,COLOR,{k[0]},{k[1]},{k[2]},{m[0]},{m[1]},{m[2]},{cmin}"
            log(f"\n    Comando: {linea}")
            log(f"    Para dejarlo fijo en color.c:  }} cal = {{{k[0]}, {k[1]}, {k[2]}, {m[0]}, {m[1]}, {m[2]}, "
                f"{cmin}, IT_MS, N}};")
            datos.update({"muestras": muestras, "k": k, "margenes": m, "cmin": cmin, "avisos": avisos,
                          "errores_en_muestras": errores})
            if input("\n  ¿Envío estos números a la STM32? (s/n): ").strip().lower() != "s":
                log("    No se enviaron.")
                LOG.write_text("\n".join(registro) + "\n", encoding="utf-8")
                return 2
            r = c.enviar(linea, 0.4)
            for x in r:
                if x.startswith(("# CAL", "!!")):
                    log("    " + x)
            c.enviar(f"$CAL,TIEMPO,{it_ms},{n}", 0.3)

        if a.tiempos:
            comparar_tiempos(c, 3)
            c.enviar(f"$CAL,TIEMPO,{it_ms},{n}", 0.4)                # vuelve a la de siempre (~2 s)
            datos["tiempo"] = {"it_ms": it_ms, "n": n}

        ok, res = validar(c, a.validar, it_ms, n)
        datos["validacion"] = res
        cal = leer_cal(c)
        datos["cal_final"] = cal
        if cal:
            log(f"\n    En color.c (valores por defecto):  }} cal = {{{cal[0]}, {cal[1]}, {cal[2]}, {cal[3]}, "
                f"{cal[4]}, {cal[5]}, {cal[6]}, {cal[7]}, {cal[8]}}};")
        log(f"\nRESULTADO: PRUEBA B4.1 {'PASA' if ok else 'NO PASA'}")
        LOG.parent.mkdir(exist_ok=True)
        JSON.write_text(json.dumps(datos, indent=1, ensure_ascii=False), encoding="utf-8")
        LOG.write_text("\n".join(registro) + "\n", encoding="utf-8")
        print(f"\nGuardado: {LOG} y {JSON}")
        return 0 if ok else 2
    finally:
        c.cerrar()


if __name__ == "__main__":
    raise SystemExit(main())
