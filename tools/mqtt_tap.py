"""mqtt_tap.py — publicar líneas en brazo/cmd, registrar todo lo de brazo/# y medir el tiempo hasta el $ACK.

Ejemplos:
    python tools/mqtt_tap.py --host 192.168.1.50                       (solo escuchar brazo/#)
    python tools/mqtt_tap.py --host 192.168.1.50 --send HOME --wait 3
    python tools/mqtt_tap.py --host 192.168.1.50 --file pruebas/b15.txt --wait 20 --log logs/B1.5.txt
    python tools/mqtt_tap.py --host 192.168.1.50 --send "STEP,4,..." --repeat 20 --gap 1   (promedio del ACK)

Reglas de envío: igual que serial_tap.py (agrega '$' y checksum salvo --raw). No se agrega '\\n'
(el puente ESP32 lo agrega al pasar a UART).
El tiempo de ACK se mide para líneas con SEQ (el segundo campo, p. ej. $STEP,4,... -> 4).
"""
from __future__ import annotations

import argparse
import datetime as dt
import statistics
import sys
import threading
import time
from pathlib import Path

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")  # consola de Windows sin UTF-8

try:
    import paho.mqtt.client as mqtt
except ImportError:
    print("Falta paho-mqtt:  python -m pip install paho-mqtt")
    raise SystemExit(1)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cs import armar, verificar  # noqa: E402

RAIZ = Path(__file__).resolve().parent.parent
T_CMD, T_TODO = "brazo/cmd", "brazo/#"


def seq_de(linea: str) -> str | None:
    """SEQ de una línea $CMD,SEQ,... (None si no tiene)."""
    cuerpo = linea.lstrip("$").split("*", 1)[0]
    campos = cuerpo.split(",")
    if len(campos) >= 2 and campos[1].isdigit() and campos[0] in ("PICK", "STEP", "RETRY", "MAN"):
        return campos[1]
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--send", action="append", default=[])
    ap.add_argument("--file")
    ap.add_argument("--repeat", type=int, default=1, help="repetir la lista de envíos N veces")
    ap.add_argument("--gap", type=float, default=0.3, help="segundos entre envíos")
    ap.add_argument("--wait", type=float, default=None, help="segundos escuchando al final")
    ap.add_argument("--raw", action="store_true")
    ap.add_argument("--log")
    a = ap.parse_args()

    ruta = Path(a.log) if a.log else RAIZ / "logs" / f"mqtt_{dt.datetime.now():%Y%m%d_%H%M%S}.txt"
    ruta.parent.mkdir(parents=True, exist_ok=True)
    f = open(ruta, "a", encoding="utf-8")
    t0 = time.monotonic()
    lock = threading.Lock()
    pendientes: dict[str, float] = {}
    tiempos: list[float] = []
    conectado = threading.Event()

    def log(tipo: str, texto: str) -> None:
        linea = f"[{time.monotonic() - t0:8.3f}] {tipo}: {texto}"
        with lock:
            print(linea, flush=True)
            f.write(linea + "\n")
            f.flush()

    def al_conectar(c, u, flags, rc, props=None):
        if getattr(rc, "is_failure", False) or (isinstance(rc, int) and rc != 0):
            log("ERR", f"el broker rechazó la conexión: {rc}")
            return
        c.subscribe(T_TODO, qos=1)
        log("INFO", f"conectado a {a.host}:{a.port}, escuchando {T_TODO}")
        conectado.set()

    def al_mensaje(c, u, msg):
        texto = msg.payload.decode("utf-8", errors="replace").strip()
        nota = ""
        if texto.startswith("$") and "*" in texto:
            ok, detalle = verificar(texto)
            if not ok:
                nota = f"   <-- CHECKSUM {detalle}"
            if texto.startswith("$ACK,"):
                s = texto[5:].split("*", 1)[0]
                if s in pendientes:
                    ms = (time.monotonic() - pendientes.pop(s)) * 1000
                    tiempos.append(ms)
                    nota += f"   (ACK en {ms:.0f} ms)"
        log("RX", f"{msg.topic} {texto}{nota}")

    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"mqtt-tap-{int(time.time())}")
    except AttributeError:  # paho-mqtt 1.x
        c = mqtt.Client(client_id=f"mqtt-tap-{int(time.time())}")
    c.on_connect = al_conectar
    c.on_message = al_mensaje
    try:
        c.connect(a.host, a.port, keepalive=20)
    except OSError as e:
        print(f"No se pudo conectar a {a.host}:{a.port}: {e}")
        print("¿Mosquitto está corriendo? ¿La IP es la de la PC? ¿Firewall?")
        return 2
    c.loop_start()
    if not conectado.wait(5):
        print("Sin respuesta del broker en 5 s.")
        return 2

    lineas = list(a.send)
    if a.file:
        lineas += [l.rstrip() for l in Path(a.file).read_text(encoding="utf-8").splitlines()
                   if l.strip() and not l.lstrip().startswith("#")]
    try:
        if lineas:
            for _ in range(a.repeat):
                for l in lineas:
                    linea = l if a.raw else armar(l) if not (l.startswith("$") and "*" in l) else l
                    s = seq_de(linea)
                    if s is not None:
                        pendientes[s] = time.monotonic()
                    c.publish(T_CMD, linea, qos=1)
                    log("TX", f"{T_CMD} {linea}")
                    time.sleep(a.gap)
            time.sleep(a.wait if a.wait is not None else 3.0)
        else:
            espera = a.wait
            print("Escuchando brazo/# (Ctrl+C para salir)...")
            while espera is None or espera > 0:
                time.sleep(0.5)
                if espera is not None:
                    espera -= 0.5
    except KeyboardInterrupt:
        pass
    finally:
        c.loop_stop()
        c.disconnect()
        if tiempos:
            log("INFO", f"ACK: {len(tiempos)} medidos, promedio {statistics.mean(tiempos):.0f} ms, "
                        f"mín {min(tiempos):.0f} ms, máx {max(tiempos):.0f} ms")
        if pendientes:
            log("INFO", f"sin ACK para SEQ: {', '.join(sorted(pendientes))}")
        log("INFO", f"log en {ruta}")
        f.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
