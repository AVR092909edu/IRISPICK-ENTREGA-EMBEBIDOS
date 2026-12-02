"""serial_tap.py — enviar líneas por un puerto serie y registrar todo lo que llega.

Pensado para las pruebas de la STM32 (USART1 por USB-TTL) y de la ESP32 (monitor USB).
Cada línea recibida se muestra con marca de tiempo y, si tiene formato $...*CS, se verifica.
Todo queda en logs/serial_AAAAMMDD_HHMMSS.txt (o en el archivo de --log).

Ejemplos:
    python tools/serial_tap.py --list
    python tools/serial_tap.py COM7                         (modo interactivo: escribe y Enter)
    python tools/serial_tap.py COM7 --send "J,1,900" --wait 2
    python tools/serial_tap.py COM7 --send hola --raw --wait 1
    python tools/serial_tap.py COM7 --file pruebas/b14.txt --wait 15 --log logs/B1.4.txt
    python tools/serial_tap.py COM7 --burst 300 --wait 5     (prueba B1.3: 300 líneas numeradas)

Reglas de envío:
    - Sin --raw, si la línea no empieza por '$' o no trae '*CS', se le agrega '$' y el checksum.
    - Con --raw se envía tal cual (para 'hola', líneas sin checksum o checksum malo a propósito).
    - Siempre se termina con '\\n'.
"""
from __future__ import annotations

import argparse
import datetime as dt
import sys
import threading
import time
from pathlib import Path

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")  # consola de Windows sin UTF-8

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("Falta pyserial:  python -m pip install pyserial")
    raise SystemExit(1)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cs import armar, verificar  # noqa: E402

RAIZ = Path(__file__).resolve().parent.parent


class Registro:
    def __init__(self, ruta: Path):
        ruta.parent.mkdir(parents=True, exist_ok=True)
        self.f = open(ruta, "a", encoding="utf-8")
        self.t0 = time.monotonic()
        self.ruta = ruta
        self.lock = threading.Lock()

    def escribir(self, tipo: str, texto: str) -> None:
        t = time.monotonic() - self.t0
        linea = f"[{t:8.3f}] {tipo}: {texto}"
        with self.lock:
            print(linea, flush=True)
            self.f.write(linea + "\n")
            self.f.flush()

    def cerrar(self) -> None:
        self.f.close()


def preparar(texto: str, raw: bool) -> str:
    if raw:
        return texto
    t = texto.strip()
    if t.startswith("$") and "*" in t:
        return t
    return armar(t)


def lector(puerto: serial.Serial, reg: Registro, parar: threading.Event, contador: dict) -> None:
    buf = b""
    while not parar.is_set():
        try:
            datos = puerto.read(256)
        except serial.SerialException as e:
            reg.escribir("ERR", f"puerto: {e}")
            return
        if not datos:
            continue
        buf += datos
        while b"\n" in buf:
            crudo, buf = buf.split(b"\n", 1)
            texto = crudo.decode("utf-8", errors="replace").rstrip("\r")
            contador["rx"] += 1
            nota = ""
            if texto.startswith("$") and "*" in texto:
                ok, detalle = verificar(texto)
                nota = "" if ok else f"   <-- CHECKSUM {detalle}"
            reg.escribir("RX", texto + nota)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("puerto", nargs="?", help="COM7, /dev/ttyUSB0, ...")
    ap.add_argument("--list", action="store_true", help="lista los puertos y sale")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--send", action="append", default=[], help="línea a enviar (se puede repetir)")
    ap.add_argument("--file", help="archivo con una línea por envío (# = comentario)")
    ap.add_argument("--burst", type=int, default=0, help="envía N líneas numeradas 'linea 0001'...")
    ap.add_argument("--gap", type=float, default=0.05, help="segundos entre envíos (por defecto 0,05)")
    ap.add_argument("--wait", type=float, default=None, help="segundos escuchando después de enviar")
    ap.add_argument("--raw", action="store_true", help="enviar tal cual, sin agregar '$' ni checksum")
    ap.add_argument("--log", help="archivo de log (por defecto logs/serial_FECHA.txt)")
    a = ap.parse_args()

    if a.list or not a.puerto:
        puertos = list(list_ports.comports())
        if not puertos:
            print("No hay puertos serie. ¿Está conectado el adaptador o la placa?")
        for p in puertos:
            print(f"{p.device:10s}  {p.description}  [{p.hwid}]")
        return 0

    ruta = Path(a.log) if a.log else RAIZ / "logs" / f"serial_{dt.datetime.now():%Y%m%d_%H%M%S}.txt"
    reg = Registro(ruta)
    try:
        puerto = serial.Serial(a.puerto, a.baud, timeout=0.1)
    except serial.SerialException as e:
        print(f"No se pudo abrir {a.puerto}: {e}")
        print("¿Otro programa (monitor serie, Arduino IDE, Hercules) tiene el puerto abierto?")
        return 2
    reg.escribir("INFO", f"abierto {a.puerto} a {a.baud} baudios; log en {ruta}")

    parar = threading.Event()
    contador = {"rx": 0, "tx": 0}
    hilo = threading.Thread(target=lector, args=(puerto, reg, parar, contador), daemon=True)
    hilo.start()

    lineas: list[str] = list(a.send)
    if a.file:
        for l in Path(a.file).read_text(encoding="utf-8").splitlines():
            if l.strip() and not l.lstrip().startswith("#"):
                lineas.append(l.rstrip())
    if a.burst:
        lineas += [f"linea {i:04d}" for i in range(1, a.burst + 1)]
        a.raw = True

    def enviar(texto: str) -> None:
        linea = preparar(texto, a.raw)
        puerto.write((linea + "\n").encode("utf-8"))
        contador["tx"] += 1
        reg.escribir("TX", linea)

    try:
        if lineas:
            for l in lineas:
                enviar(l)
                time.sleep(a.gap)
            time.sleep(a.wait if a.wait is not None else 2.0)
        elif a.wait is not None:
            time.sleep(a.wait)
        else:
            print("Modo interactivo: escribe una línea y Enter (Ctrl+C para salir).")
            for l in sys.stdin:
                if l.strip():
                    enviar(l.rstrip("\r\n"))
    except KeyboardInterrupt:
        pass
    finally:
        parar.set()
        hilo.join(timeout=1)
        puerto.close()
        reg.escribir("INFO", f"enviadas {contador['tx']} líneas, recibidas {contador['rx']}")
        reg.cerrar()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
