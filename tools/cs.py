"""cs.py — checksum XOR del protocolo Iris Pick (como NMEA).

Formato de línea:  $CAMPO,CAMPO,...*CS   (CS = XOR de los caracteres entre '$' y '*', 2 dígitos hex)

Uso desde la terminal:
    python tools/cs.py "ACK,4"            -> $ACK,4*51
    python tools/cs.py '$ACK,4'           -> $ACK,4*51           (agrega el checksum)
    python tools/cs.py '$ACK,4*51'        -> OK: checksum correcto
    python tools/cs.py '$ACK,4*50'        -> MAL: dice *50, debería ser *51

Uso como módulo (lo importan serial_tap.py y mqtt_tap.py):
    from cs import checksum, armar, verificar
"""
from __future__ import annotations

import sys


def checksum(cuerpo: str) -> str:
    """XOR de todos los caracteres de `cuerpo` (lo que va entre '$' y '*'), en hex de 2 dígitos."""
    x = 0
    for c in cuerpo:
        x ^= ord(c)
    return f"{x:02X}"


def armar(texto: str) -> str:
    """Devuelve la línea completa con '$' y '*CS'. Acepta 'ACK,4', '$ACK,4' o '$ACK,4*51'."""
    t = texto.strip()
    if t.startswith("$"):
        t = t[1:]
    if "*" in t:
        t = t.split("*", 1)[0]
    return f"${t}*{checksum(t)}"


def verificar(linea: str) -> tuple[bool, str]:
    """(ok, detalle) para una línea '$...*CS'. Si no tiene el formato, ok=False y se explica."""
    t = linea.strip()
    if not t.startswith("$") or "*" not in t:
        return False, "sin formato $...*CS"
    cuerpo, cs = t[1:].rsplit("*", 1)
    esperado = checksum(cuerpo)
    if cs.upper() == esperado:
        return True, "checksum correcto"
    return False, f"dice *{cs}, debería ser *{esperado}"


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print(__doc__)
        return 1
    for arg in argv[1:]:
        t = arg.strip()
        if t.startswith("$") and "*" in t:
            ok, detalle = verificar(t)
            print(f"{'OK' if ok else 'MAL'}: {t}  ({detalle})")
        else:
            print(armar(t))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
