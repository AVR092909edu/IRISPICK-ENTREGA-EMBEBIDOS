"""protocolo.py — Protocolo de texto v2 de Iris Pick (fuente: conocimiento V2, sección 4).

Formato:  $CAMPO,CAMPO,...*CS\\n    CS = XOR de los caracteres entre '$' y '*', 2 dígitos hex en mayúsculas.
Ángulos en décimas de grado (625 = 62,5°). Una pose = 5 ángulos (J1 base, J2 hombro, J3 codo,
J4 pitch, J5 rotación).

PC -> STM32                                       STM32 -> PC
  $PICK,SEQ,SLOT,COLOR,D_MM,TOL_MM,<15 ángulos>*CS  $ACK,SEQ*CS     (TOL_MM: B4.4, 5–300 mm)
  $STEP,SEQ,JOB,IDX,TOTAL,COLOR,CELDA,T_MS,<10>*CS  $EVT,SEQ,FASE,x*CS        x = BUSCAR|AGARRAR|LLEVAR|SOLTAR
                                                    $EVT,SEQ,LEYENDO,SLOT*CS  (B4.2) empieza a leer el color
                                                    $EVT,SEQ,LEIDO,SLOT,C*CS  (B4.2) C = R|G|B|N (sin cubo)|X (no identificado)
  $RETRY,SEQ*CS                                     $EVT,SEQ,WAIT,NO_CUBE,SLOT*CS
                                                    $EVT,SEQ,WAIT,SENSOR,US|COLOR*CS  (D, 11 nov) sensor caído
  $HOME*0F                                          $EVT,SEQ,WAIT,COLOR,PEDIDO,S1,S2,S3*CS
  $STOP*18                                          $EVT,SEQ,DONE,SLOT*CS
                                                    $EVT,SEQ,ERR,CODIGO*CS    NOPICK|FMT|RANGO|OCUPADO|NOHOME
                                                    $STAT,ESTADO,SEQ,VAC*CS   VAC 0/1/2
  $SIM,BRAZO,0|1*CS  (D2) 1 = mueve los servos      $CFG,QUE,V,OK*CS  /  $CFG,QUE,V,ERR,MOTIVO*CS
  $SIM,SENSOR,0|1*CS (B4.2) 1 = color con el TCS     V = valor vigente; MOTIVO = NOHOME|OCUPADO|NOSENSOR
  $SIM,US,0|1*CS     (US0) 0 = salta el ultrasonido: baja a cada casilla y decide el color
  $MAN,SEQ,VAC,b,v*CS        (M1) modo manual         $ACK,SEQ  y, si no se puede, $EVT,SEQ,ERR,FMT|OCUPADO
  $MAN,SEQ,MOVE,j1..j5*CS    (M2) décimas              $ACK,SEQ  y, si no se puede, $EVT,SEQ,ERR,FMT|RANGO|OCUPADO|NOHOME
  $MAN,SEQ,HOME*CS           (M2)                      (el movimiento termina sin evento: $STAT sigue en IDLE)

Modo manual desde la interfaz (antes movimiento y vacío solo por la consola):
  VAC,1,0 agarrar (= 'g' del calibrador) · VAC,0,1 soltar como la FSM (bomba OFF + válvula 800 ms + válvula OFF)
  · VAC,0,0 todo apagado. VAC,1,1 -> FMT. OCUPADO si la FSM no está en IDLE (o ya está soltando y no es 0,0).
  MOVE: 5 ángulos 0–1800 y dentro de los topes de cada eje (B3.2), si no RANGO (no mueve nada). MOVE y HOME van por
  el camino seguro a 30°/s: si cambia J1, sube con J2..J4 a la vertical (SIEMPRE: no usa los $PICK guardados),
  gira solo J1 y baja; si J1 no cambia, un solo tramo. No tocan la bomba. OCUPADO = FSM fuera de IDLE o ya en
  movimiento; NOHOME = ejes sueltos (el primer $HOME es solo por la consola). $STOP corta el movimiento.

LEYENDO y LEIDO se agregaron en B4.2 (cambio al protocolo v2 de la memoria): son solo informativos;
un receptor que no los conoce los ignora y todo sigue funcionando.
WAIT,SENSOR,US|COLOR (ultrasonido sin eco / TCS perdido: espera con aviso, $RETRY
reintenta), ERR,NOHOME ($STEP con el brazo real y ejes sueltos) y la respuesta $CFG a $SIM,BRAZO/SENSOR.
$STOP ya no apaga la bomba: un cubo agarrado sigue agarrado ($VAC,0,1 en la consola lo suelta).

Este módulo no depende de nada externo: lo usan el secuenciador, el simulador y las pruebas.
"""
from __future__ import annotations

from dataclasses import dataclass, field

COLORES = ("R", "G", "B")
FASES = ("BUSCAR", "AGARRAR", "LLEVAR", "SOLTAR")
LECTURAS = ("R", "G", "B", "N", "X")     # B4.2: lo que puede venir en $EVT,SEQ,LEIDO,k,C
ESTADOS = ("IDLE", "BUSCAR", "ESPERA", "AGARRAR", "LLEVAR", "SOLTAR", "HOME")
ANGULO_MIN, ANGULO_MAX = 0, 1800          # décimas de grado
SENSORES = ("US", "COLOR")         # D: $EVT,SEQ,WAIT,SENSOR,X
HOME = "$HOME*0F"
STOP = "$STOP*18"


# ----------------------------------------------------------------------------- checksum
def checksum(cuerpo: str) -> str:
    x = 0
    for c in cuerpo:
        x ^= ord(c)
    return f"{x:02X}"


def armar(cuerpo: str) -> str:
    """'ACK,4' -> '$ACK,4*51'. Acepta también '$ACK,4' o '$ACK,4*xx' (recalcula)."""
    t = cuerpo.strip()
    if t.startswith("$"):
        t = t[1:]
    t = t.split("*", 1)[0]
    return f"${t}*{checksum(t)}"


@dataclass
class Linea:
    """Línea del protocolo ya separada."""
    cmd: str
    campos: list[str] = field(default_factory=list)   # campos después del comando
    cs_ok: bool = True
    tenia_cs: bool = True
    cruda: str = ""

    def entero(self, i: int) -> int | None:
        try:
            return int(self.campos[i])
        except (IndexError, ValueError):
            return None


def parsear(texto: str) -> Linea | None:
    """Separa una línea del protocolo. Ignora todo lo anterior al '$' (bytes basura del UART).
    Devuelve None si no hay '$'. Si el checksum falla, cs_ok=False (quien recibe decide qué hacer)."""
    i = texto.find("$")
    if i < 0:
        return None
    t = texto[i:].strip()
    cuerpo, cs, tenia = t[1:], None, False
    if "*" in cuerpo:
        cuerpo, cs = cuerpo.rsplit("*", 1)
        tenia = True
    partes = cuerpo.split(",")
    ok = (cs is not None and cs.upper() == checksum(cuerpo))
    return Linea(cmd=partes[0], campos=partes[1:], cs_ok=ok, tenia_cs=tenia, cruda=t)


# ----------------------------------------------------------------------------- ángulos
def a_decimas(grados: float) -> int:
    return int(round(grados * 10))


def pose_a_campos(pose_grados: list[float]) -> list[str]:
    if len(pose_grados) != 5:
        raise ValueError(f"una pose debe tener 5 ángulos (J1..J5), llegó {len(pose_grados)}")
    d = [a_decimas(a) for a in pose_grados]
    for v in d:
        if not ANGULO_MIN <= v <= ANGULO_MAX:
            raise ValueError(f"ángulo fuera de rango 0..180°: {v / 10}")
    return [str(v) for v in d]


# ----------------------------------------------------------------------------- comandos PC -> STM32
def cmd_pick(seq: int, slot: int, color: str, d_mm: int, tol_mm: int, scan, pick_app, pick) -> str:
    """TOL_MM va después de D_MM: hay cubo si la mediana del ultrasonido = D_MM ± TOL_MM."""
    campos = ["PICK", str(seq), str(slot), color, str(int(d_mm)), str(int(tol_mm))]
    campos += pose_a_campos(scan) + pose_a_campos(pick_app) + pose_a_campos(pick)
    return armar(",".join(campos))


def cmd_step(seq: int, job: int, idx: int, total: int, color: str, celda: str, t_ms: int,
             place_app, place) -> str:
    campos = ["STEP", str(seq), str(job), str(idx), str(total), color, celda, str(int(t_ms))]
    campos += pose_a_campos(place_app) + pose_a_campos(place)
    return armar(",".join(campos))


def cmd_retry(seq: int) -> str:
    return armar(f"RETRY,{seq}")


def cmd_sim(que: str, valor: int | str) -> str:
    """$SIM,BRAZO,1 / $SIM,SENSOR,0 ... (la STM32 responde $CFG)."""
    return armar(f"SIM,{que},{valor}")


MAN_VAC = {"agarrar": (1, 0), "soltar": (0, 1), "apagar": (0, 0)}   # M1: las únicas combinaciones válidas


def cmd_man_vac(seq: int, bomba: int, valvula: int) -> str:
    """M1: $MAN,SEQ,VAC,b,v. Solo (1,0) agarrar, (0,1) soltar, (0,0) apagar."""
    if (int(bomba), int(valvula)) not in MAN_VAC.values():
        raise ValueError(f"VAC,{bomba},{valvula} no es válido: use 1,0 (agarrar), 0,1 (soltar) o 0,0 (apagar)")
    return armar(f"MAN,{seq},VAC,{int(bomba)},{int(valvula)}")


def cmd_man_move(seq: int, pose_grados) -> str:
    """M2: $MAN,SEQ,MOVE,j1..j5 (grados -> décimas, 0–180°; los topes por eje los revisa quien llama o la STM32)."""
    return armar(",".join(["MAN", str(seq), "MOVE"] + pose_a_campos(pose_grados)))


def cmd_man_home(seq: int) -> str:
    """M2: $MAN,SEQ,HOME (a la vertical por el camino seguro; necesita los ejes energizados)."""
    return armar(f"MAN,{seq},HOME")


# ----------------------------------------------------------------------------- respuestas STM32 -> PC
def ack(seq: int) -> str:
    return armar(f"ACK,{seq}")


def evt(seq: int, *campos) -> str:
    return armar(",".join(["EVT", str(seq), *[str(c) for c in campos]]))


def stat(estado: str, seq: int, vac: int) -> str:
    return armar(f"STAT,{estado},{seq},{vac}")


def cfg(que: str, valor: int, error: str | None = None) -> str:
    """Respuesta a $SIM,BRAZO / $SIM,SENSOR: $CFG,QUE,valor_vigente,OK  o  ...,ERR,motivo."""
    return armar(f"CFG,{que},{int(valor)}," + (f"ERR,{error}" if error else "OK"))


# Número de campos (sin contar el comando) de cada mensaje con longitud fija
N_CAMPOS_PICK = 5 + 15      # SEQ,SLOT,COLOR,D_MM,TOL_MM + 3 poses
TOL_MM_MIN, TOL_MM_MAX = 5, 300   # B4.4: fuera de esto la STM32 responde ERR,RANGO
N_CAMPOS_STEP = 7 + 10      # SEQ,JOB,IDX,TOTAL,COLOR,CELDA,T_MS + 2 poses
N_CAMPOS_MAN = {"VAC": 4, "MOVE": 7, "HOME": 2}   # M1/M2: SEQ,QUE + argumentos
ERRORES_MAN = ("FMT", "RANGO", "OCUPADO", "NOHOME")


if __name__ == "__main__":       # autoprueba rápida con los ejemplos de la memoria
    assert armar("ACK,4") == "$ACK,4*51"
    assert cmd_retry(5) == "$RETRY,5*51"
    assert evt(4, "WAIT", "NO_CUBE", 1) == "$EVT,4,WAIT,NO_CUBE,1*06"
    assert evt(4, "WAIT", "COLOR", "R", "G", "B", "B") == "$EVT,4,WAIT,COLOR,R,G,B,B*1C"
    assert evt(4, "LEYENDO", 2) == "$EVT,4,LEYENDO,2*3D"          # B4.2 (igual que el firmware)
    assert evt(4, "LEIDO", 1, "G") == "$EVT,4,LEIDO,1,G*4E"
    assert stat("IDLE", 4, 0) == "$STAT,IDLE,4,0*3E"
    assert evt(4, "WAIT", "SENSOR", "US") == armar("EVT,4,WAIT,SENSOR,US")
    assert cmd_sim("BRAZO", 1) == armar("SIM,BRAZO,1") and cfg("BRAZO", 0, "NOHOME") == armar("CFG,BRAZO,0,ERR,NOHOME")
    l = parsear("\xff$ACK,4*51")
    assert l and l.cmd == "ACK" and l.campos == ["4"] and l.cs_ok
    assert not parsear("$ACK,4*50").cs_ok
    # $MAN (checksums iguales a los que acepta la STM32)
    assert cmd_man_vac(5, 1, 0) == "$MAN,5,VAC,1,0*22"
    assert cmd_man_vac(104, 0, 0) == armar("MAN,104,VAC,0,0")
    try:
        cmd_man_vac(1, 1, 1)
        raise AssertionError("VAC,1,1 debía rechazarse")
    except ValueError:
        pass
    assert cmd_man_move(7, [168, 110, 20, 48, 90]) == armar("MAN,7,MOVE,1680,1100,200,480,900")
    assert cmd_man_home(8) == armar("MAN,8,HOME")
    l = parsear(cmd_man_move(7, [0, 90, 0, 90, 90]))
    assert l.cmd == "MAN" and l.campos[1] == "MOVE" and len(l.campos) == N_CAMPOS_MAN["MOVE"] and l.cs_ok
    assert len(parsear(cmd_man_home(1)).campos) == N_CAMPOS_MAN["HOME"]
    assert len(parsear(cmd_man_vac(1, 0, 1)).campos) == N_CAMPOS_MAN["VAC"]
    print("protocolo.py: autoprueba OK")
