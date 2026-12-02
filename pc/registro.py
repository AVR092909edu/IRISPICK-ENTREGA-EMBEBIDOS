"""
registro.py — Iris Pick · bloque R1: registro opcional de cada proceso (para guardarlo en una SD).

No reemplaza ni toca el log de siempre (logs/interfaz_*.txt, que escribe el secuenciador). Este es un archivo
aparte, uno por trabajo, que la interfaz solo crea si el operario marcó "Guardar cada proceso en la SD".

Uso (lo usa la interfaz):
    r = RegistroProceso("PALETIZAR", "RGBR", brazo_real=False)   # al iniciar el trabajo
    r.evento(e)            # cada dict del secuenciador: log{dir,linea} (TX/RX), inicio, wait, done, aviso, fin...
    r.nota("Corrección hecha")                                   # eventos propios de la interfaz (STOP, $MAN...)
    r.terminar()           # (lo hace solo el evento 'fin'); r.resultado = completo | cancelado | error
    ruta = r.guardar(carpeta)   # o r.descartar()
Mientras dura el trabajo, cada línea va también a una copia de seguridad en la carpeta temporal del sistema
(irispick_proceso_*.tmp); se borra al guardar o descartar. Si la PC se apaga a mitad, ahí queda lo grabado.

guardar(): revisa que la carpeta exista o se pueda crear, que se pueda escribir y que haya espacio; escribe
NOMBRE.txt.tmp, fsync y os.replace (nunca queda un .txt a medias). Nombre: AAAA-MM-DD_HHMM_MODO_PATRON_resultado.txt
(si ya existe, se agrega _2, _3...). Cualquier problema -> ErrorGuardado con un texto para el operario.

Detección de la SD: unidades_extraibles(). QStorageInfo (Qt, ya instalado) dice si la unidad está lista, si es
de solo lectura y el espacio; Qt 6 no dice si es extraíble, así que en Windows se pregunta con GetDriveTypeW
(ctypes, parte de Python). Sin librerías nuevas.
"""
from __future__ import annotations

import datetime as dt
import os
import re
import shutil
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import protocolo as P  # noqa: E402

CARPETA_SD = "IrisPick"                 # subcarpeta que se propone en la SD: E:\IrisPick\
MARGEN_ESPACIO = 1024 * 1024            # además del tamaño del archivo, se exige 1 MB libre
PREFIJO_TMP = "irispick_proceso_"
CMD_CON_SEQ = ("PICK", "STEP", "RETRY", "MAN")   # TX cuyo primer campo es el SEQ (reintento = un SEQ ya enviado en este proceso)


class ErrorGuardado(Exception):
    """El registro no se pudo guardar. El texto es para mostrarlo tal cual al operario."""


def _hora(t: dt.datetime) -> str:
    return t.strftime("%H:%M:%S.") + f"{t.microsecond // 1000:03d}"


def _limpio(t: str) -> str:
    return re.sub(r"[^A-Za-z0-9-]", "", t or "") or "SIN"


class RegistroProceso:
    def __init__(self, modo: str, patron: str, brazo_real: bool | None, carpeta_tmp: Path | None = None):
        self.modo = (modo or "?").upper()
        self.patron = (patron or "").upper()
        self.brazo_real = brazo_real
        self.inicio = dt.datetime.now()
        self.fin: dt.datetime | None = None
        self.resultado: str | None = None          # completo | cancelado | error
        self.error: str | None = None
        self._t0 = time.monotonic()
        self._lock = threading.Lock()
        self.lineas: list[str] = []
        self.cubos = 0
        self.total = 0
        self.waits = 0
        self.reintentos_ack = 0
        self.cs_malos = 0
        self.tx = self.rx = 0
        self._seqs_tx: set[int] = set()
        self._cerrado = False
        d = Path(carpeta_tmp) if carpeta_tmp else Path(tempfile.gettempdir())
        d.mkdir(parents=True, exist_ok=True)
        self.ruta_tmp = d / f"{PREFIJO_TMP}{self.inicio:%Y%m%d_%H%M%S}_{os.getpid()}_{id(self):x}.tmp"
        self._tmp = open(self.ruta_tmp, "w", encoding="utf-8")
        self._tmp.write(f"# Iris Pick · proceso {self.modo} {self.patron} · inicio {self.inicio:%Y-%m-%d %H:%M:%S}"
                        f" · brazo {'REAL' if brazo_real else 'simulado'} (copia de seguridad)\n")
        self._tmp.flush()

    # ------------------------------------------------------------------ anotar
    def _anotar(self, tipo: str, texto: str) -> None:
        ahora = dt.datetime.now()
        ms = int((time.monotonic() - self._t0) * 1000)
        linea = f"{_hora(ahora)}  {ms:>9d} ms  {tipo:<4} {texto}"
        with self._lock:
            if self._cerrado or self.fin is not None:      # tras 'fin' (p. ej. los $STAT de reposo) no se anota
                return
            self.lineas.append(linea)
            if self._tmp:
                try:
                    self._tmp.write(linea + "\n")
                    self._tmp.flush()
                except OSError:
                    pass                    # la copia de seguridad no debe tumbar el trabajo

    def linea(self, direccion: str, texto: str) -> None:
        """Una línea enviada (TX) o recibida (RX), tal cual."""
        if self.fin is not None:
            return
        d = direccion.upper()
        if d == "TX":
            self.tx += 1
            l = P.parsear(texto)
            if l is not None and l.cmd in CMD_CON_SEQ and l.entero(0) is not None:
                clave = l.entero(0)
                if clave in self._seqs_tx:
                    self.reintentos_ack += 1          # el mismo SEQ ya se había enviado: no llegó el ACK
                self._seqs_tx.add(clave)
        elif d == "RX":
            self.rx += 1
            l = P.parsear(texto)
            if l is not None and not l.cs_ok:
                self.cs_malos += 1
        self._anotar(d, texto)

    def nota(self, texto: str) -> None:
        """Evento de la interfaz: Corrección hecha, STOP, $MAN ..."""
        self._anotar("HMI", texto)

    def evento(self, e: dict) -> None:
        """Evento del secuenciador (mismo dict que recibe la interfaz)."""
        tipo = e.get("tipo")
        if tipo == "log":
            self.linea(e.get("dir", "?"), e.get("linea", ""))
        elif tipo == "inicio":
            self.total = int(e.get("total") or 0)
            self._anotar("EVT", f"inicio: {self.total} pasos, modo {e.get('modo')}")
        elif tipo == "wait":
            self.waits += 1
            extra = {k: v for k, v in e.items() if k not in ("tipo", "idx")}
            self._anotar("EVT", f"WAIT en el paso {int(e.get('idx', 0)) + 1}: {extra}")
        elif tipo == "done":
            self.cubos += 1
            self._anotar("EVT", f"cubo {int(e.get('idx', 0)) + 1} de {e.get('total')} colocado")
        elif tipo == "aviso":
            self._anotar("EVT", f"aviso: {e.get('texto', '')}")
        elif tipo == "error":
            self.error = str(e.get("texto", ""))
            self._anotar("EVT", f"error: {self.error}")
        elif tipo == "fin":
            self.terminar(e.get("estado"))
        elif tipo in ("fase", "leido", "config"):
            extra = {k: v for k, v in e.items() if k != "tipo"}
            self._anotar("EVT", f"{tipo}: {extra}")
        # stat, leyendo, conexion: ya quedan como RX o no aportan

    def terminar(self, resultado: str | None = None) -> None:
        if self.fin is not None:
            return
        self.resultado = resultado if resultado in ("completo", "cancelado", "error") else "error"
        self._anotar("EVT", f"fin: {self.resultado}")
        self.fin = dt.datetime.now()

    @property
    def terminado(self) -> bool:
        return self.fin is not None

    # ------------------------------------------------------------------ texto final
    def resumen(self) -> str:
        fin = self.fin or dt.datetime.now()
        dur = (fin - self.inicio).total_seconds()
        brazo = {True: "real", False: "simulado"}.get(self.brazo_real, "sin indicar")
        r = [
            "IRIS PICK - REGISTRO DE PROCESO",
            "=" * 40,
            f"Modo:              {self.modo}",
            f"Patron:            {self.patron or '-'}",
            f"Brazo:             {brazo}",
            f"Inicio:            {self.inicio:%Y-%m-%d %H:%M:%S}",
            f"Fin:               {fin:%Y-%m-%d %H:%M:%S}",
            f"Duracion:          {int(dur // 60)} min {dur % 60:04.1f} s",
            f"Resultado:         {(self.resultado or 'sin terminar').upper()}",
            f"Cubos colocados:   {self.cubos} de {self.total}",
            f"WAIT:              {self.waits}",
            f"Reintentos de ACK: {self.reintentos_ack}",
            f"Checksum malo:     {self.cs_malos}",
            f"Lineas TX / RX:    {self.tx} / {self.rx}",
        ]
        if self.error:
            r.append(f"Error:             {self.error}")
        return "\n".join(r)

    def texto(self) -> str:
        with self._lock:
            cuerpo = list(self.lineas)
        return (self.resumen() + "\n\nREGISTRO (hora · ms desde el inicio · tipo · línea)\n" + "-" * 40 + "\n"
                + "\n".join(cuerpo) + "\n")

    def nombre_archivo(self) -> str:
        return (f"{self.inicio:%Y-%m-%d_%H%M}_{_limpio(self.modo)}_{_limpio(self.patron)}_"
                f"{self.resultado or 'sin-terminar'}.txt")

    # ------------------------------------------------------------------ guardar / descartar
    def guardar(self, carpeta) -> Path:
        """Escribe el registro en carpeta (se crea si falta). Devuelve la ruta. ErrorGuardado si no se pudo."""
        if not self.terminado:
            raise ErrorGuardado("el proceso todavía no terminó")
        carpeta = Path(carpeta)
        datos = self.texto().encode("utf-8")
        try:
            carpeta.mkdir(parents=True, exist_ok=True)
        except OSError as e:
            raise ErrorGuardado(f"no se puede usar la carpeta {carpeta}: {e.strerror or e}. "
                                f"¿Está puesta la SD?") from None
        if not carpeta.is_dir():
            raise ErrorGuardado(f"{carpeta} no es una carpeta")
        if not os.access(carpeta, os.W_OK):
            raise ErrorGuardado(f"no hay permiso de escritura en {carpeta} (¿SD con el seguro puesto?)")
        try:
            libre = shutil.disk_usage(carpeta).free
        except OSError as e:
            raise ErrorGuardado(f"no se pudo leer el espacio libre de {carpeta}: {e.strerror or e}") from None
        if libre < len(datos) + MARGEN_ESPACIO:
            raise ErrorGuardado(f"no hay espacio en {carpeta}: quedan {libre // 1024} KB")
        base = self.nombre_archivo()
        destino = carpeta / base
        n = 2
        while destino.exists():
            destino = carpeta / base.replace(".txt", f"_{n}.txt")
            n += 1
        tmp = destino.with_name(destino.name + ".tmp")
        try:
            with open(tmp, "wb") as f:
                f.write(datos)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, destino)
        except OSError as e:
            try:
                tmp.unlink(missing_ok=True)
            except OSError:
                pass
            raise ErrorGuardado(f"no se pudo escribir {destino}: {e.strerror or e}") from None
        self._cerrar_tmp(borrar=True)
        return destino

    def descartar(self) -> None:
        self._cerrar_tmp(borrar=True)

    def _cerrar_tmp(self, borrar: bool) -> None:
        with self._lock:
            self._cerrado = True
            if self._tmp:
                try:
                    self._tmp.close()
                except OSError:
                    pass
                self._tmp = None
        if borrar:
            try:
                self.ruta_tmp.unlink(missing_ok=True)
            except OSError:
                pass


# ---------------------------------------------------------------------- detección de la SD
def _es_extraible(raiz: str) -> bool:
    """Solo Windows (GetDriveTypeW == DRIVE_REMOVABLE). Fuera de Windows o si ctypes falla: False (el operario
    elige la carpeta a mano)."""
    if os.name != "nt":
        return False
    try:
        import ctypes
        return ctypes.windll.kernel32.GetDriveTypeW(raiz.replace("/", "\\")) == 2
    except Exception:  # noqa: BLE001
        return False


def unidades_extraibles() -> list[dict]:
    """Unidades extraíbles listas y con escritura: [{raiz, nombre, libre}] (raiz = 'E:/'). Nunca lanza error:
    si algo falla (sin Qt, sin Windows, ctypes), devuelve []."""
    r = []
    try:
        from PySide6 import QtCore
        for v in QtCore.QStorageInfo.mountedVolumes():
            if not (v.isValid() and v.isReady()) or v.isReadOnly():
                continue
            raiz = v.rootPath()
            if _es_extraible(raiz):
                r.append({"raiz": raiz, "nombre": v.displayName(), "libre": int(v.bytesAvailable())})
    except Exception:  # noqa: BLE001
        return []
    return r


def carpeta_sd_propuesta() -> Path | None:
    """E:\\IrisPick\\ en la primera SD encontrada, o None."""
    u = unidades_extraibles()
    return Path(u[0]["raiz"]) / CARPETA_SD if u else None


def copias_pendientes(carpeta_tmp: Path | None = None) -> list[Path]:
    """Copias de seguridad que quedaron de un proceso que no terminó (PC apagada, interfaz cerrada a la fuerza)."""
    d = Path(carpeta_tmp) if carpeta_tmp else Path(tempfile.gettempdir())
    return sorted(d.glob(f"{PREFIJO_TMP}*.tmp"))
