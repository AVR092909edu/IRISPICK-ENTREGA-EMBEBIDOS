"""
main.py — Iris Pick · interfaz (B1.7). Copia ADAPTADA de la interfaz del grupo de robótica.

Qué cambió respecto al original (todo lo demás —páginas, cuadrículas, reglas de APILAR,
muestreo de succión— se conserva):
  - PuenteMQTT (órdenes de texto "ORDEN PALETIZAR ...") se reemplazó por PuenteBrazo, que usa
    pc/secuenciador.py y pc/transporte.py: protocolo v2 ($PICK, $STEP, $ACK, $EVT, $STAT) con la STM32.
  - Traducción (memoria 5.4): FASE -> texto de fase · DONE -> "Cubo i de N" + barra ·
    WAIT -> ventana con "Correccion hecha" ($RETRY) y "Cancelar trabajo" ($STOP) ·
    STAT -> brazo en línea + estado de la bomba (muestreo) · LWT -> en línea / fuera de línea.
  - B4.2: panel "LECTURA DE COLOR" junto a la animación: la casilla que se está leyendo parpadea
    ($EVT LEYENDO) y al terminar se pinta con el color leído ($EVT LEIDO) con una marca: visto si es
    el color buscado, X si no (y el brazo pasa a la siguiente casilla).
  - STOP de la interfaz -> $STOP inmediato + el secuenciador cancela el trabajo.
  - Se quitaron los comandos que solo usa robótica (ESTADO?, MEM, CAL, SUCTION...).
  - PALETIZAR con matriz 2x2 (cuadros 1..4 = celdas 00, 01, 10, 11); APILAR sigue en 3.
  - Cada línea enviada/recibida se imprime en la terminal (TX/RX) y queda en logs/interfaz_*.txt.
  - [M4, 17 nov] Página MODO MANUAL (ADMINISTRAR -> MODO MANUAL): estado y bomba (según $STAT), Agarrar
    ($MAN VAC,1,0 = 'g') / Soltar (pregunta "¿El operario tiene el cubo?" y manda $MAN VAC,0,1 = 's'), Ir a pose
    (poses_calibradas.json + HOME; al elegir una se llenan los ángulos), J1..J5 en grados 0–180 limitados a los
    topes de logs/calibracion_B3.2.json + Mover (solo al pulsar), HOME = $MAN HOME, STOP = $STOP (congela, no
    suelta). Desactivada durante un trabajo. Errores en un aviso legible. Al cerrar con la bomba encendida:
    "Soltar y cerrar / Cerrar dejándolo agarrado / Cancelar". Sin apagado automático de la bomba.
  - [M4b/M4c, 17 nov] Misma lógica y tramas, presentación nueva (QPainter): LEDs Estado/Servos/Bomba/Válvula, mapa
    del área clicable (marcador por pose en su J1; T = transporte con el J1 actual; línea azul = J1 actual),
    deslizador + [−5][−1][+1][+5] por eje con los topes marcados (no mueven nada) y un solo botón IR A LA SELECCIÓN.
    Colores: fondo negro, texto blanco y como acento solo el rojo/verde/azul de los cubos (verde = OK, rojo =
    peligro/detener, azul = información/movimiento). Mientras dice MOVIENDO, IR/HOME/AGARRAR/SOLTAR se desactivan.
  - [R2, 20 nov] ADMINISTRAR -> casilla "Guardar cada proceso en la SD (preguntar al terminar)", desmarcada al abrir.
    Al marcarla propone la SD detectada (E:/IrisPick/) o deja elegir carpeta; la carpeta se recuerda mientras la
    interfaz esté abierta. Solo marcada: cada trabajo se anota en un RegistroProceso (pc/registro.py) desde el mismo
    punto donde se imprimen las líneas TX/RX (logs/interfaz_*.txt no cambia) y al terminar pregunta "Guardar / No
    guardar"; si la carpeta no sirve (SD quitada), avisa y deja elegir otra o descartar. Desmarcada: nada nuevo.
  - [CEL2, 23 nov] ADMINISTRAR -> casilla "Permitir control desde el celular", desmarcada al abrir (desmarcada = no se
    abre ningún puerto). Marcada: servidor HTTP de pc/movil.py en el 8080, PIN de 4 dígitos nuevo en cada activación y
    todas las direcciones http://IP:8080 del PC. La PC sigue siendo la única que habla con la STM32: cada pedido del
    celular se ejecuta en el hilo de Qt con la MISMA función que su botón (mismos límites, OCUPADO, NOHOME, textos de
    error); la respuesta va al celular en vez de a un cuadro de diálogo. Mientras un celular tiene el mando: franja
    "CONTROLADO DESDE EL CELULAR" y botones de acción bloqueados salvo STOP y "RETOMAR CONTROL" (el mando queda en la
    PC hasta "Ceder mando al celular"). STOP desde cualquier dispositivo con PIN = el STOP de la PC.

Uso:
    python pc/interfaz/main.py                 ADMINISTRAR -> IP de la PC -> CONECTAR
    python pc/interfaz/main.py --host 10.158.72.141   (se conecta solo al abrir)
    python pc/interfaz/main.py --sim           sin placas: la STM32 simulada (pc/simulador_stm32.py)
    python pc/interfaz/main.py --sim --sim-energizado   ídem con los ejes simulados energizados (MODO MANUAL)
    --t-ms 3000    duración de cada paso (por defecto 8000 ms mientras la STM32 esté en modo simulación)
Tema oscuro fijo (texto blanco), igual con Windows en modo claro u oscuro.
"""
from __future__ import annotations

import datetime
import json
import math
import re
import shutil
import sqlite3
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Optional

from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCharts import QChart, QChartView, QLineSeries, QValueAxis
import socket

BASE_DIR = Path(__file__).resolve().parent
DIR_PC = BASE_DIR.parent                       # pc/: protocolo, transporte, secuenciador, simulador
RAIZ = DIR_PC.parent
sys.path.insert(0, str(DIR_PC))
import protocolo as P                          # noqa: E402
from secuenciador import (Secuenciador, armar_trabajo, cargar_poses, NOMBRE_COLOR,  # noqa: E402
                          LADO_MATRIZ, CELDAS_PALETIZAR, FallaTrabajo, cargar_limites, POSES_CALIBRADAS,
                          _grados_de)
from registro import RegistroProceso, ErrorGuardado, carpeta_sd_propuesta  # noqa: E402
import movil as MOV                                                          # noqa: E402
ARCHIVO_UI = BASE_DIR / "hmi_rgb.ui"
ARCHIVO_UI_PY = BASE_DIR / "hmi_rgb_ui.py"


def regenerar_ui_si_hace_falta() -> None:
    """Si hmi_rgb.ui es más nuevo que hmi_rgb_ui.py, lo vuelve a convertir.
    Es lo mismo que escribir en la terminal: pyside6-uic hmi_rgb.ui -o hmi_rgb_ui.py"""
    if not ARCHIVO_UI.is_file():
        return
    if ARCHIVO_UI_PY.is_file() and ARCHIVO_UI_PY.stat().st_mtime >= ARCHIVO_UI.stat().st_mtime:
        return
    import PySide6
    candidatos = [Path(PySide6.__file__).parent / "uic.exe", Path(PySide6.__file__).parent / "uic"]
    uic = next((str(c) for c in candidatos if c.is_file()), None)
    try:
        if uic:
            subprocess.run([uic, "-g", "python", str(ARCHIVO_UI), "-o", str(ARCHIVO_UI_PY)], check=True)
        elif shutil.which("pyside6-uic"):
            subprocess.run(["pyside6-uic", str(ARCHIVO_UI), "-o", str(ARCHIVO_UI_PY)], check=True)
        else:
            return
        print("hmi_rgb_ui.py regenerado desde hmi_rgb.ui")
    except Exception as e:  # si falla se usa el .py que ya existe
        print(f"No se pudo regenerar hmi_rgb_ui.py: {e}")


regenerar_ui_si_hace_falta()
from hmi_rgb_ui import Ui_MainWindow  # noqa: E402

# ----------------------------------------------------------------------
#  Configuración
# ----------------------------------------------------------------------
COLORES = {                 # solo RGB
    "AZUL": "#55aaff",
    "VERDE": "#55aa00",
    "ROJO": "#f06654",
}
NOMBRE_POR_HEX = {v: k for k, v in COLORES.items()}
FUENTE = "Terminal"

# MQTT
MQTT_PUERTO = 1883
T_CMD = "brazo/cmd"
T_EVENTO = "brazo/evento"
T_CONEXION = "brazo/conexion"

# Muestreo de succión
ARCHIVO_DB = BASE_DIR / "muestreo_succion.db"
VENTANA_GRAFICA_S = 30.0      # segundos visibles en la gráfica (desplazamiento continuo)
# Modelo de primer orden para estimar el nivel de vacío (no hay sensor de presión todavía)
TAU_VACIO_SUBE = 0.4          # s, bomba encendida y válvula cerrada
TAU_VACIO_VALVULA = 0.15      # s, válvula abierta: el aire entra rápido
TAU_VACIO_FUGA = 5.0          # s, todo cerrado: pequeña fuga

COLORES_ESTADO = {"REPOSO": "#bdbdbd", "SUCCIONANDO": "#66bb6a", "SOLTANDO": "#ff7043"}
# La fuente "Terminal" del diseño no tiene tildes ni símbolos: los textos que se
# muestran en esas etiquetas van sin tildes.
TEXTO_FASE = {             # FASE del protocolo v2 -> texto (fuente Terminal: sin tildes)
    "BUSCAR": "Buscando el cubo en las casillas...",
    "AGARRAR": "Succionando el cubo...",
    "LLEVAR": "Llevando el cubo a su posicion...",
    "SOLTAR": "Soltando el cubo...",
}
LETRA_POR_NOMBRE = {"ROJO": "R", "VERDE": "G", "AZUL": "B"}
# Bomba según la fase (el icono cambia en cuanto llega la FASE; el STAT de cada segundo lo confirma)
ESTADO_BOMBA_POR_FASE = {"BUSCAR": "REPOSO", "AGARRAR": "SUCCIONANDO", "LLEVAR": "SUCCIONANDO",
                         "SOLTAR": "SOLTANDO"}
# Duración de cada paso (T_MS del $STEP). Mientras la STM32 esté en MODO SIMULACIÓN (B1) se usan
# 8 s para que se aprecie cada fase: BUSCAR 2,4 s por casilla, AGARRAR 2 s, LLEVAR 2,4 s, SOLTAR 1,2 s.
# Con el brazo real (B3 en adelante) T_MS pasa a ser el tiempo de movimiento: se ajusta con --t-ms
# o se deja en None para usar el de pc/poses.json.
T_MS_INTERFAZ: Optional[int] = 8000

# Tema oscuro fijo: igual en Windows claro u oscuro. Texto blanco en etiquetas, menús y ventanas;
# los botones conservan su fondo claro de diseño, así que su texto va oscuro para que se lea.
ESTILO_OSCURO = """
QWidget { color: #f2f2f2; }
QLabel { color: #f2f2f2; }
QStatusBar, QStatusBar QLabel { color: #e0e0e0; }
QPushButton { color: #111111; background: #d4d4d4; border: 2px solid #8c8c8c; padding: 7px 10px; }
QPushButton:hover { background: #c2c2c2; }
QToolButton { color: #111111; background: #d4d4d4; border: 2px solid #8c8c8c; padding: 2px 8px; }
QToolButton:hover { background: #c2c2c2; }
QToolButton:disabled { color: #555555; background: #d4d4d4; }
QMessageBox { background: #2b2b2b; }
QMessageBox QLabel { color: #ffffff; font-size: 11pt; }
QMessageBox QPushButton { background: #bdb5df; border: 2px solid #8a80b5; min-width: 150px; }
QMessageBox QPushButton:hover { background: #a69bce; }
QComboBox, QLineEdit, QSpinBox { color: #ffffff; background: #2b2b2b; border: 1px solid #777777; padding: 3px; }
QComboBox QAbstractItemView { color: #ffffff; background: #2b2b2b; selection-background-color: #6960a8; }
QProgressBar { color: #111111; }
QToolTip { color: #111111; background: #ffffe0; }
"""
COLOR_OK, COLOR_AVISO, COLOR_MAL = "#66bb6a", "#ffa726", "#ef5350"   # se leen bien sobre fondo oscuro


def paleta_oscura() -> QtGui.QPalette:
    pal = QtGui.QPalette()
    oscuro, medio, texto = QtGui.QColor("#202020"), QtGui.QColor("#2b2b2b"), QtGui.QColor("#f2f2f2")
    R = QtGui.QPalette.ColorRole
    for rol, color in ((R.Window, oscuro), (R.WindowText, texto), (R.Base, medio),
                       (R.AlternateBase, QtGui.QColor("#333333")), (R.Text, texto),
                       (R.Button, QtGui.QColor("#d4d4d4")), (R.ButtonText, QtGui.QColor("#111111")),
                       (R.ToolTipBase, QtGui.QColor("#ffffe0")), (R.ToolTipText, QtGui.QColor("#111111")),
                       (R.Highlight, QtGui.QColor("#6960a8")), (R.HighlightedText, texto),
                       (R.PlaceholderText, QtGui.QColor("#9e9e9e"))):
        pal.setColor(rol, color)
    return pal
ESTADO_BOMBA_POR_VAC = {0: "REPOSO", 1: "SUCCIONANDO", 2: "SOLTANDO"}
SIN_TILDES = str.maketrans("áéíóúÁÉÍÓÚñÑ", "aeiouAEIOUnN")

# M4: modo manual
NOMBRES_EJES = ("J1 base", "J2 hombro", "J3 codo", "J4 pitch", "J5 rotación")
POSE_HOME_GRADOS = (90.0, 90.0, 0.0, 90.0, 90.0)        # vertical (1500 1500 500 1500 1500 µs)
ORDEN_POSES = ("home", "transporte", "rec_R_pick", "rec_G_pick", "rec_B_pick", "celda1_dep", "celda2_dep",
               "celda3_dep", "celda4_dep", "torre1_dep", "torre2_dep", "torre3_dep")
TEXTO_ERROR_MAN = {
    "OCUPADO": "El brazo está ocupado (un trabajo o un movimiento en curso).\nEspera a que termine o pulsa STOP.",
    "NOHOME": "Haz HOME por la consola primero.\n\nLos servos están sueltos: escribe $HOME en la consola de la "
              "STM32 (COM16) con el brazo sostenido en vertical.",
    "FMT": "La STM32 no entendió la orden (FMT).\n¿El firmware cargado tiene el modo manual ($MAN)?",
    "RANGO": "Ángulo fuera de los topes del firmware (RANGO). No se movió nada.",
}


def texto_fuera_de_limite(pose: list[float], limites) -> str | None:
    """Primer eje fuera de sus topes -> 'J3 fuera de límite (máx 130°)'; None si todos están dentro."""
    for i, (a, (lo, hi)) in enumerate(zip(pose, limites)):
        if a > hi + 1e-6:
            return f"J{i + 1} fuera de límite (máx {hi:g}°)"
        if a < lo - 1e-6:
            return f"J{i + 1} fuera de límite (mín {lo:g}°)"
    return None


# ----------------------------------------------------------------------
#  Cuadrícula de celdas pintables (va dentro de contenedor_grid_*)
# ----------------------------------------------------------------------
class CuadriculaPintable(QtWidgets.QWidget):
    celdaSeleccionada = QtCore.Signal(int)

    def __init__(self, filas: int, columnas: int, parent=None, etiquetas: Optional[list[str]] = None):
        super().__init__(parent)
        self.etiquetas = etiquetas or [str(i + 1) for i in range(filas * columnas)]
        self.filas = filas
        self.columnas = columnas
        self.espacio = 10
        self.tamano_maximo = 150
        self.celdas: list[QtWidgets.QPushButton] = []
        self.colores: list[Optional[str]] = [None] * (filas * columnas)
        self.indice_seleccionado: Optional[int] = None
        self.setMinimumSize(210, 260)
        self.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding,
                           QtWidgets.QSizePolicy.Policy.Expanding)

        for indice in range(filas * columnas):
            celda = QtWidgets.QPushButton(self.etiquetas[indice], self)
            celda.setObjectName(f"celda_{self.etiquetas[indice]}")
            celda.setCheckable(True)
            celda.setCursor(QtGui.QCursor(QtCore.Qt.CursorShape.PointingHandCursor))
            celda.setToolTip(f"Cuadro {self.etiquetas[indice]}: selecciona para asignarle un color")
            celda.setFont(QtGui.QFont(FUENTE, 15, QtGui.QFont.Weight.Bold))
            celda.clicked.connect(lambda checked=False, i=indice: self._al_pulsar_celda(i))
            self.celdas.append(celda)
            self._actualizar_estilo_celda(indice)

    def _al_pulsar_celda(self, indice: int) -> None:
        self.indice_seleccionado = indice
        self._actualizar_estilos()
        self.celdaSeleccionada.emit(indice)

    def seleccionar_celda(self, indice: int) -> None:
        self.indice_seleccionado = indice
        self._actualizar_estilos()

    def pintar_celda(self, indice: int, color: str) -> None:
        self.colores[indice] = color
        self._actualizar_estilo_celda(indice)

    def reiniciar(self) -> None:
        self.colores = [None] * len(self.celdas)
        self.indice_seleccionado = None
        self._actualizar_estilos()

    def obtener_colores(self) -> list[Optional[str]]:
        return self.colores.copy()

    def _actualizar_estilos(self) -> None:
        for indice in range(len(self.celdas)):
            self._actualizar_estilo_celda(indice)

    def _actualizar_estilo_celda(self, indice: int) -> None:
        seleccionada = indice == self.indice_seleccionado
        color_fondo = self.colores[indice] or "#eeeeee"
        self.celdas[indice].setChecked(seleccionada)
        if seleccionada:
            borde, padding = "4px inset #32265f", "4px 2px 0px 4px"
        else:
            borde, padding = "2px outset #555555", "2px"
        self.celdas[indice].setStyleSheet(
            "QPushButton {"
            f"background-color: {color_fondo}; border: {borde}; border-radius: 3px;"
            f"color: #111111; padding: {padding};"
            "}"
            "QPushButton:hover { border-color: #7565a8; }"
        )

    def resizeEvent(self, event: QtGui.QResizeEvent) -> None:
        super().resizeEvent(event)
        ancho, alto, esp = max(1, self.width()), max(1, self.height()), self.espacio
        tam_w = (ancho - esp * (self.columnas + 1)) // self.columnas
        tam_h = (alto - esp * (self.filas + 1)) // self.filas
        tam = max(36, min(tam_w, tam_h, self.tamano_maximo))
        total_w = self.columnas * tam + (self.columnas - 1) * esp
        total_h = self.filas * tam + (self.filas - 1) * esp
        x0, y0 = max(0, (ancho - total_w) // 2), max(0, (alto - total_h) // 2)
        for indice, celda in enumerate(self.celdas):
            fila, col = divmod(indice, self.columnas)
            celda.setGeometry(x0 + col * (tam + esp), y0 + fila * (tam + esp), tam, tam)


# ----------------------------------------------------------------------
#  Animación de succión (se dibuja en el graphicsView de page_proceso)
# ----------------------------------------------------------------------
def camino_flechas() -> QtGui.QPainterPath:
    p = QtGui.QPainterPath()
    p.moveTo(0, 70); p.lineTo(0, -50)
    p.moveTo(-10, -38); p.lineTo(0, -50); p.lineTo(10, -38)
    p.moveTo(-36, 72); p.quadTo(-17, 60, -17, 20); p.lineTo(-17, 5)
    p.moveTo(-27, 15); p.lineTo(-17, 5); p.lineTo(-7, 15)
    p.moveTo(36, 72); p.quadTo(17, 60, 17, 20); p.lineTo(17, 5)
    p.moveTo(27, 15); p.lineTo(17, 5); p.lineTo(7, 15)
    return p


# ----------------------------------------------------------------------
#  B4.2 · Panel "LECTURA DE COLOR": las 3 casillas de recogida y lo que se leyó en cada una
# ----------------------------------------------------------------------
class PanelCasillas(QtWidgets.QWidget):
    COLOR_LEIDO = {"R": "#e53935", "G": "#43a047", "B": "#1e88e5", "N": "#2b2b2b", "X": "#757575"}
    TEXTO_LEIDO = {"R": "ROJO", "G": "VERDE", "B": "AZUL", "N": "VACIA", "X": "???"}

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(260, 150)
        self.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding, QtWidgets.QSizePolicy.Policy.Fixed)
        self.pedido: Optional[str] = None
        self.leidos: list[Optional[str]] = [None, None, None]
        self.leyendo: Optional[int] = None          # casilla 1..3 que se está leyendo
        self.fase = 0.0
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(40)
        self.timer.timeout.connect(self._animar)

    def reiniciar(self, pedido: Optional[str] = None) -> None:
        self.pedido, self.leidos, self.leyendo = pedido, [None, None, None], None
        self.timer.stop()
        self.update()

    def marcar_leyendo(self, casilla: int) -> None:
        if 1 <= casilla <= 3:
            self.leyendo = casilla
            self.leidos[casilla - 1] = None
            self.timer.start()
            self.update()

    def marcar_leido(self, casilla: int, color: str) -> None:
        if 1 <= casilla <= 3:
            self.leidos[casilla - 1] = color
            if self.leyendo == casilla:
                self.leyendo = None
                self.timer.stop()
            self.update()

    def _animar(self) -> None:
        self.fase = (self.fase + 0.04) % 1.0
        self.update()

    def paintEvent(self, evento) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        p.setFont(QtGui.QFont(FUENTE, 10, QtGui.QFont.Weight.Bold))
        p.setPen(QtGui.QColor("#f2f2f2"))
        titulo = "LECTURA DE COLOR"
        if self.pedido:
            titulo += f"  (se busca {self.TEXTO_LEIDO.get(self.pedido, self.pedido)})"
        p.drawText(QtCore.QRectF(0, 0, self.width(), 20), QtCore.Qt.AlignmentFlag.AlignLeft, titulo)
        lado = min((self.width() - 40) / 3, self.height() - 52)
        y0 = 26
        for i in range(3):
            x0 = 10 + i * (lado + 10)
            r = QtCore.QRectF(x0, y0, lado, lado)
            c = self.leidos[i]
            leyendo = self.leyendo == i + 1
            p.setBrush(QtGui.QColor(self.COLOR_LEIDO[c]) if c in self.COLOR_LEIDO else QtGui.QColor("#202020"))
            if leyendo:                              # borde amarillo que late + barra de escaneo
                alfa = int(120 + 135 * abs(math.sin(math.pi * self.fase)))
                p.setPen(QtGui.QPen(QtGui.QColor(255, 213, 79, alfa), 5))
            else:
                p.setPen(QtGui.QPen(QtGui.QColor("#9e9e9e"), 2))
            p.drawRect(r)
            if leyendo:
                yb = r.top() + 6 + (r.height() - 12) * (0.5 - 0.5 * math.cos(2 * math.pi * self.fase))
                p.setPen(QtGui.QPen(QtGui.QColor("#ffd54f"), 3))
                p.drawLine(QtCore.QPointF(r.left() + 6, yb), QtCore.QPointF(r.right() - 6, yb))
            p.setPen(QtGui.QColor("#ffffff"))
            p.drawText(r.adjusted(4, 2, 0, 0), QtCore.Qt.AlignmentFlag.AlignLeft | QtCore.Qt.AlignmentFlag.AlignTop,
                       str(i + 1))
            if c is not None and self.pedido and c in "RGB":     # visto = es el buscado, X = no
                pluma = QtGui.QPen(QtGui.QColor("#ffffff"), 4)
                pluma.setCapStyle(QtCore.Qt.PenCapStyle.RoundCap)
                p.setPen(pluma)
                cx, cy, d = r.center().x(), r.center().y(), lado * 0.22
                if c == self.pedido:
                    p.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(cx - d, cy), QtCore.QPointF(cx - d / 3, cy + d * 0.7),
                                                    QtCore.QPointF(cx + d, cy - d * 0.7)]))
                else:
                    p.drawLine(QtCore.QPointF(cx - d, cy - d), QtCore.QPointF(cx + d, cy + d))
                    p.drawLine(QtCore.QPointF(cx - d, cy + d), QtCore.QPointF(cx + d, cy - d))
            elif c == "X":
                p.setPen(QtGui.QColor("#ffffff"))
                p.drawText(r, QtCore.Qt.AlignmentFlag.AlignCenter, "?")
            p.setPen(QtGui.QColor("#ffd54f" if leyendo else "#f2f2f2"))
            texto = "leyendo..." if leyendo else (self.TEXTO_LEIDO.get(c, c) if c else "-")
            p.drawText(QtCore.QRectF(x0 - 5, y0 + lado + 3, lado + 10, 18), QtCore.Qt.AlignmentFlag.AlignHCenter, texto)
        p.end()


class IconoSuccion(QtCore.QObject):
    CICLO = 40.0

    def __init__(self, vista: QtWidgets.QGraphicsView):
        super().__init__(vista)
        self.vista = vista
        self.escena = QtWidgets.QGraphicsScene(self)
        self.escena.setSceneRect(-90, -135, 180, 265)
        vista.setScene(self.escena)
        vista.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        vista.installEventFilter(self)

        pluma = QtGui.QPen(QtGui.QColor("#9e9e9e"), 7)      # carcasa de la ventosa: gris claro (fondo oscuro)
        pluma.setJoinStyle(QtCore.Qt.PenJoinStyle.MiterJoin)
        pluma.setCapStyle(QtCore.Qt.PenCapStyle.FlatCap)
        carcasa = QtGui.QPainterPath()
        carcasa.moveTo(-48, 0); carcasa.lineTo(-48, -115); carcasa.lineTo(48, -115); carcasa.lineTo(48, 0)
        self.escena.addPath(carcasa, pluma)

        self.flechas = []
        for _ in range(2):
            item = QtWidgets.QGraphicsPathItem(camino_flechas())
            item.setBrush(QtGui.QBrush(QtCore.Qt.BrushStyle.NoBrush))
            self.escena.addItem(item)
            self.flechas.append(item)

        self.texto = QtWidgets.QGraphicsSimpleTextItem()
        fuente = QtGui.QFont()
        fuente.setPointSize(11)
        fuente.setBold(True)
        self.texto.setFont(fuente)
        self.escena.addItem(self.texto)

        self.fase = 0.0
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(30)
        self.timer.timeout.connect(self._animar)
        self.set_estado("REPOSO")

    def eventFilter(self, obj, evento):
        if obj is self.vista and evento.type() in (QtCore.QEvent.Type.Resize, QtCore.QEvent.Type.Show):
            self.vista.fitInView(self.escena.sceneRect(), QtCore.Qt.AspectRatioMode.KeepAspectRatio)
        return False

    def _animar(self):
        self.fase = (self.fase + 1.5) % self.CICLO
        for i, item in enumerate(self.flechas):
            p = (self.fase + i * self.CICLO / 2) % self.CICLO
            item.setY(self.CICLO / 2 - p)
            item.setOpacity(math.sin(math.pi * p / self.CICLO))

    def set_estado(self, estado: str):
        color = QtGui.QColor(COLORES_ESTADO.get(estado, "#9e9e9e"))
        pluma = QtGui.QPen(color, 5)
        pluma.setCapStyle(QtCore.Qt.PenCapStyle.RoundCap)
        pluma.setJoinStyle(QtCore.Qt.PenJoinStyle.RoundJoin)
        for item in self.flechas:
            item.setPen(pluma)
        if estado == "SUCCIONANDO":
            self.flechas[1].show()
            self.timer.start()
        else:
            self.timer.stop()
            self.flechas[0].setY(0)
            self.flechas[0].setOpacity(1.0)
            self.flechas[1].hide()
        self.texto.setText(estado)
        self.texto.setBrush(QtGui.QBrush(color))
        self.texto.setPos(-self.texto.boundingRect().width() / 2, 100)


# ----------------------------------------------------------------------
#  Puente con el brazo: secuenciador (protocolo v2) sobre MQTT o sobre el simulador.
#  El secuenciador y paho trabajan en sus propios hilos; las señales llevan los datos al hilo de Qt.
# ----------------------------------------------------------------------
class PuenteBrazo(QtCore.QObject):
    conectado = QtCore.Signal(bool, str)      # (conectado al broker, mensaje)
    estado_brazo = QtCore.Signal(str)         # online / offline
    evento = QtCore.Signal(object)            # dict del secuenciador (inicio, fase, wait, done, ...)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.transporte = None
        self.secuenciador: Optional[Secuenciador] = None
        self.simulador = None
        self.cliente = None                   # se mantiene el nombre del original: None = desconectado
        self.en_linea = False
        self._conectando = False
        self.sim_energizado = False           # M4: --sim-energizado (el simulador arranca como tras 'home')
        self.registro: Optional[RegistroProceso] = None   # R2: solo con la casilla de la SD marcada

    # --- conexión ---
    def conectar(self, host: str, puerto: int) -> None:
        """Conecta en otro hilo (TransporteMQTT espera hasta 5 s al broker y no debe congelar Qt)."""
        self.desconectar()
        self._conectando = True
        threading.Thread(target=self._conectar_hilo, args=(host, puerto), daemon=True).start()

    def _conectar_hilo(self, host: str, puerto: int) -> None:
        try:
            if host.lower() == "sim":
                from transporte import par_memoria
                from simulador_stm32 import SimuladorSTM32
                pc, brazo = par_memoria()
                sim = SimuladorSTM32(brazo.enviar, escala=1.0, log=lambda t: print(t))
                sim.energizado = self.sim_energizado
                brazo.on_linea = sim.entrada
                brazo.iniciar()
                self.simulador = sim
                t = pc
            else:
                from transporte import TransporteMQTT
                t = TransporteMQTT(host, puerto, rol="pc", cliente=f"iris-hmi-{socket.gethostname()}")
            archivo = RAIZ / "logs" / f"interfaz_{datetime.datetime.now():%Y%m%d_%H%M%S}.txt"
            sec = Secuenciador(t, self._al_evento, archivo_log=archivo)
            t.iniciar()
            if self.simulador is not None:
                self.simulador.iniciar()
                self._al_evento({"tipo": "conexion", "valor": "online"})
            self.transporte, self.secuenciador, self.cliente = t, sec, t
            self.conectado.emit(True, "Conectado (simulador)" if self.simulador else f"Conectado al broker {host}")
        except Exception as e:  # noqa: BLE001
            self.transporte = self.secuenciador = self.cliente = self.simulador = None
            self.conectado.emit(False, f"No se pudo conectar: {e}")
        finally:
            self._conectando = False

    def desconectar(self) -> None:
        if self.secuenciador is not None:
            self.secuenciador.cancelar()
        if self.simulador is not None:
            try:
                self.simulador.detener()
            except Exception:  # noqa: BLE001
                pass
        if self.transporte is not None:
            try:
                self.transporte.cerrar()
            except Exception:  # noqa: BLE001
                pass
        self.transporte = self.secuenciador = self.cliente = self.simulador = None
        self.en_linea = False

    def activo(self) -> bool:
        return self.transporte is not None

    # --- órdenes ---
    def iniciar_trabajo(self, trabajo) -> None:
        self.secuenciador.iniciar(trabajo)

    def corregido(self) -> None:
        if self.secuenciador is not None:
            self.secuenciador.corregido()

    def cancelar(self) -> None:
        """STOP: se envía $STOP de inmediato (seguridad) y el secuenciador cancela el trabajo."""
        self.publicar(P.STOP)
        if self.secuenciador is not None:
            self.secuenciador.cancelar()

    def manual(self, hacer_linea, que: str, contexto: Optional[dict] = None) -> bool:
        """M4: $MAN en otro hilo (el secuenciador espera el ACK). El resultado llega como evento 'manual':
        {que, error: código|None, falla: texto|None, contexto}. False si no hay conexión."""
        sec = self.secuenciador
        if sec is None:
            return False

        def hilo():
            r = {"tipo": "manual", "que": que, "error": None, "falla": None, "contexto": contexto or {}}
            try:
                r["error"] = sec.manual(hacer_linea, que)
            except FallaTrabajo as e:
                r["falla"] = str(e)
            except Exception as e:  # noqa: BLE001
                r["falla"] = f"error interno: {e!r}"
            self.evento.emit(r)
        threading.Thread(target=hilo, daemon=True).start()
        return True

    def manual_bloqueante(self, hacer_linea, que: str) -> tuple[Optional[str], Optional[str]]:
        """M4: igual que manual() pero espera aquí (para 'Soltar y cerrar'). Devuelve (error, falla)."""
        if self.secuenciador is None:
            return None, "sin conexión"
        fin = time.monotonic() + 3.0                 # si se acaba de cancelar un trabajo, esperar a que termine
        while self.secuenciador._corriendo.is_set() and time.monotonic() < fin:
            time.sleep(0.05)
        try:
            return self.secuenciador.manual(hacer_linea, que), None
        except FallaTrabajo as e:
            return None, str(e)

    def publicar(self, linea: str) -> bool:
        if self.transporte is None:
            return False
        print(f"TX {linea}")
        reg = self.registro
        if reg is not None:                   # R2 ($STOP de la interfaz, etc.)
            reg.linea("TX", linea)
        self.transporte.enviar(linea)
        return True

    # --- eventos del secuenciador (hilo del secuenciador o de paho) ---
    def _al_evento(self, e: dict) -> None:
        reg = self.registro
        if reg is not None:                           # R2: el registro del proceso ve lo mismo que la consola
            reg.evento(e)
            if e["tipo"] == "fin":                    # el proceso terminó: se suelta y viaja con el evento
                self.registro = None
                e = dict(e, registro=reg)
        if e["tipo"] == "log":
            print(f"{e['dir']} {e['linea']}")         # consola: cada línea enviada/recibida
            return
        if e["tipo"] == "conexion":
            self.en_linea = e["valor"] == "online"
            self.estado_brazo.emit(e["valor"])
            return
        self.evento.emit(e)


def ips_locales() -> list[str]:
    ips = ["localhost"]
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in ips and not ip.startswith("127."):
                ips.append(ip)
    except OSError:
        pass
    return ips


# ----------------------------------------------------------------------
#  Ventana principal
# ----------------------------------------------------------------------
# ---------------- M4b: dibujos del MODO MANUAL (QPainter, como PanelCasillas) ----------------
C_FONDO, C_PANEL, C_TEXTO, C_TENUE = "#202020", "#2b2b2b", "#f2f2f2", "#9e9e9e"
# M4c: los únicos acentos son los colores de los cubos (dict COLORES). VERDE = OK/seguro, ROJO = peligro/
# detener, AZUL = información/movimiento. Grises solo para neutros.
C_ROJO, C_VERDE, C_AZUL = COLORES["ROJO"], COLORES["VERDE"], COLORES["AZUL"]
C_NEUTRO = "#3a3a3a"                # marcadores sin color (H, T, celdas, torre)
MAPA_J1_0_A_LA_DERECHA = True       # mapa: J1 = 0° se dibuja a la derecha de la base (False = espejo)


def _sin_tildes(t: str) -> str:
    return t.translate(SIN_TILDES).replace("°", "")


class Indicadores(QtWidgets.QWidget):
    """Fila de LEDs: [(título, valor, color o None = apagado), ...]."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(34)
        self.leds: list[tuple[str, str, Optional[str]]] = []

    def poner(self, leds: list[tuple[str, str, Optional[str]]]) -> None:
        if leds != self.leds:
            self.leds = leds
            self.update()

    def valor(self, titulo: str) -> str:
        return next((v for t, v, _ in self.leds if t == titulo), "")

    def paintEvent(self, evento) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor(C_PANEL))
        if not self.leds:
            return
        ancho = self.width() / len(self.leds)
        for i, (titulo, valor, color) in enumerate(self.leds):
            x0, cy = i * ancho + 10, self.height() / 2
            if color:                                           # halo + LED encendido
                halo = QtGui.QRadialGradient(QtCore.QPointF(x0 + 8, cy), 14)
                c = QtGui.QColor(color)
                c.setAlpha(150)
                halo.setColorAt(0, c)
                halo.setColorAt(1, QtGui.QColor(0, 0, 0, 0))
                p.setPen(QtCore.Qt.PenStyle.NoPen)
                p.setBrush(halo)
                p.drawEllipse(QtCore.QPointF(x0 + 8, cy), 14, 14)
                p.setBrush(QtGui.QColor(color))
            else:
                p.setBrush(QtGui.QColor("#3a3a3a"))
            p.setPen(QtGui.QPen(QtGui.QColor("#111111"), 1.5))
            p.drawEllipse(QtCore.QPointF(x0 + 8, cy), 7, 7)
            p.setPen(QtGui.QColor(C_TENUE))
            p.setFont(QtGui.QFont(FUENTE, 7))
            p.drawText(QtCore.QRectF(x0 + 22, 1, ancho - 26, cy), QtCore.Qt.AlignmentFlag.AlignBottom, titulo)
            p.setPen(QtGui.QColor(color or C_TEXTO))
            p.setFont(QtGui.QFont(FUENTE, 9, QtGui.QFont.Weight.Bold))
            p.drawText(QtCore.QRectF(x0 + 22, cy, ancho - 26, cy), QtCore.Qt.AlignmentFlag.AlignTop,
                       _sin_tildes(valor))


class MapaArea(QtWidgets.QWidget):
    """Vista superior: base abajo al centro, arco de J1 0–180°, un marcador por pose (clic = seleccionar)."""
    seleccionado = QtCore.Signal(str)
    COLOR_REC = {"R": C_ROJO, "G": C_VERDE, "B": C_AZUL}

    def __init__(self, poses: dict[str, list[float]], parent=None):
        super().__init__(parent)
        self.poses = dict(poses)
        self.poses.setdefault("home", list(POSE_HOME_GRADOS))
        self.sel: Optional[str] = None
        self.j1_actual: Optional[float] = None
        self.setMinimumSize(420, 235)
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)

    def nombres(self) -> list[str]:
        return [m[0] for m in self.marcadores()]

    def _geom(self) -> tuple[float, float, float]:
        cx, cy = self.width() / 2, self.height() - 20
        return cx, cy, max(40.0, min(self.width() / 2 - 30, (self.height() - 64) / 1.14))

    def _punto(self, j1: float, frac: float) -> QtCore.QPointF:
        cx, cy, r = self._geom()
        a = math.radians(j1 if MAPA_J1_0_A_LA_DERECHA else 180.0 - j1)
        return QtCore.QPointF(cx + r * frac * math.cos(a), cy - r * frac * math.sin(a))

    def marcadores(self) -> list[tuple[str, str, QtCore.QRectF, str]]:
        """[(nombre, forma, rectángulo, color)]; forma = circulo | cuadro | rombo | triangulo | punto."""
        out = []
        prom = lambda ns: sum(self.poses[n][0] for n in ns) / len(ns)  # noqa: E731
        lado, sep = 17.0, 3.0
        for n, g in self.poses.items():
            if n == "home":                                          # H y T junto a la base
                c = self._punto(112, 0.27)
                out.append((n, "rombo", QtCore.QRectF(c.x() - 11, c.y() - 11, 22, 22), C_NEUTRO))
            elif n.startswith("rec_") and n[4:5] in self.COLOR_REC:
                c = self._punto(g[0], 0.55)
                out.append((n, "circulo", QtCore.QRectF(c.x() - 11, c.y() - 11, 22, 22), self.COLOR_REC[n[4]]))
            elif n == "transporte":                                  # T: J2..J5 de transporte, J1 actual
                c = self._punto(68, 0.27)
                out.append((n, "cuadro", QtCore.QRectF(c.x() - 10, c.y() - 10, 20, 20), C_NEUTRO))
        celdas = sorted(n for n in self.poses if re.fullmatch(r"celda[1-4]_dep", n))
        if celdas:                                                   # 2x2: celda1 = 00, celda2 = 01, celda3 = 10...
            c = self._punto(prom(celdas), 0.90)
            for n in celdas:
                k = int(n[5]) - 1
                fila, col = k // 2, k % 2
                x = c.x() + (col - 1) * (lado + sep) + sep / 2
                y = c.y() + (fila - 1) * (lado + sep) + sep / 2
                out.append((n, "cuadro", QtCore.QRectF(x, y, lado, lado), C_NEUTRO))
        torres = sorted(n for n in self.poses if re.fullmatch(r"torre[1-3]_dep", n))
        if torres:                                                   # apilada: torre1 = nivel de la base (abajo)
            c = self._punto(prom(torres), 0.36)
            for n in torres:
                k = int(n[5]) - 1
                y = c.y() + lado / 2 - (k + 1) * (lado + 1)
                out.append((n, "cuadro", QtCore.QRectF(c.x() - lado / 2, y + lado / 2, lado, lado), C_NEUTRO))
        conocidos = {m[0] for m in out}
        for n, g in self.poses.items():                              # poses con otros nombres: un punto
            if n not in conocidos:
                c = self._punto(g[0], 0.64)
                out.append((n, "punto", QtCore.QRectF(c.x() - 6, c.y() - 6, 12, 12), C_TENUE))
        return out

    def _grupos(self) -> list[tuple[str, list[QtCore.QRectF], str]]:
        """Etiquetas de grupo: (texto, rectángulos del grupo, 'arriba' | 'arriba_der' | 'arco')."""
        m = self.marcadores()
        grupos = [("recogida", [r for n, _, r, _ in m if n.startswith("rec_")], "arco"),
                  ("depósito", [r for n, _, r, _ in m if n.startswith("celda")], "arriba_der"),
                  ("torre", [r for n, _, r, _ in m if n.startswith("torre")], "arriba")]
        return [g for g in grupos if g[1]]

    def centro_de(self, nombre: str) -> Optional[QtCore.QPoint]:
        for n, _, r, _ in self.marcadores():
            if n == nombre:
                return r.center().toPoint()
        return None

    def seleccionar(self, nombre: Optional[str], avisar: bool = False) -> None:
        self.sel = nombre
        self.update()
        if avisar and nombre:
            self.seleccionado.emit(nombre)

    def poner_j1(self, j1: Optional[float]) -> None:
        self.j1_actual = j1
        self.update()

    def mousePressEvent(self, evento) -> None:
        pos = evento.position()
        for n, _, r, _ in reversed(self.marcadores()):
            if r.adjusted(-3, -3, 3, 3).contains(pos):
                self.seleccionar(n, avisar=True)
                return

    def paintEvent(self, evento) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor(C_PANEL))
        activo = self.isEnabled()
        cx, cy, r = self._geom()
        p.setFont(QtGui.QFont(FUENTE, 9, QtGui.QFont.Weight.Bold))
        p.setPen(QtGui.QColor(C_TEXTO))
        p.drawText(QtCore.QRectF(8, 4, self.width() - 16, 16), QtCore.Qt.AlignmentFlag.AlignLeft,
                   "MAPA DEL AREA (vista superior)")
        # arco de J1 con marcas cada 30°
        p.setBrush(QtCore.Qt.BrushStyle.NoBrush)
        for frac, estilo in ((1.0, QtCore.Qt.PenStyle.SolidLine), (0.55, QtCore.Qt.PenStyle.DotLine)):
            p.setPen(QtGui.QPen(QtGui.QColor("#555555"), 1.5, estilo))
            p.drawArc(QtCore.QRectF(cx - r * frac, cy - r * frac, 2 * r * frac, 2 * r * frac), 0, 180 * 16)
        p.drawLine(QtCore.QPointF(cx - r - 6, cy), QtCore.QPointF(cx + r + 6, cy))
        p.setFont(QtGui.QFont(FUENTE, 7))
        for g in range(0, 181, 30):
            a, b = self._punto(g, 1.0), self._punto(g, 1.06)
            p.setPen(QtGui.QPen(QtGui.QColor("#777777"), 1.5))
            p.drawLine(a, b)
            t = self._punto(g, 1.14)
            p.setPen(QtGui.QColor(C_TENUE))
            p.drawText(QtCore.QRectF(t.x() - 14, t.y() - 7, 28, 14), QtCore.Qt.AlignmentFlag.AlignCenter, str(g))
        # J1 actual (último movimiento aceptado)
        if self.j1_actual is not None:
            pluma = QtGui.QPen(QtGui.QColor(C_AZUL), 3.5)
            pluma.setCapStyle(QtCore.Qt.PenCapStyle.RoundCap)
            p.setPen(pluma)
            p.drawLine(QtCore.QPointF(cx, cy), self._punto(self.j1_actual, 1.0))
        # base
        p.setPen(QtGui.QPen(QtGui.QColor("#111111"), 1.5))
        p.setBrush(QtGui.QColor("#555555"))
        p.drawPie(QtCore.QRectF(cx - 16, cy - 16, 32, 32), 0, 180 * 16)
        # marcadores
        p.setFont(QtGui.QFont(FUENTE, 7, QtGui.QFont.Weight.Bold))
        for n, forma, rc, color in self.marcadores():
            neutro = color == C_NEUTRO
            col = QtGui.QColor(color if activo else "#2b2b2b")
            p.setPen(QtGui.QPen(QtGui.QColor(C_TEXTO if neutro and activo else "#111111" if activo else "#666666"), 1.5))
            p.setBrush(col)
            c = rc.center()
            if forma == "circulo":
                p.drawEllipse(rc)
                texto = n[4]
            elif forma == "rombo":
                p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(c.x(), rc.top()), QtCore.QPointF(rc.right(), c.y()),
                                               QtCore.QPointF(c.x(), rc.bottom()), QtCore.QPointF(rc.left(), c.y())]))
                texto = "H"
            elif forma == "triangulo":
                p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(c.x(), rc.top()), QtCore.QPointF(rc.right(), rc.bottom()),
                                               QtCore.QPointF(rc.left(), rc.bottom())]))
                texto = ""
            elif forma == "cuadro":
                p.drawRect(rc)
                texto = "T" if n == "transporte" else n[5]
            else:
                p.drawEllipse(rc)
                texto = ""
            if texto:
                p.setPen(QtGui.QColor(C_TEXTO if neutro else "#111111") if activo else QtGui.QColor("#777777"))
                p.drawText(rc, QtCore.Qt.AlignmentFlag.AlignCenter, texto)
            if n == self.sel:                                       # aro blanco grueso
                p.setBrush(QtCore.Qt.BrushStyle.NoBrush)
                p.setPen(QtGui.QPen(QtGui.QColor("#ffffff"), 4))
                p.drawEllipse(c, rc.width() / 2 + 6, rc.height() / 2 + 6)
        # etiquetas de grupo
        p.setFont(QtGui.QFont(FUENTE, 7))
        p.setPen(QtGui.QColor(C_TENUE))
        for texto, rects, donde in self._grupos():
            caja = rects[0]
            for rc in rects[1:]:
                caja = caja.united(rc)
            if donde == "arriba":
                r_txt = QtCore.QRectF(caja.center().x() - 40, caja.top() - 15, 80, 13)
            elif donde == "arriba_der":                              # libre del aro y de la marca 150
                r_txt = QtCore.QRectF(caja.center().x() - 2, caja.top() - 24, 80, 13)
            else:                                                    # recogida: por fuera del arco punteado
                j1 = sum(self.poses[n][0] for n in ("rec_R_pick", "rec_G_pick", "rec_B_pick")
                         if n in self.poses) / max(1, len(rects))
                c = self._punto(j1 + 12, 0.70)
                r_txt = QtCore.QRectF(c.x() - 40, c.y() - 7, 80, 14)
            alin = QtCore.Qt.AlignmentFlag.AlignLeft if donde == "arriba_der" else QtCore.Qt.AlignmentFlag.AlignCenter
            p.drawText(r_txt, alin | QtCore.Qt.AlignmentFlag.AlignVCenter, _sin_tildes(texto))
        # leyenda
        p.setPen(QtGui.QColor(C_TENUE))
        p.drawText(QtCore.QRectF(8, 20, self.width() - 16, 14), QtCore.Qt.AlignmentFlag.AlignLeft,
                   "clic = seleccionar   |   linea azul = J1 actual")
        if self.sel:
            p.setPen(QtGui.QColor(C_TEXTO))
            p.drawText(QtCore.QRectF(8, 20, self.width() - 16, 14), QtCore.Qt.AlignmentFlag.AlignRight, self.sel)


class DeslizadorEje(QtWidgets.QWidget):
    """Deslizador 0–180° con los topes de calibracion_B3.2.json marcados. Solo cambia el valor (no mueve nada)."""
    cambiado = QtCore.Signal(float)
    MARGEN = 10

    def __init__(self, lo: float, hi: float, parent=None):
        super().__init__(parent)
        self.lo, self.hi, self.valor = lo, hi, lo
        self.setMinimumSize(170, 26)
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)

    def poner(self, v: float) -> None:
        self.valor = min(max(v, self.lo), self.hi)
        self.update()

    def _x(self, g: float) -> float:
        return self.MARGEN + (self.width() - 2 * self.MARGEN) * g / 180.0

    def _desde_x(self, x: float) -> float:
        g = (x - self.MARGEN) / max(1.0, self.width() - 2 * self.MARGEN) * 180.0
        return round(min(max(g, self.lo), self.hi), 1)

    def mousePressEvent(self, evento) -> None:
        self._arrastrar(evento.position().x())

    def mouseMoveEvent(self, evento) -> None:
        self._arrastrar(evento.position().x())

    def _arrastrar(self, x: float) -> None:
        v = self._desde_x(x)
        if v != self.valor:
            self.valor = v
            self.update()
            self.cambiado.emit(v)

    def paintEvent(self, evento) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        activo = self.isEnabled()
        cy = self.height() / 2 - 3
        x0, x1 = self._x(0), self._x(180)
        p.setPen(QtCore.Qt.PenStyle.NoPen)
        p.setBrush(QtGui.QColor("#3a3a3a"))
        p.drawRoundedRect(QtCore.QRectF(x0, cy - 3, x1 - x0, 6), 3, 3)
        fuera = QtGui.QColor(C_ROJO)
        fuera.setAlpha(110 if activo else 50)
        p.setBrush(QtGui.QBrush(fuera, QtCore.Qt.BrushStyle.BDiagPattern))
        if self.lo > 0:
            p.drawRect(QtCore.QRectF(x0, cy - 5, self._x(self.lo) - x0, 10))
        if self.hi < 180:
            p.drawRect(QtCore.QRectF(self._x(self.hi), cy - 5, x1 - self._x(self.hi), 10))
        p.setBrush(QtGui.QColor(C_AZUL if activo else "#4a4a4a"))
        p.drawRoundedRect(QtCore.QRectF(self._x(self.lo), cy - 3, self._x(self.hi) - self._x(self.lo), 6), 3, 3)
        p.setFont(QtGui.QFont(FUENTE, 7))
        for g in (self.lo, self.hi):                                 # topes
            x = self._x(g)
            p.setPen(QtGui.QPen(QtGui.QColor(C_TEXTO if activo else "#666666"), 2))
            p.drawLine(QtCore.QPointF(x, cy - 7), QtCore.QPointF(x, cy + 7))
            p.setPen(QtGui.QColor(C_TENUE))
            p.drawText(QtCore.QRectF(x - 16, cy + 7, 32, 10), QtCore.Qt.AlignmentFlag.AlignCenter, f"{g:g}")
        x = self._x(self.valor)                                      # perilla
        p.setPen(QtGui.QPen(QtGui.QColor("#111111"), 2))
        p.setBrush(QtGui.QColor("#ffffff" if activo else "#555555"))
        p.drawEllipse(QtCore.QPointF(x, cy), 7, 7)


class HMI(QtWidgets.QMainWindow):
    # CEL2b: "Brazo real" no se puede cambiar con un trabajo en curso (lanzado desde la PC o desde el celular).
    # en_proceso es una propiedad para que cada cambio (inicio, fin, cancelación, STOP, cierre) lo aplique al momento.
    @property
    def en_proceso(self) -> bool:
        return self._en_proceso

    @en_proceso.setter
    def en_proceso(self, valor: bool) -> None:
        self._en_proceso = bool(valor)
        chk = getattr(self, "chk_brazo_real", None)
        if chk is not None:
            chk.setEnabled(not self._en_proceso)
            chk.setToolTip("No se puede cambiar con un trabajo en curso." if self._en_proceso else
                           "Marcado: la STM32 mueve los servos y usa los sensores reales.\n"
                           "Antes: $HOME en la consola de la STM32 con el brazo sostenido en vertical.")
        chk_us = getattr(self, "chk_usar_us", None)                  # US0: tampoco a mitad de un trabajo
        if chk_us is not None:
            chk_us.setEnabled(not self._en_proceso)

    def __init__(self):
        super().__init__()
        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)
        self.setMinimumSize(700, 540)

        # Estado de la configuración
        self.color_actual = {"apilar": None, "paletizar": None}
        self.indice_actual = {"apilar": None, "paletizar": None}
        self.configuracion_apilar: list[Optional[str]] = [None] * 3
        self.configuracion_paletizar: list[Optional[str]] = [None] * len(CELDAS_PALETIZAR)

        # Estado del proceso automático (lo ejecuta la ESP32-S3)
        self.en_proceso = False
        self._tarea_confirmada = False
        self.total_cubos = 0

        # Muestreo de succión
        self.estado_bomba = "REPOSO"
        self.muestreando = False
        self.sesion_id: Optional[int] = None
        self.db: Optional[sqlite3.Connection] = None
        self.reloj_muestreo = QtCore.QElapsedTimer()
        self.t_anterior = 0.0
        self.vacio_est = 0.0
        self.n_muestras = 0
        self.t_succion = 0.0
        self.n_ciclos = 0
        self._bomba_anterior = 0
        self.timer_muestreo = QtCore.QTimer(self)
        self.timer_muestreo.timeout.connect(self._tomar_muestra)
        self._init_db()

        # Brazo (secuenciador sobre MQTT o simulador). Se conserva el nombre self.mqtt del original.
        self.mqtt = PuenteBrazo(self)
        self.mqtt.conectado.connect(self._al_cambiar_broker)
        self.mqtt.evento.connect(self._al_evento)
        self.mqtt.estado_brazo.connect(self._al_cambiar_brazo)
        self.trabajo = None
        self.dialogo_wait: Optional[QtWidgets.QMessageBox] = None
        self.broker_activo = False
        self.paro_activo = False
        self.estado_stat = "-"              # M4: estado de la STM32 según el último $STAT
        self.vac_stat = 0                   # M4: VAC del último $STAT (1 = bomba encendida)
        self.carpeta_registro: Optional[Path] = None   # R2: se recuerda mientras la interfaz esté abierta
        self.carpeta_tmp_registro: Optional[Path] = None   # R2: copia de seguridad (None = %TEMP%; la prueba la cambia)
        # CEL2: control desde el celular
        self.srv_movil: Optional[MOV.ServidorMovil] = None
        self.puerto_movil = MOV.PUERTO_MOVIL                  # la prueba usa un puerto libre
        self._pin_movil_anterior: Optional[str] = None
        self._direcciones_movil: list[tuple[str, str]] = []
        self._pedido_actual: Optional[MOV.Pedido] = None    # pedido del celular que se está ejecutando
        self._atendiendo_pedidos = False
        self._bloqueo_movil = False                          # True mientras un celular tiene el mando
        self._boton_wait_ok: Optional[QtWidgets.QAbstractButton] = None
        self.wait_actual: Optional[dict] = None              # ventana de espera abierta (para el celular)
        self.fase_actual = ""
        self.cubo_actual = 0
        self.cubos_hechos = 0
        self.modo_proceso: Optional[str] = None
        self.avisos_movil: list[dict] = []
        self._n_aviso_movil = 0

        self._completar_interfaz()
        self._preparar_pagina_admin()
        self._crear_opcion_registro()                                # R2
        self._crear_opcion_movil()                                   # CEL2
        self._conectar_eventos()
        self._actualizar_textos_conexion()
        self.ui.stackedWidget.setCurrentWidget(self.ui.page_inicio)
        self.statusBar().showMessage("Selecciona APILAR o PALETIZAR para comenzar.", 5000)

    # ---------------- Piezas que se agregan por código ----------------
    def _completar_interfaz(self) -> None:
        ui = self.ui
        # Cuadrículas dentro de los contenedores diseñados en Qt Designer
        # Apilar: de arriba hacia abajo los índices 0,1,2 se muestran como 3,2,1 (la base es el 1)
        self.grid_apilar = CuadriculaPintable(3, 1, etiquetas=["3", "2", "1"])
        # Paletizar: matriz 2x2 (antes 3x3). Cuadros 1..4 = celdas 00, 01, 10, 11 por filas
        # (vistas desde el operario) = celda1_dep..celda4_dep de la calibración.
        self.grid_paletizar = CuadriculaPintable(LADO_MATRIZ, LADO_MATRIZ)
        for contenedor, grid in ((ui.contenedor_grid_apilar, self.grid_apilar),
                                 (ui.contenedor_grid_paletizar, self.grid_paletizar)):
            capa = QtWidgets.QVBoxLayout(contenedor)
            capa.setContentsMargins(0, 0, 0, 0)
            capa.addWidget(grid)

        # Botones de color agrupados (solo uno marcado a la vez)
        self.botones_color = {
            "apilar": {"AZUL": ui.btn_apilarazul, "VERDE": ui.btn_apilarverde, "ROJO": ui.btn_apilarrojo},
            "paletizar": {"AZUL": ui.btn_paletizarazul, "VERDE": ui.btn_paletizarverde,
                          "ROJO": ui.btn_paletizarrojo},
        }
        self.grupos_color = {}
        for modo, botones in self.botones_color.items():
            grupo = QtWidgets.QButtonGroup(self)
            grupo.setExclusive(True)
            for boton in botones.values():
                boton.setCursor(QtGui.QCursor(QtCore.Qt.CursorShape.PointingHandCursor))
                grupo.addButton(boton)
            self.grupos_color[modo] = grupo

        # Imágenes del menú (si existen junto a main.py)
        self._cargar_imagen(ui.img_apilado, ("APLADO.png", "APILADO.png", "apilado.png"))
        self._cargar_imagen(ui.img_paletizado, ("PALETIZADO.png", "Paletizado.png", "paletizado.png"))

        # Barra de progreso y animación
        ui.progressBar.setRange(0, 100)
        ui.progressBar.setValue(0)
        self.icono = IconoSuccion(ui.graphicsView)
        self.panel_casillas = PanelCasillas(ui.page_proceso)            # B4.2: debajo de la fase
        ui.layoutInfoProceso.insertWidget(ui.layoutInfoProceso.indexOf(ui.lbl_fase) + 1, self.panel_casillas)

        # Gráfica del muestreo (QtCharts, como en visualizacion.py / ejemplo_integrador.py)
        self._crear_grafica()

        # Estado de sensores y conexión siempre visibles
        self.lbl_sensores = QtWidgets.QLabel("Color: - | Dist: -")
        self.lbl_estado_barra = QtWidgets.QLabel()
        self.statusBar().addPermanentWidget(self.lbl_sensores)
        self.statusBar().addPermanentWidget(self.lbl_estado_barra)
        # D6 (11 nov): selector del modo del brazo. Marcado -> al empezar se envía $SIM,BRAZO,1 y $SIM,SENSOR,1
        # (la STM32 MUEVE LOS SERVOS); sin marcar -> $SIM,BRAZO,0 (fases por tiempo, no se mueve nada).
        self.chk_brazo_real = QtWidgets.QCheckBox("Brazo real")
        self.chk_brazo_real.setToolTip("Marcado: la STM32 mueve los servos y usa los sensores reales.\n"
                                       "Antes: $HOME en la consola de la STM32 con el brazo sostenido en vertical.")
        self.chk_brazo_real.clicked.connect(self._al_pulsar_brazo_real)
        self.statusBar().addPermanentWidget(self.chk_brazo_real)
        # US0 (27 nov): HC-SR04 dañado. Desmarcada -> $SIM,US,0 al conectar y al empezar cada trabajo: la STM32
        # baja a cada casilla y decide el sensor de color. Marcada (por defecto) -> $SIM,US,1 al empezar.
        self.chk_usar_us = QtWidgets.QCheckBox("Usar ultrasonido")
        self.chk_usar_us.setChecked(True)
        self.chk_usar_us.setToolTip("Marcada: el HC-SR04 decide si hay cubo en cada casilla.\n"
                                    "Desmarcada: se envía $SIM,US,0; el brazo baja a cada casilla y decide el "
                                    "sensor de color.")
        self.chk_usar_us.toggled.connect(lambda m: self.chk_usar_us.setStyleSheet(
            "" if m else f"color: {COLOR_MAL}; font-weight: bold;"))
        self.statusBar().addPermanentWidget(self.chk_usar_us)
        self._crear_panel_manual()                                   # M4

        app = QtWidgets.QApplication.instance()
        app.setStyle("Fusion")
        app.setPalette(paleta_oscura())
        app.setStyleSheet(ESTILO_OSCURO)
        # Etiqueta con fondo claro del diseño: su texto se queda oscuro
        ui.label_tueleccionestaenproceso.setStyleSheet("background-color: #dcfefe; padding: 14px; color: #111111;")

    def _crear_grafica(self) -> None:
        self.serie_vacio = QLineSeries()
        self.serie_vacio.setName("Vacio estimado (%)")
        pluma = QtGui.QPen(QtGui.QColor("#6960a8"), 2.5)
        self.serie_vacio.setPen(pluma)

        self.serie_bomba = QLineSeries()
        self.serie_bomba.setName("Bomba encendida")
        pluma = QtGui.QPen(QtGui.QColor("#2e7d32"), 2)
        pluma.setStyle(QtCore.Qt.PenStyle.DashLine)
        self.serie_bomba.setPen(pluma)

        self.chart = QChart()
        self.chart.addSeries(self.serie_vacio)
        self.chart.addSeries(self.serie_bomba)
        self.chart.setTitle("Muestreo de succion")
        self.chart.legend().setAlignment(QtCore.Qt.AlignmentFlag.AlignBottom)
        blanco = QtGui.QColor("#f2f2f2")
        self.chart.setBackgroundBrush(QtGui.QBrush(QtGui.QColor("#2b2b2b")))
        self.chart.setTitleBrush(QtGui.QBrush(blanco))
        self.chart.legend().setLabelColor(blanco)

        self.eje_x = QValueAxis()
        self.eje_x.setTitleText("Tiempo (s)")
        self.eje_x.setRange(0, VENTANA_GRAFICA_S)
        self.eje_x.setLabelFormat("%.0f")
        self.eje_x.setTickCount(7)
        self.chart.addAxis(self.eje_x, QtCore.Qt.AlignmentFlag.AlignBottom)

        self.eje_y = QValueAxis()
        self.eje_y.setTitleText("%")
        self.eje_y.setRange(0, 100)
        self.eje_y.setTickCount(6)
        self.eje_y.setLabelFormat("%.0f")
        self.chart.addAxis(self.eje_y, QtCore.Qt.AlignmentFlag.AlignLeft)

        for serie in (self.serie_vacio, self.serie_bomba):
            serie.attachAxis(self.eje_x)
            serie.attachAxis(self.eje_y)
        for eje in (self.eje_x, self.eje_y):
            eje.setLabelsBrush(QtGui.QBrush(blanco))
            eje.setTitleBrush(QtGui.QBrush(blanco))
            eje.setGridLineColor(QtGui.QColor("#555555"))

        self.chart_view = QChartView(self.chart)
        self.chart_view.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        capa = QtWidgets.QVBoxLayout(self.ui.contenedor_grafica)
        capa.setContentsMargins(0, 0, 0, 0)
        capa.addWidget(self.chart_view)
        self.ui.lbl_db.setText(f"Base de datos: {ARCHIVO_DB.name}")

    # ---------------- M4 / M4b: página MODO MANUAL ----------------
    def _crear_panel_manual(self) -> None:
        """Página nueva en el stackedWidget (no toca el .ui) y botón MODO MANUAL en ADMINISTRAR.
        M4b/M4c: indicadores LED, mapa del área clicable y deslizadores (todo con QPainter)."""
        ui = self.ui
        lim = cargar_limites() or [(0.0, 180.0)] * 5
        self.limites_man = [(round(lo, 1), round(hi, 1)) for lo, hi in lim]
        self.poses_man = self._cargar_poses_manual()
        self.sel_man: Optional[str] = None            # pose elegida en el mapa
        self.pose_man_actual: Optional[list[float]] = None   # último movimiento aceptado (None = desconocida)
        self.servos_man: Optional[bool] = None        # True tras MOVE/HOME aceptado, False tras NOHOME
        self.man_mov_hasta = 0.0                      # fin estimado del movimiento manual (monotonic)
        self.man_error: Optional[tuple[str, float]] = None   # (código, hora) del último error
        self.pose_T: Optional[list[float]] = None    # M4c: lo que llenó el marcador T (transporte con el J1 actual)

        self.page_manual = QtWidgets.QWidget()
        self.page_manual.setObjectName("page_manual")
        capa = QtWidgets.QVBoxLayout(self.page_manual)
        capa.setSpacing(6)
        fila = QtWidgets.QHBoxLayout()
        titulo = QtWidgets.QLabel("MODO MANUAL")
        titulo.setStyleSheet("font-family: Terminal; font-size: 16pt;")
        fila.addWidget(titulo)
        fila.addStretch(1)
        capa.addLayout(fila)

        self.ind_man = Indicadores()
        capa.addWidget(self.ind_man)

        self.mapa_man = MapaArea(self.poses_man)
        capa.addWidget(self.mapa_man, 1)

        self.lbl_man_sel = QtWidgets.QLabel()
        self.lbl_man_sel.setStyleSheet(f"color: {C_TEXTO}; font-weight: bold;")
        capa.addWidget(self.lbl_man_sel)

        rej = QtWidgets.QGridLayout()
        rej.setVerticalSpacing(2)
        self.spn_man: list[QtWidgets.QDoubleSpinBox] = []
        self.desl_man: list[DeslizadorEje] = []
        self.pasos_man: list[QtWidgets.QPushButton] = []
        for i, nombre in enumerate(NOMBRES_EJES):
            lo, hi = self.limites_man[i]
            rej.addWidget(QtWidgets.QLabel(nombre), i, 0)
            d = DeslizadorEje(lo, hi)
            rej.addWidget(d, i, 1)
            for k, paso in enumerate((-5, -1, +1, +5)):
                b = QtWidgets.QPushButton(f"{paso:+d}".replace("-", "−"))
                b.setFixedWidth(38)
                b.setStyleSheet("QPushButton { background: #3a3a3a; color: #f2f2f2; border: 1px solid #555555; "
                                "border-radius: 3px; min-height: 18px; } QPushButton:pressed { background: #55aaff; }"
                                "QPushButton:disabled { color: #666666; }")
                b.setAutoRepeat(True)
                b.clicked.connect(lambda _=False, i=i, paso=paso: self.spn_man[i].setValue(self.spn_man[i].value() + paso))
                rej.addWidget(b, i, 2 + k)
                self.pasos_man.append(b)
            s = QtWidgets.QDoubleSpinBox()
            s.setDecimals(1)
            s.setRange(lo, hi)
            s.setSingleStep(1.0)
            s.setSuffix(" °")
            s.setKeyboardTracking(False)
            s.setFixedWidth(84)
            s.setValue(min(max(POSE_HOME_GRADOS[i], lo), hi))
            d.poner(s.value())
            d.cambiado.connect(s.setValue)
            s.valueChanged.connect(lambda _v, i=i: self._man_angulos_cambiados(i))
            rej.addWidget(s, i, 6)
            self.spn_man.append(s)
            self.desl_man.append(d)
        rej.setColumnStretch(1, 1)
        capa.addLayout(rej)

        fila = QtWidgets.QHBoxLayout()
        self.btn_man_agarrar = QtWidgets.QPushButton("AGARRAR")
        self.btn_man_soltar = QtWidgets.QPushButton("SOLTAR")
        self.btn_man_ir = QtWidgets.QPushButton("IR A LA SELECCIÓN")
        self.btn_man_home = QtWidgets.QPushButton("HOME")
        self.btn_man_stop = QtWidgets.QPushButton("STOP")
        self.btn_man_volver = QtWidgets.QPushButton("VOLVER")
        base = ("QPushButton {{ background: {f}; color: {t}; font-weight: bold; min-height: 34px; "
                "border: 1px solid #111111; border-radius: 4px; padding: 0 8px; }}"
                "QPushButton:disabled {{ background: #3a3a3a; color: #777777; }}")
        for b, fondo, texto in ((self.btn_man_agarrar, C_VERDE, "#ffffff"), (self.btn_man_soltar, C_ROJO, "#ffffff"),
                                (self.btn_man_ir, C_AZUL, "#202020"), (self.btn_man_home, "#4a4a4a", "#ffffff"),
                                (self.btn_man_stop, C_ROJO, "#ffffff"), (self.btn_man_volver, "#4a4a4a", "#ffffff")):
            b.setStyleSheet(base.format(f=fondo, t=texto))
            fila.addWidget(b, 2 if b is self.btn_man_ir else 1)
        # SOLTAR no debe confundirse con STOP (rojo sólido): fondo negro, borde y texto rojos
        self.btn_man_soltar.setStyleSheet(
            f"QPushButton {{ background: #202020; color: {C_ROJO}; border: 2px solid {C_ROJO}; font-weight: bold; "
            "min-height: 34px; border-radius: 4px; padding: 0 8px; }"
            "QPushButton:disabled { background: #3a3a3a; color: #777777; border: 2px solid #3a3a3a; }")
        capa.addLayout(fila)
        self.lbl_man_nota = QtWidgets.QLabel(
            "Los deslizadores no mueven el brazo: solo IR A LA SELECCIÓN. STOP congela y NO suelta el cubo; "
            "la bomba no se apaga sola. El primer HOME (servos sueltos) va por la consola de la STM32.")
        self.lbl_man_nota.setWordWrap(True)
        self.lbl_man_nota.setStyleSheet(f"color: {C_TENUE}; font-size: 8pt;")
        capa.addWidget(self.lbl_man_nota)
        ui.stackedWidget.addWidget(self.page_manual)

        self.btn_manual = QtWidgets.QPushButton("MODO MANUAL")
        self.btn_manual.setStyleSheet(ui.btn_muestreo.styleSheet())
        ui.layoutAdmin.insertWidget(ui.layoutAdmin.indexOf(ui.btn_muestreo) + 1, self.btn_manual)

        self.btn_manual.clicked.connect(self._ir_a_manual)
        self.btn_man_volver.clicked.connect(self._ir_a_admin)
        self.btn_man_agarrar.clicked.connect(self._man_agarrar)
        self.btn_man_soltar.clicked.connect(self._man_soltar)
        self.mapa_man.seleccionado.connect(self._man_pose_elegida)
        self.btn_man_ir.clicked.connect(self._man_ir)
        self.btn_man_home.clicked.connect(self._man_home)
        self.btn_man_stop.clicked.connect(self._man_stop)
        self._timer_man = QtCore.QTimer(self)                 # LED "moviendo" / "error" se apagan solos
        self._timer_man.setInterval(250)
        self._timer_man.timeout.connect(self._actualizar_panel_manual)   # M4c: también reactiva al terminar
        self._timer_man.start()
        self._man_angulos_cambiados(0)
        self._actualizar_panel_manual()

    @staticmethod
    def _cargar_poses_manual() -> dict[str, list[float]]:
        """poses_calibradas.json -> {nombre: [5 grados, 0,1° de resolución]} en un orden útil."""
        try:
            cal = json.loads(POSES_CALIBRADAS.read_text(encoding="utf-8")).get("poses", {})
        except (OSError, ValueError):
            return {}
        orden = sorted(cal, key=lambda n: (ORDEN_POSES.index(n) if n in ORDEN_POSES else 99, n))
        return {n: [round(g, 1) for g in _grados_de(cal[n])] for n in orden}

    def _ir_a_manual(self) -> None:
        self._actualizar_panel_manual()
        self.ui.stackedWidget.setCurrentWidget(self.page_manual)

    def _manual_disponible(self) -> tuple[bool, str]:
        if self.en_proceso:
            return False, "trabajo en curso"
        if not self.mqtt.activo():
            return False, "sin conexión"
        if self.estado_stat not in ("IDLE", "-"):
            return False, f"STM32 ocupada ({self.estado_stat})"
        return True, ""

    def _actualizar_panel_manual(self) -> None:
        ok, motivo = self._manual_disponible()
        moviendo = time.monotonic() < self.man_mov_hasta
        celular = self._bloqueo_movil                     # CEL2: un celular tiene el mando
        for w in (self.mapa_man, *self.spn_man, *self.desl_man, *self.pasos_man):
            w.setEnabled(ok)
        for w in (self.btn_man_agarrar, self.btn_man_soltar, self.btn_man_ir, self.btn_man_home):
            w.setEnabled(ok and not moviendo and not celular)   # M4c: mientras MOVIENDO solo STOP y VOLVER
        self.btn_man_stop.setEnabled(self.mqtt.activo())
        self.ind_man.setToolTip(motivo)
        self._refrescar_indicadores()

    def _refrescar_indicadores(self) -> None:
        ahora = time.monotonic()
        if not self.mqtt.activo():
            estado = ("SIN CONEXIÓN", C_ROJO)
        elif self.en_proceso:
            estado = ("TRABAJO EN CURSO", C_AZUL)
        elif self.estado_stat not in ("IDLE", "-"):
            estado = (f"OCUPADO ({self.estado_stat})", C_AZUL)
        elif self.man_error and ahora - self.man_error[1] < 5.0:     # rojo 5 s tras un error del manual
            estado = (f"ERROR {self.man_error[0]}", C_ROJO)
        elif ahora < self.man_mov_hasta:
            estado = ("MOVIENDO", C_AZUL)
        elif self.estado_stat == "IDLE":
            estado = ("IDLE", C_VERDE)
        else:
            estado = ("ESPERANDO $STAT", None)
        servos = {True: ("ENERGIZADOS", C_VERDE), False: ("SUELTOS", C_ROJO)}.get(self.servos_man, ("?", None))
        con = self.mqtt.activo() and self.estado_stat != "-"
        bomba = ("ENCENDIDA", C_AZUL) if con and self.vac_stat == 1 else ("APAGADA" if con else "-", None)
        valvula = ("ABIERTA", C_AZUL) if con and self.vac_stat == 2 else ("CERRADA" if con else "-", None)
        self.ind_man.poner([("ESTADO", *estado), ("SERVOS", *servos), ("BOMBA", *bomba), ("VALVULA", *valvula)])

    # --- avisos ---
    def _aviso_manual(self, titulo: str, texto: str) -> None:
        QtWidgets.QMessageBox.warning(self, titulo, texto)

    def _confirmar_manual(self, titulo: str, texto: str) -> bool:
        r = QtWidgets.QMessageBox.question(self, titulo, texto)
        return r == QtWidgets.QMessageBox.StandardButton.Yes

    def _avisar_manual(self, titulo: str, texto: str) -> None:
        """CEL2: si la orden vino del celular, el aviso es su respuesta; si no, el cuadro de diálogo de siempre."""
        p = self._pedido_actual
        if p is not None:
            if not p.respondido:
                p.responder(False, texto)
            self.statusBar().showMessage(f"Celular: {texto.splitlines()[0]}", 5000)
            return
        self._aviso_manual(titulo, texto)

    def _man_enviar(self, hacer_linea, que: str, contexto: Optional[dict] = None) -> None:
        ok, motivo = self._manual_disponible()
        if not ok:
            self._avisar_manual("Modo manual", f"Modo manual no disponible: {motivo}.")
            return
        if self._pedido_actual is not None:               # CEL2: la respuesta llega con el resultado del $MAN
            contexto = dict(contexto or {}, pedido=self._pedido_actual)
            self._pedido_actual.diferido = True
        self._nota_registro(f"$MAN {que}")
        if not self.mqtt.manual(hacer_linea, que, contexto):
            self._avisar_manual("Modo manual", "Sin conexión con el brazo (ADMINISTRAR).")
            return
        self.statusBar().showMessage(f"Manual: {que} enviado...", 3000)

    def _man_agarrar(self) -> None:
        self._man_enviar(lambda s: P.cmd_man_vac(s, 1, 0), "Agarrar")

    def _man_soltar(self) -> None:
        if not self._confirmar_manual("Soltar", "¿El operario tiene el cubo?\n\n"
                                      "Se apaga la bomba y se abre la válvula 0,8 s: el cubo cae."):
            return
        self._man_enviar(lambda s: P.cmd_man_vac(s, 0, 1), "Soltar")

    def _man_angulos(self) -> list[float]:
        return [round(s.value(), 1) for s in self.spn_man]

    def _pose_de(self, nombre: Optional[str]) -> Optional[list[float]]:
        if nombre == "transporte" and self.pose_T is not None:      # M4c: T = lo que llenó el marcador
            return list(self.pose_T)
        return list(POSE_HOME_GRADOS) if nombre == "home" else self.poses_man.get(nombre or "")

    def _man_pose_elegida(self, nombre: str) -> None:
        """Clic en un marcador del mapa: llena los ángulos (los deslizadores no mueven el brazo).
        T (transporte), como 't' del calibrador: J2..J5 de transporte y J1 = el actual del brazo (el del último
        movimiento aceptado; si no se conoce, el de la casilla J1)."""
        if nombre == "transporte" and "transporte" in self.poses_man:
            j1 = self.pose_man_actual[0] if self.pose_man_actual is not None else round(self.spn_man[0].value(), 1)
            self.pose_T = [j1] + list(self.poses_man["transporte"][1:])
        pose = self._pose_de(nombre)
        if pose is None:
            return
        self.sel_man = nombre
        for s, g in zip(self.spn_man, pose):
            s.setValue(g)                       # el spinbox recorta a los topes; _man_mover avisa si hizo falta
        self._man_angulos_cambiados(0)

    def _man_angulos_cambiados(self, i: int) -> None:
        angulos = self._man_angulos()
        self.desl_man[i].poner(angulos[i])
        pose = self._pose_de(self.sel_man)
        if self.sel_man is None:
            texto = "Selección: ángulos a mano"
        elif pose is not None and angulos == [round(g, 1) for g in pose]:
            texto = f"Selección: {self.sel_man}"
        else:
            texto = f"Selección: {self.sel_man} (modificada)"
        self.lbl_man_sel.setText(f"{texto}   →   " + "  ".join(f"J{k + 1} {g:g}°" for k, g in enumerate(angulos)))

    def _man_ir(self) -> None:
        """IR A LA SELECCIÓN: los ángulos de las casillas (si son los de un marcador, se nombra la pose)."""
        angulos = self._man_angulos()
        pose = self._pose_de(self.sel_man)
        intacta = pose is not None and angulos == [round(g, 1) for g in pose]
        if intacta and self.sel_man == "home":
            self._man_home()
        elif intacta:
            self._man_mover(pose, que=f"Ir a {self.sel_man}")
        else:
            self._man_mover(angulos)

    def _man_mover(self, pose: Optional[list[float]] = None, que: str = "Mover") -> None:
        pose = self._man_angulos() if pose is None else list(pose)
        fuera = texto_fuera_de_limite(pose, self.limites_man)
        if fuera:
            self._avisar_manual("Modo manual", f"{fuera}. No se envió nada.")
            return
        self._man_enviar(lambda s: P.cmd_man_move(s, pose), que, {"pose": pose})

    def _man_home(self) -> None:
        self._man_enviar(lambda s: P.cmd_man_home(s), "HOME", {"home": True})

    def _man_stop(self) -> None:
        self.enviar(P.STOP)                     # igual que el STOP de MUESTREO: congela, no suelta
        if time.monotonic() < self.man_mov_hasta:          # se congeló a mitad de camino: pose desconocida
            self.man_mov_hasta = 0.0
            self._poner_pose_actual(None)
        self._actualizar_panel_manual()                    # M4c: reactiva IR/HOME/AGARRAR/SOLTAR
        self.statusBar().showMessage("STOP enviado: el brazo se congela; el cubo NO se suelta", 5000)

    def _poner_pose_actual(self, pose: Optional[list[float]]) -> None:
        self.pose_man_actual = None if pose is None else list(pose)
        self.mapa_man.poner_j1(None if pose is None else pose[0])

    def _movimiento_aceptado(self, destino: list[float], home: bool) -> None:
        """MOVE/HOME aceptado: J1 actual, servos energizados y LED 'moviendo' por el tiempo estimado (el $STAT
        sigue en IDLE durante el manual). Duración = la del simulador (mismos tramos y 30°/s que fsm.c)."""
        try:
            from simulador_stm32 import tramos_manual, tramos_a_vertical, duracion_tramos
            desde = [round(g * 10) for g in (self.pose_man_actual or POSE_HOME_GRADOS)]
            dest = [round(g * 10) for g in destino]
            tramos = tramos_a_vertical(desde, None) if home else tramos_manual(desde, dest)
            dur = duracion_tramos(desde, tramos) if self.pose_man_actual is not None else 6.0
        except Exception:  # noqa: BLE001  solo afecta al LED
            dur = 6.0
        if self.mqtt.simulador is not None:               # --sim: el simulador puede ir acelerado
            dur *= getattr(self.mqtt.simulador, "escala", 1.0)
        self.man_mov_hasta = time.monotonic() + dur
        self.servos_man = True
        self._poner_pose_actual(destino)

    def _al_resultado_manual(self, e: dict) -> None:
        ctx = e["contexto"]
        pedido = ctx.get("pedido")                        # CEL2: la orden vino del celular

        def avisar(texto: str) -> None:
            if pedido is not None:
                pedido.responder(False, texto)
                self._aviso_movil(texto.splitlines()[0])
                self.statusBar().showMessage(f"Celular: {texto.splitlines()[0]}", 5000)
            else:
                self._aviso_manual("Modo manual", texto)

        if e["falla"]:
            avisar(f"{e['que']}: {e['falla']}")
            return
        cod = e["error"]
        if cod is None:
            self.man_error = None
            if "pose" in ctx or ctx.get("home"):
                self._movimiento_aceptado(ctx.get("pose") or list(POSE_HOME_GRADOS), bool(ctx.get("home")))
            self._actualizar_panel_manual()
            self.statusBar().showMessage(f"Manual: {e['que']} aceptado", 4000)
            if pedido is not None:
                pedido.responder(True, f"{e['que']} aceptado")
            return
        self.man_error = (cod, time.monotonic())
        if cod == "NOHOME":
            self.servos_man = False
        self._actualizar_panel_manual()
        texto = TEXTO_ERROR_MAN.get(cod, f"La STM32 respondió ERR,{cod}.")
        if cod == "RANGO" and "pose" in ctx:
            fuera = texto_fuera_de_limite(ctx["pose"], self.limites_man)
            if fuera:
                texto = f"{fuera}. No se movió nada."
        avisar(f"{e['que']}: {texto}")

    def _cargar_imagen(self, etiqueta: QtWidgets.QLabel, nombres: tuple[str, ...]) -> None:
        ruta = next((BASE_DIR / n for n in nombres if (BASE_DIR / n).is_file()), None)
        if ruta is None:
            etiqueta.setText(etiqueta.text() + "\n\nNo se encontró el archivo de imagen")
            return
        pixmap = QtGui.QPixmap(str(ruta))
        if pixmap.isNull():
            return
        etiqueta.setStyleSheet("")
        etiqueta.setPixmap(pixmap.scaled(380, 440, QtCore.Qt.AspectRatioMode.KeepAspectRatio,
                                         QtCore.Qt.TransformationMode.SmoothTransformation))
        etiqueta.setScaledContents(True)
        etiqueta.setToolTip(ruta.name)

    # ---------------- Eventos ----------------
    def _conectar_eventos(self) -> None:
        ui = self.ui
        # Menú
        ui.btn_apilar.clicked.connect(lambda: self._ir_a_configuracion("apilar"))
        ui.btn_paletizado.clicked.connect(lambda: self._ir_a_configuracion("paletizar"))
        ui.btn_administrar.clicked.connect(self._ir_a_admin)
        # Configuración
        ui.btn_apilarback.clicked.connect(self.volver_inicio)
        ui.bt_paletizarback.clicked.connect(self.volver_inicio)
        ui.btn_apilaraceptar.clicked.connect(lambda: self.aceptar_configuracion("apilar"))
        ui.btn_paletizaraceptar.clicked.connect(lambda: self.aceptar_configuracion("paletizar"))
        for modo, botones in self.botones_color.items():
            for nombre, boton in botones.items():
                boton.clicked.connect(lambda checked=False, m=modo, c=nombre: self.seleccionar_color(m, c))
        self.grid_apilar.celdaSeleccionada.connect(lambda i: self.seleccionar_celda("apilar", i))
        self.grid_paletizar.celdaSeleccionada.connect(lambda i: self.seleccionar_celda("paletizar", i))
        # Proceso
        ui.btn_stop.clicked.connect(lambda: self.detener_proceso())
        # Administrar
        ui.btn_refrescar.clicked.connect(self._listar_brokers)
        ui.btn_conectar.clicked.connect(self._conectar_desconectar)
        ui.btn_adminback.clicked.connect(lambda: ui.stackedWidget.setCurrentWidget(ui.page_inicio))
        ui.btn_muestreo.clicked.connect(lambda: ui.stackedWidget.setCurrentWidget(ui.page_muestreo))
        # Muestreo de succión
        ui.btn_iniciar_muestreo.clicked.connect(self._alternar_muestreo)
        ui.btn_limpiar_muestreo.clicked.connect(self._limpiar_muestreo)
        ui.btn_suction_muestreo.clicked.connect(lambda: self.statusBar().showMessage(
            "SUCTION manual: llega en B3 (bomba y valvula). Por ahora el estado viene del STAT.", 5000))
        ui.btn_stop_muestreo.clicked.connect(lambda: self.enviar(P.STOP))
        ui.btn_historial.clicked.connect(self._cargar_ultima_sesion)
        ui.btn_muestreoback.clicked.connect(self._salir_muestreo)

    # ---------------- Navegación ----------------
    def _ir_a_configuracion(self, modo: str) -> None:
        pagina = self.ui.page_apilar if modo == "apilar" else self.ui.page_paletizar
        self.ui.stackedWidget.setCurrentWidget(pagina)
        self.statusBar().showMessage(
            f"{'Apilado' if modo == 'apilar' else 'Paletizado'}: selecciona un cuadro y después "
            "un color, o elige primero el color.")

    def _ir_a_admin(self) -> None:
        self.ui.stackedWidget.setCurrentWidget(self.ui.page_admin)
        self.statusBar().showMessage("Configura la conexión con el broker MQTT.", 4000)

    # ---------------- Pintar cuadrícula ----------------
    def _grid(self, modo: str) -> CuadriculaPintable:
        return self.grid_apilar if modo == "apilar" else self.grid_paletizar

    def _nombre_celda(self, modo: str, indice: int) -> str:
        return self._grid(modo).etiquetas[indice]

    def _puede_pintar(self, modo: str, indice: int) -> bool:
        """Apilar: un nivel solo se pinta si el de abajo ya está pintado (índice + 1 = nivel inferior)."""
        if modo != "apilar" or indice >= 2:
            return True
        colores = self.grid_apilar.obtener_colores()
        if colores[indice + 1] is None:
            nivel = self._nombre_celda(modo, indice)
            inferior = self._nombre_celda(modo, indice + 1)
            QtWidgets.QMessageBox.warning(
                self, "Orden de apilado",
                f"No puedes pintar el cuadro {nivel} sin pintar antes el cuadro {inferior}.\n"
                "La torre se arma desde la base (cuadro 1).")
            return False
        return True

    def seleccionar_celda(self, modo: str, indice: int) -> None:
        self.indice_actual[modo] = indice
        self._grid(modo).seleccionar_celda(indice)
        nombre = self._nombre_celda(modo, indice)
        if self.color_actual[modo] is not None:
            if self._puede_pintar(modo, indice):
                self._grid(modo).pintar_celda(indice, self.color_actual[modo])
                self.statusBar().showMessage(f"Cuadro {nombre} actualizado.", 4000)
        else:
            self.statusBar().showMessage(f"Cuadro {nombre} seleccionado. Ahora elige un color.")

    def seleccionar_color(self, modo: str, color: str) -> None:
        self.color_actual[modo] = COLORES[color]
        indice = self.indice_actual[modo]
        if indice is not None:
            if self._puede_pintar(modo, indice):
                self._grid(modo).pintar_celda(indice, COLORES[color])
                self.statusBar().showMessage(
                    f"Cuadro {self._nombre_celda(modo, indice)} pintado de {color.lower()}.", 5000)
        else:
            self.statusBar().showMessage(f"Color {color.lower()} seleccionado. Ahora pulsa un cuadro.", 5000)

    # ---------------- Proceso automático (lo ejecuta la ESP32-S3) ----------------
    @staticmethod
    def _patron(modo: str, colores: list[Optional[str]]) -> str:
        """Colores de la cuadrícula -> patrón del secuenciador (R/G/B/-).
        PALETIZAR: 4 celdas por filas (00, 01, 10, 11; matriz 2x2). APILAR: la cuadrícula va de arriba (3) a la
        base (1); el secuenciador quiere la base primero, por eso se invierte."""
        letras = [LETRA_POR_NOMBRE[NOMBRE_POR_HEX[c]] if c else "-" for c in colores]
        return "".join(reversed(letras)) if modo == "apilar" else "".join(letras)

    def _al_pulsar_brazo_real(self, marcado: bool) -> None:
        """Solo con clic del usuario (no al marcarlo por código): confirmar antes de mover el brazo de verdad."""
        if self.en_proceso:                                  # CEL2b: (la casilla ya está desactivada) por si acaso
            self.chk_brazo_real.setChecked(not marcado)
            return
        if marcado:
            r = QtWidgets.QMessageBox.question(
                self, "Brazo real",
                "Con 'Brazo real' la STM32 MUEVE LOS SERVOS en el próximo trabajo.\n\n"
                "Antes: $HOME en la consola de la STM32 (brazo sostenido en vertical), zona despejada y "
                "alguien junto al paro.\n\n¿Activar?")
            if r != QtWidgets.QMessageBox.StandardButton.Yes:
                self.chk_brazo_real.setChecked(False)
        self.chk_brazo_real.setStyleSheet(f"color: {COLOR_MAL}; font-weight: bold;"
                                          if self.chk_brazo_real.isChecked() else "")

    def aceptar_configuracion(self, modo: str) -> None:
        self._lanzar_trabajo(modo, self._grid(modo).obtener_colores())

    def _aviso_trabajo(self, titulo: str, texto: str, icono: str = "warning") -> None:
        """CEL2: si el trabajo lo pidió el celular, el aviso es su respuesta (mismo texto); si no, el diálogo."""
        p = self._pedido_actual
        if p is not None:
            if not p.respondido:
                p.responder(False, texto)
            return
        if icono == "info":
            QtWidgets.QMessageBox.information(self, titulo, texto)
        else:
            QtWidgets.QMessageBox.warning(self, titulo, texto)

    def _lanzar_trabajo(self, modo: str, colores: list[Optional[str]]) -> bool:
        """ACEPTAR de PALETIZAR/APILAR (y el pedido del celular). True si el trabajo arrancó."""
        if modo == "apilar":
            self.configuracion_apilar = colores
        else:
            self.configuracion_paletizar = colores
        self.total_cubos = sum(1 for c in colores if c)
        if modo == "apilar":
            # colores = [cuadro 3 (arriba), cuadro 2, cuadro 1 (base)]
            if colores[2] is None:
                self._aviso_trabajo("Falta la base", "Pinta la base (cuadro 1) antes de ACEPTAR.")
                return False
            if colores[0] is not None and colores[1] is None:
                self._aviso_trabajo("Orden de apilado", "El cuadro 3 necesita el cuadro 2 pintado.")
                return False
        if self.total_cubos == 0:
            self._aviso_trabajo("Sin cubos", "Pinta al menos un cuadro antes de ACEPTAR.", "info")
            return False
        if not self.mqtt.activo() or not self.mqtt.en_linea:
            motivo = "No hay conexión con el broker MQTT." if not self.mqtt.activo() \
                else "El broker está conectado pero el brazo (ESP32-S3) no está en línea."
            if self._pedido_actual is not None:
                self._aviso_trabajo("Brazo no disponible", motivo)
                return False
            r = QtWidgets.QMessageBox.question(
                self, "Brazo no disponible", f"{motivo}\n¿Quieres ir a ADMINISTRAR?")
            if r == QtWidgets.QMessageBox.StandardButton.Yes:
                self._ir_a_admin()
            return False

        if self.paro_activo:
            self._aviso_trabajo("Paro de emergencia", "El paro de emergencia está activo. Libera el switch primero.")
            return False

        patron = self._patron(modo, colores)
        try:
            poses = cargar_poses()
            if T_MS_INTERFAZ is not None:
                poses["t_ms"] = T_MS_INTERFAZ
            self.trabajo = armar_trabajo(modo, patron, poses)
            self.trabajo.brazo_real = self.chk_brazo_real.isChecked()      # D6
            self.trabajo.usar_us = self.chk_usar_us.isChecked()            # US0
        except (ValueError, KeyError, OSError) as e:
            self._aviso_trabajo("Trabajo no valido", f"No se pudo armar el trabajo:\n{e}")
            return False
        self.modo_proceso = modo
        print(f"TRABAJO {modo.upper()} {patron} · poses: {poses['_origen']} · brazo "
              f"{'REAL' if self.trabajo.brazo_real else 'simulado'}")
        self.statusBar().showMessage(f"Poses: {poses['_origen']}", 10000)
        self.en_proceso = True
        self._tarea_confirmada = False
        self.fase_actual, self.cubo_actual, self.cubos_hechos = "", 0, 0     # CEL2
        self.ui.progressBar.setValue(0)
        self.ui.label_tueleccionestaenproceso.setText("TU ELECCION ESTA EN PROCESO")
        self.ui.lbl_modo_proceso.setText(f"Modo: {'APILAR' if modo == 'apilar' else 'PALETIZAR'}")
        self.ui.lbl_paso.setText(f"Cubo 0 de {self.total_cubos}")
        self.ui.lbl_fase.setText("Enviando el trabajo al brazo...")
        self.panel_casillas.reiniciar()
        self.ui.stackedWidget.setCurrentWidget(self.ui.page_proceso)
        if self.chk_guardar_sd.isChecked():                                  # R2
            self.mqtt.registro = RegistroProceso(modo, patron, self.trabajo.brazo_real,
                                                 carpeta_tmp=self.carpeta_tmp_registro)
        self.mqtt.iniciar_trabajo(self.trabajo)
        return True

    def _proceso_terminado(self) -> None:
        self.en_proceso = False
        self.fase_actual = ""
        self._aviso_movil(f"Proceso completado: {self.total_cubos} cubo(s) colocados")
        self.ui.progressBar.setValue(100)
        self.ui.label_tueleccionestaenproceso.setText("PROCESO TERMINADO")
        self.ui.lbl_paso.setText(f"Se colocaron {self.total_cubos} cubo(s)")
        self.ui.lbl_fase.setText("Listo. Pulsa STOP para volver al menu.")
        self.statusBar().showMessage("Proceso completado", 5000)

    def _cancelar_proceso(self, mensaje: str) -> None:
        self.en_proceso = False
        self.fase_actual = ""
        self._aviso_movil(mensaje)
        self._cerrar_dialogo_wait()
        self.ui.label_tueleccionestaenproceso.setText("PROCESO DETENIDO")
        self.ui.lbl_fase.setText(mensaje.translate(SIN_TILDES))

    def detener_proceso(self, motivo: str = "STOP") -> None:
        if self.en_proceso:
            self._nota_registro(motivo)
            self.mqtt.cancelar()         # $STOP inmediato + el secuenciador cancela el trabajo
            if self.estado_bomba == "SUCCIONANDO":
                # $STOP ya no apaga la bomba: el cubo sigue en la ventosa.
                # se suelta desde la interfaz (MODO MANUAL), no desde la consola.
                # CEL2: el aviso se abre justo después (singleShot) para no frenar un STOP que pidió el celular.
                self._aviso_movil("El brazo se detuvo con la bomba encendida: el cubo sigue agarrado "
                                  "(MANUAL -> SOLTAR).")
                QtCore.QTimer.singleShot(0, lambda: QtWidgets.QMessageBox.information(
                    self, "Cubo en la ventosa",
                    "El brazo se detuvo con la bomba encendida: el cubo sigue agarrado.\n\n"
                    "Para soltarlo: sostén el cubo y pulsa ADMINISTRAR → MODO MANUAL → SOLTAR.\n"
                    "(Sin la interfaz: $VAC,0,1 en la consola de la STM32 y luego $VAC,0,0.)"))
        self.en_proceso = False
        self._cerrar_dialogo_wait()
        self.volver_inicio()

    def _reiniciar_configuraciones(self) -> None:
        self.grid_apilar.reiniciar()
        self.grid_paletizar.reiniciar()
        self.color_actual = {"apilar": None, "paletizar": None}
        self.indice_actual = {"apilar": None, "paletizar": None}
        for modo, grupo in self.grupos_color.items():
            grupo.setExclusive(False)
            for boton in self.botones_color[modo].values():
                boton.setChecked(False)
            grupo.setExclusive(True)

    def volver_inicio(self) -> None:
        self._reiniciar_configuraciones()
        self.ui.progressBar.setValue(0)
        self.ui.lbl_paso.setText("Cubo 0 de 0")
        self.ui.lbl_fase.setText("En espera")
        self.ui.stackedWidget.setCurrentWidget(self.ui.page_inicio)
        self.statusBar().showMessage("Menú principal. Las cuadrículas se han reiniciado.", 3000)

    # ---------------- Muestreo de succión (página page_muestreo) ----------------
    def _init_db(self) -> None:
        """Crea las tablas si no existen (como en persistencia1.py / persistencia2.py)."""
        with sqlite3.connect(ARCHIVO_DB) as conn:
            conn.execute("""
                CREATE TABLE IF NOT EXISTS sesiones (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    inicio DATETIME,
                    periodo_ms INTEGER
                )
            """)
            conn.execute("""
                CREATE TABLE IF NOT EXISTS muestras (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    sesion_id INTEGER,
                    timestamp DATETIME,
                    tiempo_s REAL,
                    estado TEXT,
                    bomba INTEGER,
                    valvula INTEGER,
                    vacio_estimado REAL
                )
            """)

    def _periodo_ms(self) -> int:
        try:
            return int(self.ui.cmb_periodo.currentText().split()[0])
        except (ValueError, IndexError):
            return 200

    def _alternar_muestreo(self) -> None:
        if self.muestreando:
            self._detener_muestreo()
        else:
            self._iniciar_muestreo()

    def _iniciar_muestreo(self) -> None:
        self._limpiar_grafica()
        periodo = self._periodo_ms()
        ahora = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        self.db = sqlite3.connect(ARCHIVO_DB)
        cur = self.db.execute("INSERT INTO sesiones (inicio, periodo_ms) VALUES (?, ?)", (ahora, periodo))
        self.db.commit()
        self.sesion_id = cur.lastrowid

        self.muestreando = True
        self.reloj_muestreo.start()
        self.t_anterior = 0.0
        self.timer_muestreo.start(periodo)
        self.ui.btn_iniciar_muestreo.setText("DETENER MUESTREO")
        self.ui.cmb_periodo.setEnabled(False)
        self.ui.btn_historial.setEnabled(False)
        self.ui.lbl_estado_muestreo.setText(f"Muestreando (sesion {self.sesion_id})")
        if not self.mqtt.en_linea:
            self.statusBar().showMessage("ESP32-S3 fuera de linea: se registrara REPOSO hasta que conecte.", 5000)

    def _detener_muestreo(self) -> None:
        self.timer_muestreo.stop()
        self.muestreando = False
        if self.db is not None:
            self.db.commit()
            self.db.close()
            self.db = None
        self.ui.btn_iniciar_muestreo.setText("INICIAR MUESTREO")
        self.ui.cmb_periodo.setEnabled(True)
        self.ui.btn_historial.setEnabled(True)
        self.ui.lbl_estado_muestreo.setText(f"Detenido: sesion {self.sesion_id} guardada")

    def _tomar_muestra(self) -> None:
        t = self.reloj_muestreo.elapsed() / 1000.0
        dt = max(t - self.t_anterior, 0.0)
        self.t_anterior = t

        estado = self.estado_bomba
        bomba = 1 if estado == "SUCCIONANDO" else 0
        valvula = 1 if estado == "SOLTANDO" else 0

        # Vacío estimado con un modelo de primer orden según el estado de bomba y válvula
        if bomba:
            self.vacio_est += (100.0 - self.vacio_est) * (1 - math.exp(-dt / TAU_VACIO_SUBE))
            self.t_succion += dt
        elif valvula:
            self.vacio_est -= self.vacio_est * (1 - math.exp(-dt / TAU_VACIO_VALVULA))
        else:
            self.vacio_est -= self.vacio_est * (1 - math.exp(-dt / TAU_VACIO_FUGA))

        if bomba and not self._bomba_anterior:   # flanco de subida = un ciclo de succión
            self.n_ciclos += 1
        self._bomba_anterior = bomba
        self.n_muestras += 1

        # 1. Visualización
        self.serie_vacio.append(t, self.vacio_est)
        self.serie_bomba.append(t, 100.0 * bomba)
        if t > VENTANA_GRAFICA_S:
            self.eje_x.setRange(t - VENTANA_GRAFICA_S, t)

        # 2. Persistencia en SQLite
        if self.db is not None:
            hora = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            self.db.execute(
                "INSERT INTO muestras (sesion_id, timestamp, tiempo_s, estado, bomba, valvula, vacio_estimado) "
                "VALUES (?, ?, ?, ?, ?, ?, ?)",
                (self.sesion_id, hora, round(t, 3), estado, bomba, valvula, round(self.vacio_est, 2)))
            self.db.commit()

        self._actualizar_etiquetas_muestreo()

    def _actualizar_etiquetas_muestreo(self) -> None:
        self.ui.lbl_muestras.setText(f"Muestras: {self.n_muestras}")
        self.ui.lbl_tiempo_succion.setText(f"Tiempo succionando: {self.t_succion:.1f} s")
        self.ui.lbl_ciclos.setText(f"Ciclos de succion: {self.n_ciclos}")

    def _limpiar_grafica(self) -> None:
        self.serie_vacio.clear()
        self.serie_bomba.clear()
        self.eje_x.setRange(0, VENTANA_GRAFICA_S)
        self.vacio_est = 0.0
        self.n_muestras = 0
        self.t_succion = 0.0
        self.n_ciclos = 0
        self._bomba_anterior = 0
        self._actualizar_etiquetas_muestreo()

    def _limpiar_muestreo(self) -> None:
        """Borra la gráfica (los datos guardados en la base de datos se conservan)."""
        if self.muestreando:
            self.reloj_muestreo.restart()
            self.t_anterior = 0.0
        self._limpiar_grafica()
        self.statusBar().showMessage("Grafica limpia. Los datos guardados siguen en la base de datos.", 4000)

    def _cargar_ultima_sesion(self) -> None:
        """Lee de SQLite la última sesión guardada y la dibuja."""
        with sqlite3.connect(ARCHIVO_DB) as conn:
            fila = conn.execute(
                "SELECT s.id, s.inicio, s.periodo_ms FROM sesiones s "
                "WHERE EXISTS (SELECT 1 FROM muestras m WHERE m.sesion_id = s.id) "
                "ORDER BY s.id DESC LIMIT 1").fetchone()
            if fila is None:
                QtWidgets.QMessageBox.information(self, "Historial", "Todavia no hay sesiones guardadas.")
                return
            sesion, inicio, periodo = fila
            datos = conn.execute(
                "SELECT tiempo_s, bomba, vacio_estimado FROM muestras WHERE sesion_id = ? ORDER BY id",
                (sesion,)).fetchall()

        self._limpiar_grafica()
        anterior = 0
        for t, bomba, vacio in datos:
            self.serie_vacio.append(t, vacio)
            self.serie_bomba.append(t, 100.0 * bomba)
            if bomba and not anterior:
                self.n_ciclos += 1
            anterior = bomba
        self.n_muestras = len(datos)
        if datos:
            t_final = datos[-1][0]
            self.t_succion = sum(1 for d in datos if d[1]) * periodo / 1000.0
            self.eje_x.setRange(0, max(VENTANA_GRAFICA_S, t_final))
        self._actualizar_etiquetas_muestreo()
        self.ui.lbl_estado_muestreo.setText(f"Sesion {sesion} ({inicio})")
        self.statusBar().showMessage(f"Se cargaron {len(datos)} muestras de la sesion {sesion}.", 5000)

    def _salir_muestreo(self) -> None:
        if self.muestreando:
            self._detener_muestreo()
        self.ui.stackedWidget.setCurrentWidget(self.ui.page_admin)

    # ---------------- R2: guardar cada proceso en la SD (página ADMINISTRAR) ----------------
    def _crear_opcion_registro(self) -> None:
        """Casilla + ruta + botón CAMBIAR debajo de MODO MANUAL. Arranca siempre desmarcada."""
        ui = self.ui
        caja = QtWidgets.QWidget()
        capa = QtWidgets.QHBoxLayout(caja)
        capa.setContentsMargins(0, 4, 0, 4)
        self.chk_guardar_sd = QtWidgets.QCheckBox("Guardar cada proceso en la SD (preguntar al terminar)")
        self.chk_guardar_sd.setChecked(False)
        self.chk_guardar_sd.setToolTip("Marcada: al terminar cada trabajo pregunta si se guarda su registro\n"
                                       "(resumen + cada línea TX/RX con la hora) en la carpeta elegida.")
        self.chk_guardar_sd.clicked.connect(self._al_pulsar_guardar_sd)
        self.lbl_ruta_registro = QtWidgets.QLabel()
        self.lbl_ruta_registro.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        self.btn_carpeta_registro = QtWidgets.QToolButton()
        self.btn_carpeta_registro.setText("CAMBIAR...")
        self.btn_carpeta_registro.setToolTip("Elegir otra carpeta para los registros")
        self.btn_carpeta_registro.clicked.connect(self._cambiar_carpeta_registro)
        capa.addWidget(self.chk_guardar_sd)
        capa.addWidget(self.lbl_ruta_registro, 1)
        capa.addWidget(self.btn_carpeta_registro)
        ui.layoutAdmin.insertWidget(ui.layoutAdmin.indexOf(self.btn_manual) + 1, caja)
        self._mostrar_ruta_registro()

    def _mostrar_ruta_registro(self) -> None:
        marcado = self.chk_guardar_sd.isChecked()
        if marcado and self.carpeta_registro is not None:
            self.lbl_ruta_registro.setText(f"-> {self.carpeta_registro}")
            self.lbl_ruta_registro.setStyleSheet(f"color: {C_AZUL};")
        else:
            self.lbl_ruta_registro.setText("(no se guarda)")
            self.lbl_ruta_registro.setStyleSheet(f"color: {C_TENUE};")
        self.btn_carpeta_registro.setEnabled(marcado)

    def _al_pulsar_guardar_sd(self, marcado: bool) -> None:
        """Solo con clic del usuario. Al marcar: si ya hay una carpeta elegida en esta sesión se reutiliza; si no,
        se propone la SD detectada o se elige una. Sin carpeta, la casilla vuelve a desmarcarse."""
        if marcado and self.carpeta_registro is None:
            carpeta = self._pedir_carpeta_registro(carpeta_sd_propuesta())
            if carpeta is None:
                self.chk_guardar_sd.setChecked(False)
            else:
                self.carpeta_registro = Path(carpeta)
        self._mostrar_ruta_registro()

    def _cambiar_carpeta_registro(self) -> None:
        carpeta = self._pedir_carpeta_registro(carpeta_sd_propuesta())
        if carpeta is not None:
            self.carpeta_registro = Path(carpeta)
        self._mostrar_ruta_registro()

    def _nota_registro(self, texto: str) -> None:
        reg = self.mqtt.registro
        if reg is not None:
            reg.nota(texto)

    # --- diálogos ---
    def _pedir_carpeta_registro(self, propuesta: Optional[Path], aviso: str = "") -> Optional[Path]:
        """Con SD detectada: 'Usar la SD' / 'Elegir otra carpeta' / 'Cancelar'. Sin SD: selector de carpeta."""
        if propuesta is not None and not aviso:
            caja = QtWidgets.QMessageBox(self)
            caja.setIcon(QtWidgets.QMessageBox.Icon.Question)
            caja.setWindowTitle("Guardar procesos")
            caja.setText(f"Se detectó una SD.\n\nLos registros se guardarán en:\n{propuesta}")
            b_sd = caja.addButton("Usar la SD", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
            b_otra = caja.addButton("Elegir otra carpeta", QtWidgets.QMessageBox.ButtonRole.ActionRole)
            caja.addButton("Cancelar", QtWidgets.QMessageBox.ButtonRole.RejectRole)
            caja.exec()
            if caja.clickedButton() is b_sd:
                return propuesta
            if caja.clickedButton() is not b_otra:
                return None
        titulo = aviso or ("Elige la carpeta para los registros" if propuesta else
                           "No se detectó una SD: elige la carpeta para los registros")
        d = QtWidgets.QFileDialog.getExistingDirectory(self, titulo, str(propuesta or RAIZ))
        return Path(d) if d else None

    def _preguntar_guardar_registro(self, reg: RegistroProceso) -> bool:
        caja = QtWidgets.QMessageBox(self)
        caja.setIcon(QtWidgets.QMessageBox.Icon.Question)
        caja.setWindowTitle("Guardar el proceso")
        caja.setText(f"Proceso {reg.modo} {reg.patron}: {(reg.resultado or '?').upper()} "
                     f"({reg.cubos} de {reg.total} cubos).\n\n¿Guardar el registro en\n{self.carpeta_registro}?")
        b_si = caja.addButton("Guardar", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
        b_no = caja.addButton("No guardar", QtWidgets.QMessageBox.ButtonRole.RejectRole)
        caja.setEscapeButton(b_no)
        caja.exec()
        return caja.clickedButton() is b_si

    def _preguntar_destino_alterno(self, texto: str) -> str:
        """'otra' | 'descartar'."""
        caja = QtWidgets.QMessageBox(self)
        caja.setIcon(QtWidgets.QMessageBox.Icon.Warning)
        caja.setWindowTitle("No se pudo guardar")
        caja.setText(f"{texto}\n\nPuedes elegir otra carpeta o descartar el registro.")
        b_otra = caja.addButton("Elegir otra carpeta", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
        b_desc = caja.addButton("Descartar", QtWidgets.QMessageBox.ButtonRole.DestructiveRole)
        caja.setEscapeButton(b_desc)
        caja.exec()
        return "otra" if caja.clickedButton() is b_otra else "descartar"

    def _al_terminar_registro(self, reg: RegistroProceso) -> None:
        """Fin de un trabajo con registro. Si la casilla se desmarcó durante el trabajo, se descarta sin preguntar."""
        if not self.chk_guardar_sd.isChecked() or self.carpeta_registro is None:
            reg.descartar()
            return
        if not self._preguntar_guardar_registro(reg):
            reg.descartar()
            self.statusBar().showMessage("Registro del proceso descartado", 5000)
            return
        carpeta = self.carpeta_registro
        while True:
            try:
                ruta = reg.guardar(carpeta)
            except ErrorGuardado as ex:
                otra = None
                if self._preguntar_destino_alterno(str(ex)) == "otra":
                    otra = self._pedir_carpeta_registro(None, aviso="Elige otra carpeta para este registro")
                if otra is None:
                    reg.descartar()
                    self.statusBar().showMessage("Registro del proceso descartado", 5000)
                    return
                carpeta = Path(otra)
                continue
            print(f"REGISTRO guardado en {ruta}")
            self.statusBar().showMessage(f"Proceso guardado en {ruta}", 10000)
            return

    # ---------------- CEL2: control desde el celular (pc/movil.py) ----------------
    def _crear_opcion_movil(self) -> None:
        """Casilla + PIN + direcciones + 'Ceder mando' debajo de la opción de la SD, y la franja 'CONTROLADO DESDE EL
        CELULAR' arriba de todas las páginas. Arranca desmarcada: no se abre ningún puerto."""
        ui = self.ui
        caja = QtWidgets.QWidget()
        capa = QtWidgets.QVBoxLayout(caja)
        capa.setContentsMargins(0, 4, 0, 4)
        capa.setSpacing(2)
        fila = QtWidgets.QHBoxLayout()
        self.chk_movil = QtWidgets.QCheckBox("Permitir control desde el celular")
        self.chk_movil.setChecked(False)
        self.chk_movil.setToolTip("Marcada: el celular (misma red Wi-Fi) entra con el PIN a la dirección que se "
                                  "muestra.\nLa PC sigue siendo la única que habla con el brazo.")
        self.chk_movil.clicked.connect(self._al_pulsar_movil)
        self.btn_ceder_movil = QtWidgets.QPushButton("Ceder mando al celular")
        self.btn_ceder_movil.setVisible(False)
        self.btn_ceder_movil.clicked.connect(self._ceder_mando_movil)
        fila.addWidget(self.chk_movil)
        fila.addStretch(1)
        fila.addWidget(self.btn_ceder_movil)
        capa.addLayout(fila)
        self.lbl_movil = QtWidgets.QLabel()
        self.lbl_movil.setWordWrap(True)
        self.lbl_movil.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        capa.addWidget(self.lbl_movil)
        ui.layoutAdmin.insertWidget(ui.layoutAdmin.indexOf(self.btn_manual) + 2, caja)

        self.banner_movil = QtWidgets.QFrame()
        self.banner_movil.setStyleSheet(f"QFrame {{ background: #202020; border: 2px solid {C_AZUL}; }}"
                                        f"QLabel {{ color: {C_AZUL}; font-weight: bold; border: none; }}")
        fb = QtWidgets.QHBoxLayout(self.banner_movil)
        fb.setContentsMargins(8, 4, 8, 4)
        self.lbl_banner_movil = QtWidgets.QLabel("CONTROLADO DESDE EL CELULAR · botones de acción bloqueados "
                                                 "(STOP sigue activo)")
        self.btn_retomar_movil = QtWidgets.QPushButton("RETOMAR CONTROL")
        self.btn_retomar_movil.clicked.connect(self._retomar_control_movil)
        fb.addWidget(self.lbl_banner_movil, 1)
        fb.addWidget(self.btn_retomar_movil)
        self.banner_movil.setVisible(False)
        ui.layoutPrincipal.insertWidget(0, self.banner_movil)
        # El estilo del .ui de estos botones no distingue "desactivado": se le agrega un gris para que se note
        for w in (ui.btn_apilaraceptar, ui.btn_paletizaraceptar, ui.btn_conectar):
            w.setStyleSheet(w.styleSheet() + "\nQPushButton:disabled { background: #3a3a3a; color: #777777; "
                                             "border: 2px solid #555555; }")

        self._timer_movil = QtCore.QTimer(self)
        self._timer_movil.setInterval(50)
        self._timer_movil.timeout.connect(self._tick_movil)
        self._mostrar_movil()

    def _al_pulsar_movil(self, marcado: bool) -> None:
        if not marcado:
            self._apagar_movil()
            self.statusBar().showMessage("Control desde el celular desactivado (puerto cerrado).", 4000)
            return
        srv = MOV.ServidorMovil(puerto=self.puerto_movil, pin_anterior=self._pin_movil_anterior)
        try:
            srv.iniciar()
        except OSError as e:
            self.chk_movil.setChecked(False)
            QtWidgets.QMessageBox.warning(self, "Control desde el celular",
                                          f"No se pudo abrir el puerto {self.puerto_movil}:\n{e}\n\n"
                                          "¿Otra interfaz abierta u otro programa usando ese puerto?")
            return
        self.srv_movil = srv
        self._pin_movil_anterior = srv.pin
        self._direcciones_movil = srv.direcciones_detalle()
        self._publicar_estado_movil()
        self._timer_movil.start()
        self._mostrar_movil()
        print(f"CELULAR: servidor en {', '.join(u for u, _ in self._direcciones_movil)} · PIN {srv.pin}")

    def _apagar_movil(self) -> None:
        srv, self.srv_movil = self.srv_movil, None
        if srv is not None:
            self._timer_movil.stop()
            srv.detener()
        if self.chk_movil.isChecked():
            self.chk_movil.setChecked(False)
        self._actualizar_bloqueo_movil()
        self._mostrar_movil()

    def _retomar_control_movil(self) -> None:
        if self.srv_movil is not None:
            self.srv_movil.retomar_control()
            self._nota_registro("La PC retomó el control (el celular pasa a espectador)")
        self._actualizar_bloqueo_movil()
        self._mostrar_movil()
        self.statusBar().showMessage("Control retomado: el celular queda como espectador hasta 'Ceder mando'.", 5000)

    def _ceder_mando_movil(self) -> None:
        if self.srv_movil is not None:
            self.srv_movil.ceder_mando()
        self._mostrar_movil()
        self.statusBar().showMessage("Mando cedido: lo toma el próximo celular que lo pida (con el brazo en reposo).",
                                     5000)

    def _mostrar_movil(self) -> None:
        srv = self.srv_movil
        if srv is None:
            self.lbl_movil.setText("(desactivado: no se abre ningún puerto)")
            self.lbl_movil.setStyleSheet(f"color: {C_TENUE};")
            self.btn_ceder_movil.setVisible(False)
            return
        r = srv.resumen()
        mando = "CELULAR" if r["mando"] else ("PC (pulsa Ceder para dárselo al celular)" if r["pc_mando"] else "libre")
        direcciones = "\n".join(f"   {u}" + (f"   ({n})" if n else "") for u, n in self._direcciones_movil)
        texto = (f"PIN: {srv.pin}     ·     dispositivos: {r['dispositivos']}     ·     mando: {mando}\n"
                 f"Abre en el celular (misma red Wi-Fi):\n{direcciones}")
        if texto != self.lbl_movil.text():
            self.lbl_movil.setText(texto)
            self.lbl_movil.setStyleSheet(f"color: {C_AZUL};")
        self.btn_ceder_movil.setVisible(r["pc_mando"])

    def _celular_manda(self) -> bool:
        return self.srv_movil is not None and self.srv_movil.hay_mando()

    def _actualizar_bloqueo_movil(self) -> None:
        """Con un celular al mando: franja visible y botones de acción bloqueados (STOP y RETOMAR siguen)."""
        manda = self._celular_manda()
        if manda == self._bloqueo_movil:
            return
        self._bloqueo_movil = manda
        self.banner_movil.setVisible(manda)
        for w in (self.ui.btn_apilaraceptar, self.ui.btn_paletizaraceptar, self.ui.btn_conectar):
            w.setEnabled(not manda)
        if self._boton_wait_ok is not None:
            self._boton_wait_ok.setEnabled(not manda)
        self._actualizar_panel_manual()
        self.statusBar().showMessage("Controlado desde el celular" if manda else "La PC tiene el control", 4000)

    def _tick_movil(self) -> None:
        """Cada 50 ms (solo con la casilla marcada): pedidos del celular, estado para el celular y bloqueo."""
        if self.srv_movil is None:
            return
        self._atender_pedidos()
        self._publicar_estado_movil()
        self._actualizar_bloqueo_movil()
        self._mostrar_movil()

    def _aviso_movil(self, texto: str) -> None:
        """Aviso que verá el celular (los últimos 8, con número para no repetirlos)."""
        self._n_aviso_movil += 1
        self.avisos_movil.append({"id": self._n_aviso_movil, "texto": texto})
        del self.avisos_movil[:-8]

    def _estado_movil(self) -> tuple[dict, bool]:
        """(estado para el celular, reposo). Reposo = FSM IDLE, sin trabajo ni movimiento manual."""
        moviendo = time.monotonic() < self.man_mov_hasta
        pc = self.panel_casillas
        estado = {
            "conectado": self.mqtt.activo(), "en_linea": self.mqtt.en_linea, "fsm": self.estado_stat,
            "bomba": self.vac_stat == 1, "valvula": self.vac_stat == 2,
            "trabajo": self.en_proceso, "modo": self.modo_proceso,
            "titulo": self.ui.label_tueleccionestaenproceso.text(),
            "fase": self.fase_actual, "fase_texto": self.ui.lbl_fase.text(), "paso_texto": self.ui.lbl_paso.text(),
            "cubo": self.cubo_actual, "hechos": self.cubos_hechos, "n": self.total_cubos,
            "progreso": self.ui.progressBar.value(),
            "casillas": {"pedido": pc.pedido, "leidos": list(pc.leidos), "leyendo": pc.leyendo},
            "wait": self.wait_actual,
            "manual": {"moviendo": moviendo, "servos": self.servos_man, "pose": self.pose_man_actual},
            "brazo_real": self.chk_brazo_real.isChecked(), "paro": self.paro_activo,
            "avisos": list(self.avisos_movil),
            "poses": self.mapa_man.poses, "orden_poses": self.mapa_man.nombres(), "topes": self.limites_man,
            "mapa_j1_derecha": MAPA_J1_0_A_LA_DERECHA,
        }
        reposo = not self.en_proceso and self.estado_stat == "IDLE" and not moviendo
        return estado, reposo

    def _publicar_estado_movil(self) -> None:
        if self.srv_movil is not None:
            estado, reposo = self._estado_movil()
            self.srv_movil.publicar_estado(estado, reposo=reposo)

    def _atender_pedidos(self) -> None:
        if self._atendiendo_pedidos:                     # un diálogo modal abre otro bucle de eventos: sin reentrar
            return
        self._atendiendo_pedidos = True
        try:
            while self.srv_movil is not None:
                p = self.srv_movil.siguiente_pedido()
                if p is None:
                    break
                self._atender_pedido(p)
        finally:
            self._atendiendo_pedidos = False

    def _atender_pedido(self, p: MOV.Pedido) -> None:
        """Ejecuta un pedido con la función del botón equivalente. Las respuestas que dependen del brazo ($MAN)
        llegan después en _al_resultado_manual; las demás se dan aquí."""
        if p.tipo != "stop" and not self.srv_movil.tiene_mando(p.token):   # perdió el mando mientras esperaba
            p.responder(False, MOV.TXT_ESPECTADOR)
            return
        manejador = getattr(self, f"_pedido_{p.tipo}", None)
        if manejador is None:
            p.responder(False, MOV.TXT_TIPO.format(t=p.tipo))
            return
        print(f"CELULAR: pedido {p.tipo} {p.datos or ''}")
        self._pedido_actual = p
        try:
            manejador(p)
        except Exception as e:  # noqa: BLE001
            if not p.respondido:
                p.responder(False, f"Error interno de la interfaz: {e!r}")
        finally:
            self._pedido_actual = None
        if not p.respondido and not p.diferido:
            p.responder(True, "Hecho.")

    # --- un manejador por tipo de pedido ---
    def _pedido_stop(self, p: MOV.Pedido) -> None:
        """Lo mismo que el STOP de la PC: con trabajo, el de PROCESO; sin trabajo, el del MODO MANUAL."""
        if not self.mqtt.activo():
            p.responder(False, "Sin conexión (ADMINISTRAR).")
            return
        self._nota_registro(f"STOP desde el celular ({p.rol})")
        if self.en_proceso:
            p.responder(True, "STOP enviado: el trabajo se detuvo. El cubo NO se suelta.")
            self.detener_proceso("STOP (celular)")
        else:
            p.responder(True, "STOP enviado: el brazo se congela; el cubo NO se suelta.")
            self._man_stop()
        self._aviso_movil(f"STOP desde el celular ({p.rol})")

    def _ocupado_para_trabajo(self) -> Optional[str]:
        if self.en_proceso:
            return "Ya hay un trabajo en curso."
        if time.monotonic() < self.man_mov_hasta:
            return TEXTO_ERROR_MAN["OCUPADO"]
        if self.estado_stat not in ("IDLE", "-"):
            return f"STM32 ocupada ({self.estado_stat}). Espera a que termine o pulsa STOP."
        return None

    def _pedido_trabajo(self, p: MOV.Pedido, modo: str) -> None:
        patron = p.datos.get("patron")
        largo = len(CELDAS_PALETIZAR) if modo == "paletizar" else 3
        if (not isinstance(patron, str) or not 1 <= len(patron) <= largo
                or (modo == "paletizar" and len(patron) != largo) or set(patron) - set("RGB-")):
            p.responder(False, f"Patrón inválido: se esperan {largo} letras R, G, B o - "
                               f"({'celdas 1 a 4' if modo == 'paletizar' else 'de la base hacia arriba'}).")
            return
        motivo = self._ocupado_para_trabajo()
        if motivo:
            p.responder(False, motivo)
            return
        hex_por_letra = {LETRA_POR_NOMBRE[n]: h for n, h in COLORES.items()}
        letras = patron.ljust(largo, "-")
        colores = [hex_por_letra.get(c) for c in letras]
        if modo == "apilar":                             # la cuadrícula va de arriba (3) a la base (1)
            colores.reverse()
        grid = self._grid(modo)                          # la PC muestra lo mismo que pidió el celular
        grid.reiniciar()
        for i, c in enumerate(colores):
            if c:
                grid.pintar_celda(i, c)
        if self._lanzar_trabajo(modo, colores):
            p.responder(True, f"Trabajo {modo.upper()} {self._patron(modo, colores)} enviado.")
            self._aviso_movil(f"Trabajo {modo.upper()} lanzado desde el celular")

    def _pedido_paletizar(self, p: MOV.Pedido) -> None:
        self._pedido_trabajo(p, "paletizar")

    def _pedido_apilar(self, p: MOV.Pedido) -> None:
        self._pedido_trabajo(p, "apilar")

    def _pedido_manual_ir(self, p: MOV.Pedido) -> None:
        """IR a un marcador del mapa (como clic en el marcador + IR A LA SELECCIÓN)."""
        nombre = p.datos.get("nombre")
        if nombre not in self.mapa_man.nombres():
            p.responder(False, f"Pose desconocida: {nombre}")
            return
        self._man_pose_elegida(nombre)
        self._man_ir()

    def _pedido_manual_mover(self, p: MOV.Pedido) -> None:
        """IR con los ángulos de los deslizadores del celular (los topes se revisan como en la PC)."""
        g = p.datos.get("grados")
        if (not isinstance(g, list) or len(g) != 5
                or not all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in g)):
            p.responder(False, "Ángulos inválidos: se esperan 5 números (J1..J5 en grados).")
            return
        pose = [round(float(x), 1) for x in g]
        nombre = p.datos.get("nombre")
        destino = self._pose_de(nombre) if nombre in self.mapa_man.nombres() else None
        if destino is not None and pose == [round(x, 1) for x in destino]:
            self._man_pose_elegida(nombre)
            self._man_ir()
            return
        if not texto_fuera_de_limite(pose, self.limites_man):     # la PC muestra los mismos ángulos
            self.sel_man = None
            for s, x in zip(self.spn_man, pose):
                s.setValue(x)
        self._man_mover(pose)

    def _pedido_agarrar(self, p: MOV.Pedido) -> None:
        self._man_agarrar()

    def _pedido_soltar(self, p: MOV.Pedido) -> None:
        """La confirmación ('¿El operario tiene el cubo?') se hace en el celular."""
        if p.datos.get("confirmado") is not True:
            p.responder(False, "Falta confirmar en el celular que el operario tiene el cubo.")
            return
        self._man_enviar(lambda s: P.cmd_man_vac(s, 0, 1), "Soltar")

    def _pedido_home(self, p: MOV.Pedido) -> None:
        self._man_home()

    def _pedido_retry(self, p: MOV.Pedido) -> None:
        if not self.en_proceso or self.wait_actual is None:
            p.responder(False, "No hay ninguna espera pendiente.")
            return
        self._wait_corregido()
        p.responder(True, "Corrección hecha: verificando otra vez...")

    def _pedido_cancelar(self, p: MOV.Pedido) -> None:
        if not self.en_proceso:
            p.responder(False, "No hay trabajo en curso.")
            return
        p.responder(True, "Trabajo cancelado (STOP). El cubo NO se suelta.")
        self.wait_actual = None
        self.detener_proceso("Cancelar trabajo (celular)")

    # ---------------- Conexión MQTT (página ADMINISTRAR) ----------------
    def _preparar_pagina_admin(self) -> None:
        """Reutiliza los controles del diseño para el broker MQTT."""
        ui = self.ui
        ui.grupo_com.setTitle("Broker MQTT (Mosquitto)")
        ui.lbl_t_puerto.setText("Broker:")
        ui.lbl_t_baudios.setText("Puerto:")
        ui.cmb_puertos.setEditable(True)
        ui.cmb_baudios.clear()
        ui.cmb_baudios.addItem(str(MQTT_PUERTO))
        ui.cmb_baudios.setEditable(True)
        ui.btn_refrescar.setToolTip("Buscar las IP de este PC")
        ui.lbl_nota_admin.setText(
            "Mosquitto debe estar corriendo en este PC (tools\\iniciar_broker.bat). "
            "La ESP32-S3 usa la IP del PC (no localhost) en MQTT_HOST. "
            "Escribe sim como broker para probar sin placas.")
        self._listar_brokers()

    def _listar_brokers(self) -> None:
        cmb = self.ui.cmb_puertos
        actual = cmb.currentText() or "localhost"
        cmb.clear()
        cmb.addItems(ips_locales())
        idx = cmb.findText(actual)
        cmb.setCurrentIndex(idx if idx >= 0 else 0)

    def _actualizar_textos_conexion(self, mensaje: str = "Desconectado") -> None:
        ui = self.ui
        if self.broker_activo:
            host = ui.cmb_puertos.currentText()
            brazo = "ESP32-S3 en linea" if self.mqtt.en_linea else "ESP32-S3 fuera de linea"
            ui.lbl_conexion.setText(f"Broker {host} | {brazo}")
            ui.lbl_conexion.setStyleSheet(f"color: {COLOR_OK if self.mqtt.en_linea else COLOR_AVISO};")
            ui.lbl_conexion_inicio.setText(f"Brazo: {'en linea' if self.mqtt.en_linea else 'fuera de linea'}")
            ui.btn_conectar.setText("DESCONECTAR")
            self.lbl_estado_barra.setText(f"MQTT: {host} | {brazo}")
        else:
            ui.lbl_conexion.setText(mensaje)
            ui.lbl_conexion.setStyleSheet(f"color: {COLOR_MAL};")
            ui.lbl_conexion_inicio.setText("Brazo: sin conexion")
            ui.btn_conectar.setText("CONECTAR" if self.mqtt.cliente is None else "DESCONECTAR")
            self.lbl_estado_barra.setText("MQTT: desconectado")
        editable = self.mqtt.cliente is None
        ui.cmb_puertos.setEnabled(editable)
        ui.cmb_baudios.setEnabled(editable)
        ui.btn_refrescar.setEnabled(editable)

    def _conectar_desconectar(self) -> None:
        if self.mqtt.cliente is not None:
            if self.en_proceso:
                self.mqtt.cancelar()
            self.mqtt.desconectar()
            self.broker_activo = False
            self._al_perder_brazo("Desconectado")
            return
        host = self.ui.cmb_puertos.currentText().strip() or "localhost"
        try:
            puerto = int(self.ui.cmb_baudios.currentText())
        except ValueError:
            QtWidgets.QMessageBox.warning(self, "MQTT", "El puerto debe ser un número (normalmente 1883).")
            return
        self.mqtt.conectar(host, puerto)
        self._actualizar_textos_conexion(f"Conectando a {host}:{puerto}...")

    def _enviar_sin_us(self) -> None:
        """US0: con 'Usar ultrasonido' desmarcada, avisa a la STM32 apenas hay conexión ($SIM,US,0)."""
        if not self.chk_usar_us.isChecked():
            self.mqtt.publicar(P.cmd_sim("US", 0))

    def _al_cambiar_broker(self, ok: bool, mensaje: str) -> None:
        self.broker_activo = ok
        if ok:
            self.statusBar().showMessage(mensaje, 3000)
            self._actualizar_textos_conexion()
            self._enviar_sin_us()
        else:
            self._al_perder_brazo(mensaje)

    def _al_cambiar_brazo(self, estado: str) -> None:
        self._actualizar_textos_conexion()
        if estado == "online":
            self.statusBar().showMessage("Brazo en linea", 3000)
            self._enviar_sin_us()                                     # US0
        elif self.en_proceso:
            # No se cancela: el secuenciador sigue esperando y, si el brazo vuelve, continúa
            # (recupera el DONE perdido por el STAT). Solo se avisa.
            self.ui.lbl_fase.setText("Brazo fuera de linea: esperando que vuelva...")
            self.statusBar().showMessage("Brazo fuera de linea", 5000)

    def _al_perder_brazo(self, mensaje: str) -> None:
        self._actualizar_textos_conexion(mensaje)
        self.estado_bomba = "REPOSO"
        self.icono.set_estado("REPOSO")
        self.ui.lbl_bomba.setText("Bomba: -")
        if self.en_proceso:
            self._cancelar_proceso("Proceso detenido: se perdio la conexion")
        self.estado_stat, self.vac_stat = "-", 0          # M4
        self.servos_man = None
        self.man_mov_hasta = 0.0
        self._poner_pose_actual(None)
        self._actualizar_panel_manual()

    def enviar(self, linea: str, silencioso: bool = False) -> bool:
        if not self.mqtt.publicar(linea):
            if not silencioso:
                self.statusBar().showMessage("Sin conexión (ADMINISTRAR).", 3000)
            return False
        return True

    # ---------------- Eventos del secuenciador (memoria 5.4) ----------------
    def _paso(self, idx: int):
        return self.trabajo.pasos[idx] if self.trabajo and 0 <= idx < len(self.trabajo.pasos) else None

    def _poner_bomba(self, estado: str) -> None:
        if estado != self.estado_bomba:
            self.estado_bomba = estado
            self.icono.set_estado(estado)
        self.ui.lbl_bomba.setText(f"Bomba: {estado}")

    def _al_evento(self, e: dict) -> None:
        t = e["tipo"]
        if t == "stat":                                  # estado de la bomba para el muestreo
            self._poner_bomba(ESTADO_BOMBA_POR_VAC.get(e.get("vac", 0), "REPOSO"))
            self.estado_stat, self.vac_stat = e.get("estado", "-"), e.get("vac", 0)   # M4
            self._actualizar_panel_manual()
            return
        if t == "manual":                                # M4: resultado de un $MAN
            self._al_resultado_manual(e)
            return
        if not self.en_proceso and t not in ("aviso", "error", "fin"):
            return
        if t == "inicio":
            self.ui.lbl_paso.setText(f"Cubo 0 de {e['total']}")
            self.ui.lbl_fase.setText("Configurando las casillas...")
        elif t == "fase":
            self._cerrar_dialogo_wait()
            paso = self._paso(e["idx"])
            if paso is not None:
                destino = (f"nivel {paso.celda[1]}" if paso.celda.startswith("T")
                           else f"celda {CELDAS_PALETIZAR.index(paso.celda) + 1} ({paso.celda})")
                self.ui.lbl_paso.setText(f"Cubo {e['idx'] + 1} de {self.total_cubos}: "
                                         f"{NOMBRE_COLOR.get(paso.color, paso.color)} -> {destino}")
            self.ui.lbl_fase.setText(TEXTO_FASE.get(e["fase"], e["fase"]))
            self.fase_actual, self.cubo_actual = e["fase"], e["idx"] + 1          # CEL2
            if e["fase"] == "BUSCAR":                    # B4.2: cubo nuevo -> casillas sin leer
                self.panel_casillas.reiniciar(paso.color if paso else None)
            self._poner_bomba(ESTADO_BOMBA_POR_FASE.get(e["fase"], self.estado_bomba))
        elif t == "leyendo":                             # B4.2
            self.panel_casillas.marcar_leyendo(e["casilla"] or 0)
            self.ui.lbl_fase.setText(f"Leyendo el color de la casilla {e['casilla']}...")
        elif t == "leido":                               # B4.2
            self.panel_casillas.marcar_leido(e["casilla"] or 0, e["color"])
            paso = self._paso(e["idx"])
            nombre = NOMBRE_COLOR.get(e["color"], e["color"]).upper().translate(SIN_TILDES)
            if paso and e["color"] == paso.color:
                extra = ": es el que se busca"
            elif e["color"] == "N":
                extra = ""
            elif e["color"] == "X":
                extra = ": leo otra vez"
            else:
                extra = f": se busca {NOMBRE_COLOR.get(paso.color, '?') if paso else '?'}, reviso otra casilla"
            self.ui.lbl_fase.setText(f"Casilla {e['casilla']}: {nombre}{extra}")
            self.lbl_sensores.setText(f"Color: {nombre} (casilla {e['casilla']})")
        elif t == "done":
            self._cerrar_dialogo_wait()
            hechos = e["idx"] + 1
            self.cubos_hechos = hechos                   # CEL2
            self.ui.progressBar.setValue(round(100 * hechos / max(e["total"], 1)))
            self.ui.lbl_paso.setText(f"Cubo {hechos} de {e['total']} colocado")
            self._poner_bomba("REPOSO")
        elif t == "wait":
            self._poner_bomba("REPOSO")                  # en standby la bomba está apagada
            self._mostrar_wait(e)
        elif t == "config":                              # D6: respuesta $CFG de la STM32
            if e["que"] == "US":                         # US0
                texto = "ultrasonido " + ("ACTIVADO" if e["valor"] else "DESACTIVADO (decide el color)")
            else:
                texto = f"{e['que']} {'REAL' if e['valor'] else 'simulado'}"
            self.statusBar().showMessage(f"STM32: {texto}", 6000)
        elif t == "aviso":
            self.statusBar().showMessage(f"Aviso: {e['texto']}", 8000)
            self._aviso_movil(f"Aviso: {e['texto']}")
            if self.en_proceso and "sin comunicaci" in e["texto"]:
                self.ui.lbl_fase.setText("Sin comunicacion con el brazo: esperando...")
        elif t == "error":
            print(f"ERROR {e['texto']}")
            if self.en_proceso:
                self._cancelar_proceso(f"Error: {e['texto']}")
            else:
                self._aviso_movil(f"Error: {e['texto']}")
            QtWidgets.QMessageBox.warning(self, "Trabajo detenido", e["texto"])
        elif t == "fin":
            if e.get("registro") is not None:            # R2
                QtCore.QTimer.singleShot(0, lambda r=e["registro"]: self._al_terminar_registro(r))
            if e["estado"] == "completo" and self.en_proceso:
                self._proceso_terminado()
            elif e["estado"] == "cancelado" and self.en_proceso:
                self._cancelar_proceso("Trabajo cancelado")

    # ---------------- Ventana de standby (WAIT) ----------------
    def _texto_wait(self, e: dict) -> str:
        paso = self._paso(e["idx"])
        pedido = NOMBRE_COLOR.get(paso.color if paso else e.get("pedido", "?"), "?")
        if e["motivo"] == "NO_CUBE":
            return (f"Falta el cubo en la casilla {e['casilla']}.\n\n"
                    f"Coloca un cubo {pedido} en la casilla {e['casilla']} y pulsa \"Correccion hecha\".")
        if e["motivo"] == "SENSOR":                       # D6: WAIT,SENSOR,US|COLOR
            if e["sensor"] == "US":
                return ("El ultrasonido no responde (sin eco).\n\n"
                        "Revisa el HC-SR04 (TRIG PB12, ECHO PB13, 5 V, GND) y que nada lo tape, "
                        "y pulsa \"Correccion hecha\" para medir otra vez.")
            return ("El sensor de color no responde.\n\n"
                    "Revisa el TCS34725 (SCL PB8, SDA PB9, VIN, GND) y pulsa \"Correccion hecha\" para leer otra vez.")
        detalle = "\n".join(f"   Casilla {i}: {NOMBRE_COLOR.get(c, c)}" for i, c in enumerate(e["casillas"], start=1))
        return (f"No se encontro un cubo {NOMBRE_COLOR.get(e['pedido'], e['pedido'])}.\n\n{detalle}\n\n"
                f"Coloca un cubo {NOMBRE_COLOR.get(e['pedido'], e['pedido'])} en su casilla "
                f"y pulsa \"Correccion hecha\".")

    def _mostrar_wait(self, e: dict) -> None:
        self._cerrar_dialogo_wait()
        texto = self._texto_wait(e)
        self._nota_registro("Ventana de espera: " + texto.split(chr(10))[0])
        self.ui.lbl_fase.setText("STANDBY: " + texto.split("\n")[0].translate(SIN_TILDES))
        caja = QtWidgets.QMessageBox(self)
        caja.setIcon(QtWidgets.QMessageBox.Icon.Warning)
        caja.setWindowTitle("Brazo en espera")
        caja.setText(texto)
        boton_ok = caja.addButton("Correccion hecha", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
        boton_cancelar = caja.addButton("Cancelar trabajo", QtWidgets.QMessageBox.ButtonRole.RejectRole)
        caja.setModal(False)                             # no bloquea: los eventos siguen llegando
        boton_ok.setEnabled(not self._bloqueo_movil)     # CEL2: con el celular al mando, la corrección la pide él

        def al_pulsar(boton):
            self.dialogo_wait = None
            self._boton_wait_ok = None
            if boton is boton_ok:
                self._wait_corregido()
            elif boton is boton_cancelar:
                self.wait_actual = None
                self.detener_proceso("Cancelar trabajo (ventana de espera)")

        caja.buttonClicked.connect(al_pulsar)
        self.dialogo_wait = caja
        self._boton_wait_ok = boton_ok
        self.wait_actual = {"texto": texto, "motivo": e.get("motivo"), "casilla": e.get("casilla"),
                            "sensor": e.get("sensor")}
        self.fase_actual = "WAIT"
        self._aviso_movil("Brazo en espera: " + texto.split("\n")[0])
        caja.show()

    def _wait_corregido(self) -> None:
        """'Corrección hecha' (botón de la ventana de espera o pedido 'retry' del celular)."""
        self._cerrar_dialogo_wait()
        self.ui.lbl_fase.setText("Correccion hecha: verificando otra vez...")
        self.panel_casillas.reiniciar(self.panel_casillas.pedido)   # B4.2: lecturas nuevas
        self._nota_registro("Corrección hecha")
        self.mqtt.corregido()

    def _cerrar_dialogo_wait(self) -> None:
        self.wait_actual = None                          # CEL2
        self._boton_wait_ok = None
        if self.fase_actual == "WAIT":
            self.fase_actual = ""
        if self.dialogo_wait is not None:
            caja, self.dialogo_wait = self.dialogo_wait, None
            caja.close()

    def _al_cambiar_paro(self, activo: bool) -> None:
        if activo == self.paro_activo:
            return
        self.paro_activo = activo
        if activo:
            if self.en_proceso:
                self._cancelar_proceso("PARO DE EMERGENCIA: proceso detenido")
            self.ui.label_tueleccionestaenproceso.setText("PARO DE EMERGENCIA")
            self.ui.lbl_conexion_inicio.setText("PARO DE EMERGENCIA ACTIVO")
            self.ui.lbl_conexion_inicio.setStyleSheet(f"color: {COLOR_MAL};")
            self.statusBar().showMessage("PARO DE EMERGENCIA ACTIVO: libera el switch para continuar")
            QtWidgets.QMessageBox.critical(
                self, "Paro de emergencia",
                "Se activó el paro de emergencia.\nEl brazo y la bomba están detenidos.\n"
                "Libera el switch para volver a operar.")
        else:
            self.ui.lbl_conexion_inicio.setStyleSheet("")
            self.ui.label_tueleccionestaenproceso.setText("TU ELECCION ESTA EN PROCESO")
            self._actualizar_textos_conexion()
            self.statusBar().showMessage("Paro liberado: el brazo está listo para una nueva orden", 5000)

    def _preguntar_cierre_con_bomba(self) -> str:
        """M4: 'soltar' | 'dejar' | 'cancelar' (separado para que la prueba lo reemplace sin abrir ventanas)."""
        caja = QtWidgets.QMessageBox(self)
        caja.setIcon(QtWidgets.QMessageBox.Icon.Warning)
        caja.setWindowTitle("Bomba encendida")
        caja.setText("La bomba está encendida: hay un cubo agarrado.\n\n"
                     "\"Soltar y cerrar\" suelta el cubo (el operario debe sostenerlo).\n"
                     "\"Cerrar dejándolo agarrado\" deja la bomba encendida.")
        b_soltar = caja.addButton("Soltar y cerrar", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
        b_dejar = caja.addButton("Cerrar dejándolo agarrado", QtWidgets.QMessageBox.ButtonRole.DestructiveRole)
        caja.addButton("Cancelar", QtWidgets.QMessageBox.ButtonRole.RejectRole)
        caja.exec()
        return "soltar" if caja.clickedButton() is b_soltar else ("dejar" if caja.clickedButton() is b_dejar
                                                                  else "cancelar")

    def closeEvent(self, evento) -> None:
        # M4: con la bomba encendida (según $STAT) se pregunta antes de cerrar
        if self.mqtt.activo() and self.vac_stat == 1:
            r = self._preguntar_cierre_con_bomba()
            if r == "cancelar":
                evento.ignore()
                return
            if r == "soltar":
                if self.en_proceso:
                    self.mqtt.cancelar()
                    self.en_proceso = False
                err, falla = self.mqtt.manual_bloqueante(lambda s: P.cmd_man_vac(s, 0, 1), "Soltar y cerrar")
                if err or falla:
                    self._aviso_manual("No se pudo soltar",
                                       f"{falla or TEXTO_ERROR_MAN.get(err, err)}\n\nLa interfaz sigue abierta.")
                    evento.ignore()
                    return
        if self.muestreando:
            self._detener_muestreo()
        if self.en_proceso:
            self.mqtt.cancelar()
        self._apagar_movil()                             # CEL2: se cierra el puerto 8080
        self.mqtt.desconectar()
        super().closeEvent(evento)


def main() -> int:
    global T_MS_INTERFAZ
    import argparse
    ap = argparse.ArgumentParser(description="Iris Pick - interfaz")
    ap.add_argument("--host", help="IP del broker: se conecta sola al abrir")
    ap.add_argument("--sim", action="store_true", help="sin placas: STM32 simulada dentro de la interfaz")
    ap.add_argument("--sim-energizado", action="store_true",
                    help="con --sim: los ejes simulados arrancan energizados (acepta $MAN MOVE/HOME sin 'home')")
    ap.add_argument("--t-ms", type=int, default=None,
                    help=f"duración de cada paso en ms (por defecto {T_MS_INTERFAZ}; 0 = la de poses.json)")
    a, resto = ap.parse_known_args()
    if a.t_ms is not None:
        T_MS_INTERFAZ = a.t_ms or None
    app = QtWidgets.QApplication([sys.argv[0]] + resto)
    ventana = HMI()
    ventana.mqtt.sim_energizado = a.sim_energizado
    ventana.show()
    if a.sim or a.host:
        host = "sim" if a.sim else a.host
        ventana.ui.cmb_puertos.setEditText(host)
        ventana.mqtt.conectar(host, MQTT_PUERTO)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
