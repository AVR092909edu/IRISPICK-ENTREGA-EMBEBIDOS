"""transporte.py — Cómo viajan las líneas del protocolo. Tres opciones con la misma interfaz:

    TransporteMQTT   PC <-> broker <-> ESP32 (sistema real, Fase C)       rol 'pc' o 'brazo'
    TransporteSerie  PC <-> STM32 por cable (USB-TTL / debugger)          (Fase B, por cable)
    par_memoria()    dos extremos conectados dentro del mismo programa    (pruebas sin red)

Interfaz común:
    t.on_linea    = funcion(texto)        se llama con cada línea recibida (sin '\\n')
    t.on_conexion = funcion('online'|'offline')
    t.iniciar()   / t.enviar(texto) / t.cerrar()
Las funciones on_* se llaman desde un hilo del transporte: no deben bloquear mucho.
"""
from __future__ import annotations

import queue
import threading
import time
from typing import Callable, Optional

T_CMD, T_EVENTO, T_CONEXION = "brazo/cmd", "brazo/evento", "brazo/conexion"


class _Base:
    def __init__(self) -> None:
        self.on_linea: Optional[Callable[[str], None]] = None
        self.on_conexion: Optional[Callable[[str], None]] = None

    def _entregar(self, texto: str) -> None:
        if self.on_linea:
            self.on_linea(texto)

    def _conexion(self, estado: str) -> None:
        if self.on_conexion:
            self.on_conexion(estado)


# ----------------------------------------------------------------------------- MQTT
class TransporteMQTT(_Base):
    """rol='pc'    publica en brazo/cmd, escucha brazo/evento y brazo/conexion.
       rol='brazo' (simulador) escucha brazo/cmd, publica en brazo/evento y avisa online/offline (LWT)."""

    def __init__(self, host: str = "localhost", port: int = 1883, rol: str = "pc", cliente: str | None = None):
        super().__init__()
        import paho.mqtt.client as mqtt     # importado aquí: las pruebas en memoria no lo necesitan
        self._mqtt = mqtt
        self.host, self.port, self.rol = host, port, rol
        nombre = cliente or f"iris-{rol}-{int(time.time() * 1000) % 100000}"
        try:
            self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=nombre)
        except AttributeError:            # paho-mqtt 1.x
            self.c = mqtt.Client(client_id=nombre)
        self.c.on_connect = self._al_conectar
        self.c.on_message = self._al_mensaje
        self.c.on_disconnect = self._al_desconectar
        if rol == "brazo":
            self.c.will_set(T_CONEXION, "offline", qos=1, retain=True)
        self.conectado = threading.Event()

    def iniciar(self, espera_s: float = 5.0) -> None:
        self.c.connect(self.host, self.port, keepalive=10)
        self.c.loop_start()
        if not self.conectado.wait(espera_s):
            raise ConnectionError(f"sin respuesta del broker {self.host}:{self.port}")

    def _al_conectar(self, c, u, flags, rc, props=None):
        if getattr(rc, "is_failure", False) or (isinstance(rc, int) and rc != 0):
            return
        if self.rol == "pc":
            c.subscribe([(T_EVENTO, 1), (T_CONEXION, 1)])
        else:
            c.subscribe(T_CMD, qos=1)
            c.publish(T_CONEXION, "online", qos=1, retain=True)
        self.conectado.set()

    def _al_desconectar(self, *args):
        self.conectado.clear()

    def _al_mensaje(self, c, u, msg):
        texto = msg.payload.decode("utf-8", errors="replace").strip()
        if msg.topic == T_CONEXION:
            self._conexion(texto)
        elif texto:
            self._entregar(texto)

    def enviar(self, texto: str) -> None:
        topic = T_CMD if self.rol == "pc" else T_EVENTO
        self.c.publish(topic, texto, qos=1 if self.rol == "pc" else 0)

    def cerrar(self) -> None:
        if self.rol == "brazo":
            self.c.publish(T_CONEXION, "offline", qos=1, retain=True)
        self.c.loop_stop()
        self.c.disconnect()


# ----------------------------------------------------------------------------- puerto serie
class TransporteSerie(_Base):
    """PC conectada por cable a la STM32 (o a la ESP32). Agrega '\\n' al enviar."""

    def __init__(self, puerto: str, baud: int = 115200):
        super().__init__()
        import serial
        self.s = serial.Serial(puerto, baud, timeout=0.1)
        self._parar = threading.Event()
        self._hilo = threading.Thread(target=self._leer, daemon=True)

    def iniciar(self) -> None:
        self._hilo.start()
        self._conexion("online")

    def _leer(self) -> None:
        buf = b""
        while not self._parar.is_set():
            try:
                datos = self.s.read(256)
            except Exception:          # noqa: BLE001  puerto desconectado
                self._conexion("offline")
                return
            if not datos:
                continue
            buf += datos
            while b"\n" in buf:
                crudo, buf = buf.split(b"\n", 1)
                texto = crudo.decode("utf-8", errors="replace").strip()
                if texto:
                    self._entregar(texto)

    def enviar(self, texto: str) -> None:
        self.s.write((texto + "\n").encode("utf-8"))

    def cerrar(self) -> None:
        self._parar.set()
        self._hilo.join(timeout=1)
        self.s.close()


# ----------------------------------------------------------------------------- en memoria (pruebas)
class _ExtremoMemoria(_Base):
    def __init__(self, nombre: str):
        super().__init__()
        self.nombre = nombre
        self.otro: "_ExtremoMemoria | None" = None
        self.cola: "queue.Queue[str | None]" = queue.Queue()
        self.hilo = threading.Thread(target=self._despachar, daemon=True)
        self.latencia_s = 0.0

    def iniciar(self) -> None:
        if not self.hilo.is_alive():
            self.hilo.start()
        self._conexion("online")

    def _despachar(self) -> None:
        while True:
            t = self.cola.get()
            if t is None:
                return
            if self.latencia_s:
                time.sleep(self.latencia_s)
            self._entregar(t)

    def enviar(self, texto: str) -> None:
        if self.otro:
            self.otro.cola.put(texto)

    def cerrar(self) -> None:
        self.cola.put(None)


def par_memoria(latencia_s: float = 0.0):
    """Devuelve (extremo_pc, extremo_brazo) conectados entre sí, como si hubiera un broker y un cable."""
    pc, brazo = _ExtremoMemoria("pc"), _ExtremoMemoria("brazo")
    pc.otro, brazo.otro = brazo, pc
    pc.latencia_s = brazo.latencia_s = latencia_s
    return pc, brazo
