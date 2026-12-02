"""movil.py — C1: control desde el celular por HTTP simple (solo PC).

La PC sigue siendo la ÚNICA que habla con la STM32. Este servidor solo recibe PEDIDOS del celular y los deja en una
cola; la interfaz (hilo de Qt) los lee con siguiente_pedido(), los ejecuta con las mismas funciones que sus botones y
contesta con pedido.responder(ok, motivo). El servidor nunca toca widgets ni el MQTT.

Tecnología: http.server de la biblioteca estándar (ThreadingHTTPServer: un hilo por petición). Nada que instalar.
Se podría reemplazar por Flask/FastAPI o websockets, pero no hace falta para consultas cada 0,4 s en una red local.

Rutas (JSON salvo la página):
  GET  /               página del celular (pc/movil/index.html; sin PIN solo muestra la pantalla del PIN)
  GET  /<archivo>      archivos de pc/movil/ (fuente, etc.), solo nombres sueltos con extensión permitida
  POST /entrar {pin}               -> {ok, token, rol} | {ok:false, motivo}
  GET  /estado?t=TOKEN             -> {ok, rol, mando_libre, espectadores, ...estado publicado por la interfaz}
                                      (renueva el mando si este token lo tiene)
  POST /pedido {token, tipo, ...}  -> {ok, motivo}   solo el MANDO (tomar_mando lo puede pedir cualquiera)
  POST /stop {token}               -> {ok, motivo}   cualquier dispositivo con PIN
  POST /salir {token}              -> {ok}

Reglas del mando: el primer dispositivo que entra con el PIN recibe el MANDO; los demás son ESPECTADORES. Un solo
mando a la vez. Se renueva con cada /estado; T_MANDO s sin consultar -> lo pierde (queda libre: lo toma el próximo
que entre o que pida tomar_mando).
[CEL1, ajuste 23 nov] Prioridad de la PC: retomar_control() quita el mando y lo deja EN LA PC hasta ceder_mando()
(mientras tanto tomar_mando -> "La PC tiene el mando." y los que entran son espectadores). Un celular solo recibe o
toma el mando con el brazo en reposo (la interfaz lo dice en publicar_estado(..., reposo=)): con la FSM fuera de IDLE
o un trabajo en curso entra como espectador. El que ya tiene el mando lo conserva durante su trabajo.
"""
from __future__ import annotations

import json
import os
import queue
import secrets
import socket
import threading
import time
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

PUERTO_MOVIL = 8080
T_MANDO = 5.0                # s sin consultar /estado -> pierde el mando
T_SESION = 60.0              # s sin consultar -> se olvida la sesión de un espectador
T_RESPUESTA = 8.0            # s que una petición espera la respuesta (un $MAN con 3 reintentos tarda hasta ~5 s)
MAX_FALLOS_PIN, T_BLOQUEO_PIN = 5, 30.0
MAX_CUERPO = 4096
CARPETA_PAGINA = Path(__file__).resolve().parent / "movil"
EXT_PERMITIDAS = {".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8",
                  ".js": "application/javascript; charset=utf-8", ".ttf": "font/ttf", ".otf": "font/otf",
                  ".woff": "font/woff", ".woff2": "font/woff2", ".png": "image/png", ".svg": "image/svg+xml"}

MANDO, ESPECTADOR = "mando", "espectador"
TIPOS_PEDIDO = {"paletizar", "apilar", "manual_ir", "manual_mover", "agarrar", "soltar", "home", "retry",
                "cancelar", "tomar_mando"}

# Textos (los de la ejecución real los pone la interfaz, que usa los mismos que sus botones)
TXT_PIN_MALO = "PIN incorrecto."
TXT_BLOQUEO = "Demasiados intentos con PIN incorrecto: espera {s} s."
TXT_SIN_PIN = "Escribe el PIN que muestra la PC."
TXT_ESPECTADOR = "Eres espectador: solo el dispositivo con el mando puede hacer eso (STOP sí está disponible)."
TXT_MANDO_OCUPADO = "Otro dispositivo tiene el mando."
TXT_PC_MANDO = "La PC tiene el mando."
TXT_NO_REPOSO = "Hay un trabajo o un movimiento en curso: el mando solo se toma con el brazo en reposo (IDLE)."
TXT_TIPO = "Pedido desconocido: {t}"
TXT_SIN_RESPUESTA = "La PC no respondió al pedido (¿interfaz ocupada?)."

PAGINA_PENDIENTE = ("<!doctype html><meta charset='utf-8'><meta name='viewport' content='width=device-width'>"
                    "<body style='background:#000;color:#fff;font-family:sans-serif'>"
                    "<p>Iris Pick: la página del celular todavía no está instalada (pc/movil/index.html).</p>")


def _adaptadores_windows() -> list[tuple[str, str, bool]]:
    """[(ip, nombre del adaptador, es_wifi)] de los adaptadores ACTIVOS (GetAdaptersAddresses de iphlpapi, por
    ctypes; nada que instalar). [] fuera de Windows o si algo falla."""
    if os.name != "nt":
        return []
    try:
        import ctypes
        from ctypes import wintypes

        class SOCKADDR(ctypes.Structure):
            _fields_ = [("family", ctypes.c_ushort), ("data", ctypes.c_ubyte * 14)]

        class SOCKET_ADDRESS(ctypes.Structure):
            _fields_ = [("lpSockaddr", ctypes.POINTER(SOCKADDR)), ("iSockaddrLength", ctypes.c_int)]

        class UNICAST(ctypes.Structure):
            pass
        UNICAST._fields_ = [("Length", ctypes.c_ulong), ("Flags", wintypes.DWORD),
                            ("Next", ctypes.POINTER(UNICAST)), ("Address", SOCKET_ADDRESS)]

        class ADAPTADOR(ctypes.Structure):
            pass
        ADAPTADOR._fields_ = [("Length", ctypes.c_ulong), ("IfIndex", wintypes.DWORD),
                              ("Next", ctypes.POINTER(ADAPTADOR)), ("AdapterName", ctypes.c_char_p),
                              ("FirstUnicastAddress", ctypes.POINTER(UNICAST)),
                              ("FirstAnycastAddress", ctypes.c_void_p), ("FirstMulticastAddress", ctypes.c_void_p),
                              ("FirstDnsServerAddress", ctypes.c_void_p), ("DnsSuffix", ctypes.c_wchar_p),
                              ("Description", ctypes.c_wchar_p), ("FriendlyName", ctypes.c_wchar_p),
                              ("PhysicalAddress", ctypes.c_ubyte * 8), ("PhysicalAddressLength", wintypes.DWORD),
                              ("Flags", wintypes.DWORD), ("Mtu", wintypes.DWORD), ("IfType", wintypes.DWORD),
                              ("OperStatus", ctypes.c_int)]
        AF_INET, SALTAR = 2, 0x2 | 0x4 | 0x8          # sin anycast, multicast ni DNS
        IF_WIFI, ACTIVO, ERROR_BUFFER_OVERFLOW = 71, 1, 111
        largo = ctypes.c_ulong(16384)
        for _ in range(4):
            buf = ctypes.create_string_buffer(largo.value)
            r = ctypes.windll.iphlpapi.GetAdaptersAddresses(AF_INET, SALTAR, None, buf, ctypes.byref(largo))
            if r == 0:
                break
            if r != ERROR_BUFFER_OVERFLOW:
                return []
        else:
            return []
        salida: list[tuple[str, str, bool]] = []
        p = ctypes.cast(buf, ctypes.POINTER(ADAPTADOR))
        while p:
            a = p.contents
            if a.OperStatus == ACTIVO:
                u = a.FirstUnicastAddress
                while u:
                    sa = u.contents.Address.lpSockaddr
                    if sa and sa.contents.family == AF_INET:
                        ip = ".".join(str(b) for b in sa.contents.data[2:6])
                        salida.append((ip, a.FriendlyName or "", a.IfType == IF_WIFI))
                    u = u.contents.Next
            p = a.Next
        return salida
    except Exception:  # noqa: BLE001  (solo sirve para ordenar y nombrar; hay plan B)
        return []


def interfaces_ipv4() -> list[tuple[str, str]]:
    """[(ip, nombre del adaptador o '')]: todas las IPv4 del PC sin 127.x ni 169.254.x (APIPA: sin red).
    Orden: Wi-Fi primero, luego la de la ruta por defecto, luego el resto."""
    nombres: dict[str, str] = {}
    wifi: list[str] = []
    for ip, nombre, es_wifi in _adaptadores_windows():
        nombres.setdefault(ip, nombre)
        if es_wifi:
            wifi.append(ip)
    orden = wifi + ips_lan() + list(nombres)
    vistas: list[str] = []
    for ip in orden:
        if ip not in vistas and not ip.startswith(("127.", "169.254.", "0.")):
            vistas.append(ip)
    return [(ip, nombres.get(ip, "")) for ip in vistas]


def ips_lan() -> list[str]:
    """IP IPv4 de este PC en la red local (sin 127.x ni 169.254.x); la de la ruta por defecto primero."""
    ips: list[str] = []
    try:                                     # UDP "connect" no envía nada: solo elige la interfaz de salida
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            ips.append(s.getsockname()[0])
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.append(info[4][0])
    except OSError:
        pass
    vistas: list[str] = []
    for ip in ips:
        if ip not in vistas and not ip.startswith(("127.", "169.254.", "0.")):
            vistas.append(ip)
    return vistas


@dataclass
class Pedido:
    """Un pedido del celular para la interfaz. La interfaz lo ejecuta y llama responder()."""
    tipo: str
    datos: dict
    token: str
    rol: str
    _hecho: threading.Event = field(default_factory=threading.Event, repr=False)
    ok: bool = False
    motivo: str = ""
    diferido: bool = False       # la interfaz contestará después (resultado de un $MAN)

    def responder(self, ok: bool, motivo: str = "") -> None:
        self.ok, self.motivo = bool(ok), str(motivo)
        self._hecho.set()

    def esperar(self, t: float) -> bool:
        return self._hecho.wait(t)

    @property
    def respondido(self) -> bool:
        return self._hecho.is_set()


@dataclass
class _Sesion:
    ip: str
    visto: float


class ServidorMovil:
    """Servidor HTTP del celular. Se crea al marcar la casilla y se detiene al desmarcarla."""

    def __init__(self, puerto: int = PUERTO_MOVIL, host: str = "0.0.0.0", pin_anterior: str | None = None,
                 t_mando: float = T_MANDO, t_respuesta: float = T_RESPUESTA, reloj=time.monotonic):
        self.puerto_pedido, self.host = puerto, host
        self.t_mando, self.t_respuesta, self.reloj = t_mando, t_respuesta, reloj
        self.pin = self._pin_nuevo(pin_anterior)
        self._lock = threading.Lock()
        self._sesiones: dict[str, _Sesion] = {}
        self._mando: str | None = None
        self._pc_mando = False                              # True tras retomar_control() hasta ceder_mando()
        self._reposo = True                                 # lo pone la interfaz: FSM IDLE y sin trabajo
        self._fallos: dict[str, tuple[int, float]] = {}     # ip -> (fallos seguidos, bloqueado hasta)
        self._estado: dict = {}
        self._cola: queue.Queue[Pedido] = queue.Queue()
        self._httpd: ThreadingHTTPServer | None = None
        self._hilo: threading.Thread | None = None

    # ---------------- vida del servidor ----------------
    @staticmethod
    def _pin_nuevo(anterior: str | None) -> str:
        while True:
            pin = f"{secrets.randbelow(10000):04d}"
            if pin != anterior:
                return pin

    def iniciar(self) -> None:
        """Abre el puerto. Lanza OSError si está ocupado (la interfaz lo muestra)."""
        servidor = self

        class Manejador(_Manejador):
            srv = servidor

        httpd = _HTTPServer((self.host, self.puerto_pedido), Manejador)
        self._httpd = httpd
        self._hilo = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.2},
                                      name="servidor_movil", daemon=True)
        self._hilo.start()

    def detener(self) -> None:
        """Cierra el puerto y olvida sesiones; los pedidos sin contestar reciben 'servidor detenido'."""
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        if self._hilo is not None:
            self._hilo.join(2.0)
            self._hilo = None
        with self._lock:
            self._sesiones.clear()
            self._mando = None
        while True:
            try:
                self._cola.get_nowait().responder(False, "Control desde el celular desactivado en la PC.")
            except queue.Empty:
                break

    @property
    def activo(self) -> bool:
        return self._httpd is not None

    @property
    def puerto(self) -> int:
        return self._httpd.server_address[1] if self._httpd else self.puerto_pedido

    def direcciones(self) -> list[str]:
        return [u for u, _ in self.direcciones_detalle()]

    def direcciones_detalle(self) -> list[tuple[str, str]]:
        """[(http://ip:puerto, nombre del adaptador)] con todas las IPv4 (Wi-Fi primero)."""
        lista = [(f"http://{ip}:{self.puerto}", nombre) for ip, nombre in interfaces_ipv4()]
        return lista or [(f"http://localhost:{self.puerto}", "")]

    # ---------------- lado de la interfaz (hilo de Qt) ----------------
    def publicar_estado(self, estado: dict, reposo: bool = True) -> None:
        """La interfaz publica aquí lo que debe ver el celular (copia; se llama desde el hilo de Qt).
        reposo = FSM en IDLE, sin trabajo ni movimiento: solo así un celular puede recibir o tomar el mando."""
        with self._lock:
            self._estado = dict(estado)
            self._reposo = bool(reposo)

    def siguiente_pedido(self) -> Pedido | None:
        try:
            return self._cola.get_nowait()
        except queue.Empty:
            return None

    def hay_mando(self) -> bool:
        with self._lock:
            self._revisar()
            return self._mando is not None

    def tiene_mando(self, token: str) -> bool:
        with self._lock:
            self._revisar()
            return token is not None and token == self._mando

    def retomar_control(self) -> None:
        """La PC quita el mando al celular de inmediato (pasa a espectador) y se lo queda hasta ceder_mando()."""
        with self._lock:
            self._mando = None
            self._pc_mando = True

    def ceder_mando(self) -> None:
        """La PC deja el mando libre: lo toma el próximo celular que entre o que pulse 'Tomar mando'."""
        with self._lock:
            self._pc_mando = False

    @property
    def pc_tiene_mando(self) -> bool:
        return self._pc_mando

    def resumen(self) -> dict:
        with self._lock:
            self._revisar()
            return {"mando": self._mando is not None, "dispositivos": len(self._sesiones),
                    "pc_mando": self._pc_mando}

    def _motivo_sin_mando(self) -> str | None:
        """Por qué un celular no puede recibir el mando ahora (None = puede). Con el lock tomado."""
        if self._pc_mando:
            return TXT_PC_MANDO
        if not self._reposo:
            return TXT_NO_REPOSO
        return None

    # ---------------- reglas (con el lock tomado) ----------------
    def _revisar(self) -> None:
        ahora = self.reloj()
        if self._mando is not None:
            s = self._sesiones.get(self._mando)
            if s is None or ahora - s.visto > self.t_mando:
                self._mando = None
        for tok in [t for t, s in self._sesiones.items() if ahora - s.visto > T_SESION and t != self._mando]:
            del self._sesiones[tok]

    def _rol(self, token: str) -> str:
        return MANDO if token == self._mando else ESPECTADOR

    def _sesion(self, token) -> _Sesion | None:
        """Sesión válida o None; renueva 'visto'."""
        if not isinstance(token, str):
            return None
        self._revisar()
        s = self._sesiones.get(token)
        if s is not None:
            s.visto = self.reloj()
        return s

    # ---------------- rutas ----------------
    def entrar(self, ip: str, pin) -> tuple[int, dict]:
        with self._lock:
            ahora = self.reloj()
            fallos, hasta = self._fallos.get(ip, (0, 0.0))
            if ahora < hasta:
                return 429, {"ok": False, "motivo": TXT_BLOQUEO.format(s=int(hasta - ahora) + 1)}
            if not isinstance(pin, str) or not secrets.compare_digest(pin.strip(), self.pin):
                fallos += 1
                if fallos >= MAX_FALLOS_PIN:
                    self._fallos[ip] = (0, ahora + T_BLOQUEO_PIN)
                    return 429, {"ok": False, "motivo": TXT_BLOQUEO.format(s=int(T_BLOQUEO_PIN))}
                self._fallos[ip] = (fallos, 0.0)
                return 403, {"ok": False, "motivo": TXT_PIN_MALO}
            self._fallos.pop(ip, None)
            self._revisar()
            token = secrets.token_urlsafe(16)
            self._sesiones[token] = _Sesion(ip, ahora)
            motivo = self._motivo_sin_mando()
            if self._mando is None and motivo is None:
                self._mando = token
            r = {"ok": True, "token": token, "rol": self._rol(token)}
            if r["rol"] == ESPECTADOR:
                r["motivo"] = TXT_MANDO_OCUPADO if self._mando is not None else motivo
            return 200, r

    def estado(self, token) -> tuple[int, dict]:
        with self._lock:
            if self._sesion(token) is None:
                return 401, {"ok": False, "motivo": TXT_SIN_PIN}
            r = dict(self._estado)
            r.update(ok=True, rol=self._rol(token), mando_libre=self._mando is None and not self._pc_mando,
                     pc_mando=self._pc_mando, espectadores=sum(1 for t in self._sesiones if t != self._mando))
            return 200, r

    def pedido(self, cuerpo: dict) -> tuple[int, dict]:
        token, tipo = cuerpo.get("token"), cuerpo.get("tipo")
        with self._lock:
            if self._sesion(token) is None:
                return 401, {"ok": False, "motivo": TXT_SIN_PIN}
            if tipo not in TIPOS_PEDIDO:
                return 400, {"ok": False, "motivo": TXT_TIPO.format(t=tipo)}
            if tipo == "tomar_mando":
                if self._mando == token:
                    return 200, {"ok": True, "motivo": "Tienes el mando.", "rol": MANDO}
                if self._mando is not None:
                    return 409, {"ok": False, "motivo": TXT_MANDO_OCUPADO, "rol": ESPECTADOR, "codigo": "OCUPADO"}
                motivo = self._motivo_sin_mando()
                if motivo is not None:             # codigo: la página reintenta sola si es NO_REPOSO
                    return 409, {"ok": False, "motivo": motivo, "rol": ESPECTADOR,
                                 "codigo": "PC_MANDO" if motivo == TXT_PC_MANDO else "NO_REPOSO"}
                self._mando = token
                return 200, {"ok": True, "motivo": "Tienes el mando.", "rol": MANDO}
            if token != self._mando:
                return 403, {"ok": False, "motivo": TXT_ESPECTADOR, "rol": ESPECTADOR}
            datos = {k: v for k, v in cuerpo.items() if k not in ("token", "tipo")}
            p = Pedido(tipo, datos, token, MANDO)
        return self._pasar(p)

    def stop(self, cuerpo: dict) -> tuple[int, dict]:
        token = cuerpo.get("token")
        with self._lock:
            if self._sesion(token) is None:
                return 401, {"ok": False, "motivo": TXT_SIN_PIN}
            p = Pedido("stop", {}, token, self._rol(token))
        return self._pasar(p)

    def salir(self, cuerpo: dict) -> tuple[int, dict]:
        with self._lock:
            token = cuerpo.get("token")
            if isinstance(token, str) and token in self._sesiones:
                del self._sesiones[token]
                if self._mando == token:
                    self._mando = None
        return 200, {"ok": True}

    def _pasar(self, p: Pedido) -> tuple[int, dict]:
        """Deja el pedido en la cola y espera la respuesta de la interfaz (fuera del lock)."""
        self._cola.put(p)
        if not p.esperar(self.t_respuesta):
            return 504, {"ok": False, "motivo": TXT_SIN_RESPUESTA}
        return 200, {"ok": p.ok, "motivo": p.motivo}


class _HTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    # En Windows SO_REUSEADDR deja que OTRO programa abra el mismo puerto sin error: se desactiva.
    allow_reuse_address = os.name != "nt"


class _Manejador(BaseHTTPRequestHandler):
    srv: ServidorMovil
    server_version = "IrisPick"
    sys_version = ""

    def log_message(self, *args) -> None:       # sin stderr (con pythonw no existe)
        pass

    def _json(self, codigo: int, datos: dict) -> None:
        cuerpo = json.dumps(datos, ensure_ascii=False).encode("utf-8")
        self.send_response(codigo)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(cuerpo)))
        self.end_headers()
        self.wfile.write(cuerpo)

    def _archivo(self, nombre: str) -> None:
        ruta = CARPETA_PAGINA / nombre
        tipo = EXT_PERMITIDAS.get(ruta.suffix.lower())
        if nombre != Path(nombre).name or tipo is None or not ruta.is_file():
            if nombre == "index.html":
                datos, tipo = PAGINA_PENDIENTE.encode("utf-8"), EXT_PERMITIDAS[".html"]
            else:
                self.send_error(404)
                return
        else:
            datos = ruta.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", tipo)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(datos)))
        self.end_headers()
        self.wfile.write(datos)

    def do_GET(self) -> None:
        url = urlparse(self.path)
        if url.path == "/estado":
            token = (parse_qs(url.query).get("t") or [None])[0]
            self._json(*self.srv.estado(token))
        elif url.path in ("/", "/index.html"):
            self._archivo("index.html")
        else:
            self._archivo(url.path.lstrip("/"))

    def do_POST(self) -> None:
        try:
            largo = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            largo = -1
        if not 0 <= largo <= MAX_CUERPO:
            self._json(413, {"ok": False, "motivo": "Petición demasiado grande."})
            return
        try:
            cuerpo = json.loads(self.rfile.read(largo) or b"{}")
            if not isinstance(cuerpo, dict):
                raise ValueError
        except ValueError:
            self._json(400, {"ok": False, "motivo": "JSON inválido."})
            return
        ruta = urlparse(self.path).path
        if ruta == "/entrar":
            self._json(*self.srv.entrar(self.client_address[0], cuerpo.get("pin")))
        elif ruta == "/pedido":
            self._json(*self.srv.pedido(cuerpo))
        elif ruta == "/stop":
            self._json(*self.srv.stop(cuerpo))
        elif ruta == "/salir":
            self._json(*self.srv.salir(cuerpo))
        else:
            self._json(404, {"ok": False, "motivo": "Ruta desconocida."})
