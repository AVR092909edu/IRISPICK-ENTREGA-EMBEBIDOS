# Iris Pick — brazo paletizador

Brazo robótico de 4 grados de libertad más rotación de muñeca, con ventosa, que **reconoce cubos por color** y los
**paletiza** en una matriz 2×2 o los **apila** en una torre de 3 niveles.

| Parte | Hardware | Función |
|---|---|---|
| Control en tiempo real | **STM32F411** (Black Pill) | Máquina de estados, servos, bomba, válvula, sensores |
| Puente inalámbrico | **ESP32-S3** | Copia líneas entre Wi-Fi (MQTT) y el UART de la STM32 |
| Supervisión | **PC con Python** | Interfaz gráfica, secuenciador de trabajos, calibración |
| Opcional | Celular (navegador) | Control remoto de la interfaz por HTTP |

```
PC (interfaz + secuenciador) ⇄ broker MQTT ⇄ Wi-Fi ⇄ ESP32-S3 ⇄ UART 115200 ⇄ STM32F411
                                                                               ├─ PWM 50 Hz → 5 servos
                                                                               ├─ GPIO → bomba y válvula
                                                                               ├─ I2C  ← sensor de color TCS34725
                                                                               └─ TRIG/ECHO ← ultrasonido HC-SR04
```

**La PC decide qué hacer, la STM32 decide cómo y cuándo, y la ESP32 solo transporta los mensajes.**

---

## Documentación

| Archivo | Para qué |
|---|---|
| [`docs/guia_comandos_iris_pick.html`](docs/guia_comandos_iris_pick.html) | **Guía de uso paso a paso.** Ábrela en el navegador: cada comando tiene botón Copiar y arriba se escribe la IP y el puerto COM |
| [`docs/guia_comandos_iris_pick.pdf`](docs/guia_comandos_iris_pick.pdf) | La misma guía para imprimir (fuente LaTeX: `.tex`) |
| [`docs/comunicacion_iris_pick.pdf`](docs/comunicacion_iris_pick.pdf) | Cómo se comunican las partes: medios, mensajes, relación con la máquina de estados y robustez |
| [`docs/guia_soldadura_pcb.pdf`](docs/guia_soldadura_pcb.pdf) | Montaje y soldadura de la PCB |
| [`pcb/lista_materiales_pcb_iris_pick.md`](pcb/lista_materiales_pcb_iris_pick.md) | Lista de materiales con alternativas |

---

## Estructura del proyecto

```
├── README.md                     este archivo
├── docs/                         guías (uso, comunicación, soldadura)
├── pc/                           software de la PC (Python)
│   ├── interfaz/                 interfaz gráfica (PySide6)
│   ├── movil/                    página del celular (HTML/CSS/JS, sin librerías externas)
│   └── poses_calibradas.json     poses medidas y calibración del ultrasonido
├── tools/                        broker, calibradores y monitores
├── logs/                         calibraciones vigentes; aquí se guardan los registros de cada sesión
├── firmware_stm32/iris_stm32/    proyecto STM32CubeMX + CMake (binario listo en build/Debug/)
├── firmware_esp32/puente_s3/     puente MQTT ⇄ UART (Arduino)
└── pcb/                          PCB en KiCad, salidas de fabricación y lista de materiales
```

### `pc/` — software de la PC

| Archivo | Qué hace |
|---|---|
| `interfaz/main.py` | Interfaz: PALETIZAR, APILAR, MODO MANUAL, ADMINISTRAR (conexión y opciones) |
| `interfaz/hmi_rgb.ui` · `hmi_rgb_ui.py` | Diseño de las pantallas (Qt Designer) y su versión generada en Python |
| `secuenciador.py` | Convierte un trabajo en órdenes `$PICK`/`$STEP` y las envía **una a la vez**, con confirmación y reintentos |
| `protocolo.py` | Formato de las tramas `$CMD,campos*CS` y checksum XOR (`python pc/protocolo.py` corre su autoprueba) |
| `transporte.py` | Cómo viajan las líneas: MQTT (sistema real), puerto serie o en memoria |
| `simulador_stm32.py` | La máquina de estados de la STM32 en Python, para probar todo sin placas |
| `registro.py` | Registro opcional de cada proceso y guardado en una memoria SD |
| `movil.py` · `movil/` | Servidor HTTP del control desde el celular (PIN, mando único, espectadores) |
| `poses_calibradas.json` | Poses del brazo y distancias del ultrasonido por casilla (las escribe el calibrador) |
| `poses.json` | Poses de ejemplo, solo para el simulador |

### `tools/` — herramientas

| Archivo | Qué hace |
|---|---|
| `iniciar_broker.bat` · `mosquitto_lan.conf` | Lanza el broker MQTT Mosquitto en la red local |
| `calibrar_b3_2.py` | Calibrador interactivo: límites de los ejes, poses (`pose`, `ir`, `t`), vacío y ultrasonido (`us R/G/B`) |
| `calibrar_color_b4.py` | Calibración del sensor de color con los cubos |
| `serial_tap.py` | Monitor de la consola de la STM32 (UART), con registro en `logs/` |
| `mqtt_tap.py` | Monitor de lo que viaja por el broker |
| `cs.py` | Cálculo del checksum de una trama |
| `requirements.txt` | Librerías de Python necesarias |

### `firmware_stm32/iris_stm32/Core/Librerias/` — firmware de la STM32

| Módulo | Qué hace |
|---|---|
| `iris_app.c` | Arranque y lazo principal; consola de diagnóstico (`?`) |
| `lineas.c` | USART1 (consola) y USART2 (ESP32) con búferes circulares; arma líneas completas |
| `protocolo.c` | Lee y verifica tramas (`$…*CS`), envía respuestas |
| `fsm.c` | **Máquina de estados**: IDLE → BUSCAR → AGARRAR → LLEVAR → SOLTAR (y ESPERA), modo manual, movimiento seguro |
| `actuadores.c` | PWM de los 5 servos (TIM3/TIM1) con rampa de 30 °/s y límites por eje; bomba y válvula |
| `color.c` | Sensor TCS34725 por I2C y clasificación R/G/B/vacía |
| `us.c` | Ultrasonido HC-SR04 (TRIG por GPIO, ECHO por interrupción y contador de ciclos) |

`Core/Src/main.c` y `iris_stm32.ioc` son la configuración de periféricos generada por STM32CubeMX.

---

## Puesta en marcha

### Instalación (una vez)

1. Python 3.11+ y las librerías: `python -m pip install -r tools/requirements.txt`
2. Mosquitto (agregado al PATH).
3. STM32CubeProgrammer para cargar la STM32; Arduino IDE con el núcleo *esp32* 3.x y la librería *PubSubClient* para la ESP32.
4. Wi-Fi de la ESP32: copiar `firmware_esp32/puente_s3/secretos_ejemplo.h` como `secretos.h` y escribir el nombre
   del hotspot (2,4 GHz), su clave y la IP de la PC.

### Cada sesión

1. Broker: `tools\iniciar_broker.bat`
2. Primer HOME por la consola, con el brazo sostenido: `python tools/serial_tap.py COMxx --send "HOME" --wait 8`
3. Interfaz: `python pc/interfaz/main.py --host IP_DE_LA_PC`
4. Marcar **Brazo real** y lanzar PALETIZAR o APILAR.

Sin placas: `python pc/interfaz/main.py --sim --sim-energizado`

El detalle de cada paso, la calibración y la solución de problemas están en la **guía de comandos** (`docs/`).

---

## Protocolo (resumen)

Todo viaja como líneas de texto `$CMD,campo,…*CS`, donde `CS` es el XOR de los caracteres entre `$` y `*`.

| PC → STM32 | | STM32 → PC | |
|---|---|---|---|
| `$PICK` | datos de una casilla (color, ultrasonido, poses) | `$ACK,SEQ` | orden recibida |
| `$STEP` | orden de un cubo (color y destino) | `$EVT,SEQ,FASE,…` | BUSCAR, AGARRAR, LLEVAR, SOLTAR |
| `$RETRY` | continuar tras una espera | `$EVT,SEQ,LEIDO,k,C` | color leído en la casilla k |
| `$STOP` | congelar sin soltar el cubo | `$EVT,SEQ,DONE,k` | cubo colocado |
| `$MAN` | modo manual (pose, vacío, HOME) | `$EVT,SEQ,WAIT,…` | necesita al operario |
| `$SIM` | brazo real/simulado, ultrasonido sí/no | `$EVT,SEQ,ERR,…` | orden rechazada (FMT, RANGO, OCUPADO, NOHOME) |
| | | `$STAT` | latido cada 1 s: estado, último SEQ, vacío |

**Robustez:** checksum en cada línea, confirmación con reintento sin duplicar (mismo SEQ), un paso a la vez,
latido de 1 s, aviso de desconexión de la ESP32 (testamento MQTT) y validación de cada orden en la STM32.
La explicación completa está en `docs/comunicacion_iris_pick.pdf`.

---

## Conexiones (PCB)

| Señal | Pin STM32 | Nota |
|---|---|---|
| J1 base · J2 hombro · J3 codo | PA7 · PB0 · PB1 (TIM3) | Riel de 6 V |
| J4 pitch · J5 rotación | PA6 (TIM3) · PA8 (TIM1) | Riel de 5 V (puente JP1) |
| Bomba · válvula | PB6 · PB7 | Módulos en J_BOMBA y J_VALV |
| TCS34725 (I2C1) | SCL PB8 · SDA PB9 | |
| HC-SR04 | TRIG PB12 · ECHO PB13 | ECHO con divisor 1 k / 2 k |
| Consola (USART1) | TX PA9 · RX PA10 | Conector J_DBG |
| ESP32 (USART2) | PA2 → GPIO18 · PA3 ← GPIO17 | 115200 8N1 |

**Convenciones:** ángulos 0–180° en los 5 ejes (0° = 500 µs, 180° = 2500 µs); HOME = 90/90/0/90/90 (vertical);
J3 hasta 130°, J4 hasta 175°. PALETIZAR coloca en el orden celda 2, 1, 3, 4.

---

Fuente de la página del celular: VT323 (SIL Open Font License, `pc/movil/OFL_VT323.txt`).
