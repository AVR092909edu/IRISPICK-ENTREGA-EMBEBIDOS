/*
  puente_s3.ino — Iris Pick · Capa 2 · Puente transparente MQTT <-> UART (tarea T1.2.1)
  ------------------------------------------------------------------------------------
  Placa: ESP32S3 Dev Module (ESP32-S3 N16R8). Núcleo esp32 de Espressif 3.x. Librería PubSubClient.

  QUÉ HACE (y nada más: no interpreta el protocolo)
    brazo/cmd  (MQTT)  -> copia la línea al UART agregando '\n'          (monitor: ">> línea")
    UART hasta '\n'    -> publica la línea en brazo/evento sin '\r\n'    (monitor: "<< línea")
    brazo/conexion     -> "online" al conectar / "offline" (testamento LWT), ambos retenidos

  PINES
    UART1:  TX = GPIO17  -> RX de la STM32 (PA3, USART2)
            RX = GPIO18  <- TX de la STM32 (PA2, USART2)
            115200 8N1, 3,3 V, GND común con la STM32
    Monitor serie: puerto "COM" de la placa (chip CH343, COM17), 115200.

  CONFIGURACIÓN
    SSID, clave e IP del broker van en secretos.h (NO se sube a git).
    Copia secretos_ejemplo.h como secretos.h y llena tus datos.

  PRUEBA B1.2 (sin STM32): un cable de GPIO17 a GPIO18 (lazo). Lo que se publica en brazo/cmd
  vuelve igual por brazo/evento.  Automática:  python tools/prueba_b1_2.py --host IP_DE_LA_PC

  LED RGB integrado (PIN_LED_RGB, GPIO48 por defecto):  rojo = sin Wi-Fi · azul = Wi-Fi sin MQTT · verde = todo bien
                               destello blanco = pasó una línea
  En el monitor serie se puede escribir una línea y Enter: se envía al UART como si viniera de MQTT
  (útil para probar sin broker).
*/
#include <WiFi.h>
#include <PubSubClient.h>

#if __has_include("secretos.h")
#include "secretos.h"
#else
#error "Falta secretos.h: copia secretos_ejemplo.h como secretos.h (misma carpeta) y llena SSID, clave e IP del broker."
#endif

// ----------------------------- configuración fija -----------------------------
const uint16_t MQTT_PORT      = 1883;
const char*    MQTT_ID        = "iris-puente-s3";
const char*    T_CMD          = "brazo/cmd";
const char*    T_EVENTO       = "brazo/evento";
const char*    T_CONEXION     = "brazo/conexion";
const int      PIN_UART_RX    = 18;
const int      PIN_UART_TX    = 17;
const uint32_t BAUD_UART      = 115200;
const size_t   MAX_LINEA      = 300;      // líneas más largas se descartan (con aviso)
const uint16_t KEEPALIVE_S    = 10;       // el broker declara "offline" ~15 s después de perderla
const uint32_t REINTENTO_MS   = 3000;     // espera entre intentos de conexión MQTT
const uint32_t ESTADO_MS      = 10000;    // cada cuánto se imprime el estado
#define USAR_LED_RGB 1                    // 0 si tu placa no tiene LED RGB
const uint8_t  PIN_LED_RGB    = 48;       // 48 en casi todas las ESP32-S3; 38 en DevKitC-1 v1.1 (ver prueba_led_s3)

WiFiClient   red;
PubSubClient mqtt(red);
HardwareSerial& STM = Serial1;

String   lineaUart, lineaUsb;
uint32_t bajadas = 0, subidas = 0, descartadas = 0, bytesBasura = 0;
uint32_t tReintento = 0, tEstado = 0, tDestello = 0;
bool     wifiAnterior = false;

// ----------------------------- LED de estado -----------------------------
void led(uint8_t r, uint8_t g, uint8_t b) {
#if USAR_LED_RGB
  static uint32_t ultimo = 0xFFFFFFFF;            // solo se escribe si el color cambia
  uint32_t actual = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  if (actual == ultimo) return;
  ultimo = actual;
  // Pin explícito: antes se usaba RGB_BUILTIN dentro de un #if, y si el núcleo no lo definía
  // el LED quedaba desactivado sin ningún aviso (B1.2, 4 nov 2026).
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(PIN_LED_RGB, r, g, b);
  #else
  neopixelWrite(PIN_LED_RGB, r, g, b);
  #endif
#endif
}

void actualizarLed() {
  if (millis() - tDestello < 60) { led(40, 40, 40); return; }   // destello blanco
  if (WiFi.status() != WL_CONNECTED) led(30, 0, 0);
  else if (!mqtt.connected())        led(0, 0, 30);
  else                               led(0, 25, 0);
}

// ----------------------------- MQTT -> UART -----------------------------
void alRecibir(char* topic, byte* payload, unsigned int len) {
  if (strcmp(topic, T_CMD) != 0) return;
  String linea;
  linea.reserve(len);
  for (unsigned int i = 0; i < len; i++) {
    char c = (char)payload[i];
    if (c != '\r' && c != '\n') linea += c;      // se limpia cualquier fin de línea que venga
  }
  if (linea.length() == 0) return;
  STM.print(linea);
  STM.print('\n');                               // la STM32 arma líneas hasta '\n'
  bajadas++;
  tDestello = millis();
  Serial.print(">> ");
  Serial.println(linea);
}

// ----------------------------- UART -> MQTT -----------------------------
void publicarLinea(const String& linea) {
  if (linea.length() == 0) return;
  if (!mqtt.connected()) {
    descartadas++;
    Serial.print("!! sin MQTT, línea descartada: ");
    Serial.println(linea);
    return;
  }
  if (mqtt.publish(T_EVENTO, linea.c_str())) {
    subidas++;
    tDestello = millis();
    Serial.print("<< ");
    Serial.println(linea);
  } else {
    descartadas++;
    Serial.print("!! no se pudo publicar (¿búfer?): ");
    Serial.println(linea);
  }
}

void leerUart() {
  while (STM.available()) {
    uint8_t c = (uint8_t)STM.read();
    if (c == '\n') {
      publicarLinea(lineaUart);
      lineaUart = "";
    } else if (c == '\r') {
      // fin de línea \r\n: se ignora sin contarlo como basura
    } else if (c < 0x20 || c > 0x7E) {
      bytesBasura++;                     // fuera de ASCII imprimible (0x20-0x7E): se descarta
    } else {
      if (lineaUart.length() < MAX_LINEA) {
        lineaUart += (char)c;
      } else {
        descartadas++;
        Serial.println("!! línea del UART demasiado larga: descartada");
        lineaUart = "";
      }
    }
  }
}

// Lo escrito en el monitor serie se manda al UART (prueba sin broker)
void leerMonitor() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      lineaUsb.trim();
      if (lineaUsb.length() > 0) {
        STM.print(lineaUsb);
        STM.print('\n');
        Serial.print("(monitor) >> ");
        Serial.println(lineaUsb);
      }
      lineaUsb = "";
    } else if (c != '\r' && lineaUsb.length() < MAX_LINEA) {
      lineaUsb += c;
    }
  }
}

// ----------------------------- conexiones (sin bloquear) -----------------------------
void revisarWifi() {
  bool ok = WiFi.status() == WL_CONNECTED;
  if (ok && !wifiAnterior) {
    Serial.printf("[wifi] conectado a '%s'  IP ESP32 = %s  puerta de enlace = %s  RSSI = %d dBm\n",
                  WIFI_SSID, WiFi.localIP().toString().c_str(),
                  WiFi.gatewayIP().toString().c_str(), WiFi.RSSI());
  } else if (!ok && wifiAnterior) {
    Serial.println("[wifi] se perdió la conexión (reconecta solo)");
  }
  wifiAnterior = ok;
}

void revisarMqtt() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (mqtt.connected()) { mqtt.loop(); return; }
  if (millis() - tReintento < REINTENTO_MS) return;
  tReintento = millis();
  Serial.printf("[mqtt] conectando a %s:%u ... ", MQTT_HOST, MQTT_PORT);
  // connect(id, usuario, clave, willTopic, willQos, willRetain, willMessage)
  if (mqtt.connect(MQTT_ID, nullptr, nullptr, T_CONEXION, 1, true, "offline")) {
    mqtt.publish(T_CONEXION, "online", true);
    mqtt.subscribe(T_CMD, 1);
    Serial.println("OK (online publicado, suscrito a brazo/cmd)");
  } else {
    // -2: no llega al broker (IP, firewall, broker apagado) · 5: broker rechaza (allow_anonymous)
    Serial.printf("falló, estado=%d (reintento en %lu s)\n", mqtt.state(), REINTENTO_MS / 1000);
  }
}

void imprimirEstado() {
  if (millis() - tEstado < ESTADO_MS) return;
  tEstado = millis();
  Serial.printf("[estado] wifi=%s mqtt=%s bajadas=%lu subidas=%lu descartadas=%lu basura=%lu\n",
                WiFi.status() == WL_CONNECTED ? "OK" : "NO",
                mqtt.connected() ? "OK" : "NO", bajadas, subidas, descartadas, bytesBasura);
}

// ----------------------------- setup / loop -----------------------------
void setup() {
  Serial.begin(115200);
  STM.setRxBufferSize(1024);         // margen para ráfagas desde la STM32
  STM.begin(BAUD_UART, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  delay(300);
  Serial.println();
  Serial.println("=== Iris Pick · puente_s3 (MQTT <-> UART) ===");
  Serial.printf("UART1 TX=GPIO%d RX=GPIO%d %lu baudios · broker %s:%u\n",
                PIN_UART_TX, PIN_UART_RX, BAUD_UART, MQTT_HOST, MQTT_PORT);
#if USAR_LED_RGB
  Serial.printf("LED RGB en GPIO%d (prueba: rojo, verde, azul)\n", PIN_LED_RGB);
  led(60, 0, 0); delay(250); led(0, 60, 0); delay(250); led(0, 0, 60); delay(250); led(0, 0, 0);
#else
  Serial.println("LED RGB desactivado (USAR_LED_RGB = 0)");
#endif
  WiFi.setHostname("iris-puente");   // así aparece en la lista de dispositivos del hotspot
  WiFi.mode(WIFI_STA);
  Serial.printf("MAC %s\n", WiFi.macAddress().c_str());
  WiFi.setSleep(false);              // menos latencia en el ACK
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[wifi] conectando a '%s' ...\n", WIFI_SSID);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(alRecibir);
  mqtt.setBufferSize(512);           // por defecto 256: las líneas $PICK/$STEP + topic no cabrían
  mqtt.setKeepAlive(KEEPALIVE_S);
  mqtt.setSocketTimeout(2);
  lineaUart.reserve(MAX_LINEA);
  // Al iniciar UART1 puede entrar un byte basura por GPIO18; sin esto quedaría pegado
  // al inicio de la primera línea (visto en B1.2: '?$HOME*0F', 3 nov 2026). Se descarta lo recibido hasta aquí.
  while (STM.available()) STM.read();
}

void loop() {
  revisarWifi();
  revisarMqtt();
  leerUart();
  leerMonitor();
  imprimirEstado();
  actualizarLed();
}
