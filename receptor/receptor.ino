/*
 * LIBRERÍAS NECESARIAS
 */
#include <RadioLib.h>
#include <WiFi.h>
#include <Adafruit_MPU6050.h> // Proporciona las funciones para hablar con el MPU6050.
#include <Adafruit_Sensor.h>   // Define la estructura de los datos (aceleración, presión, etc).
#include <Wire.h>              // Gestiona el protocolo I2C (pines SDA y SCL).
#include <PubSubClient.h>
#include <ArduinoJson.h>

//Pantalla
#include "HT_SSD1306Wire.h"

// ==========================================
// 1. CONFIGURACIÓN LORA (EL "CAMINO")
// ==========================================
// Imaginemos que esto es sintonizar una estación de radio específica.
// Todos deben tener EXACTAMENTE la misma configuración para escucharse.
#define FREQUENCY     915.0  // MHz (Frecuencia libre en América)
#define BANDWIDTH     125.0  // kHz (Ancho de la carretera)
#define SPREAD_FACTOR 8      // Velocidad de habla (7=Rápido/Corto, 12=Lento/Lejos)
#define CODING_RATE   5      // Protección contra ruido (4/5)

//Bateria
#define BATTERY_PIN 1   // GPIO1 (ADC)

//Boton para pantallas
#define BTN_PIN 20

//led Intregrado
#define LED_PIN  35 

int pantalla = 0;
bool lastBtnState = HIGH;


//Constantes
const int PAUSA = 500;
const int NUM_BOTONES = 2;


  StaticJsonDocument<200> ultimoDocValido;
// --- CONCEPTO CLAVE: EL HANDLE (MANEJADOR) ---
TaskHandle_t SensorTaskHandle[NUM_BOTONES] = {NULL, NULL};

bool taskSuspended[NUM_BOTONES] =  {false, false};
//Botones
const int buttonPin[NUM_BOTONES] = {6,7};

//fotoreceptor
int photoR = 0;

//VAriables globales Lora
      int rssi = 0;
      float snr = 0;

////MQtt

WiFiClient espClient;
PubSubClient client(espClient);
const char* brokerMQTT = "broker.hivemq.com";
const char* topicMQTT = "topic/danuaeh26";
  String payload;
// ==========================================
// 2. IDENTIDAD (EL "PROTOCOLO")
// ==========================================
byte dir_local   = 0xD1; // MI NOMBRE (Hexadecimal)
byte dir_destino = 0xC1; // A QUIÉN LE HABLO

byte id_msjLoRa  = 0;    // Número de ticket (para saber si perdí alguno)
String paqueteEnv = "";  // El contenido real (Payload)

// El módulo LoRa SX1262 tiene conexiones internas específicas en esta placa.
// NSS: 8, DIO1: 14, RST: 12, BUSY: 13
SX1262 radio = new Module(8, 14, 12, 13);

// =======================
// CREAR BUS I2C PARA MPU
// =======================
TwoWire I2C_MPU = TwoWire(1);

// Pantalla
SSD1306Wire  factory_display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED); // addr , freq , i2c group , resolution , rst

// ==========================================
// 3. VARIABLES DE GESTIÓN (BUFFER)
// ==========================================
// El SX1262 requiere que preparemos el paquete en un array antes de enviarlo.
byte bufferPaquete[256]; // Nuestra "caja" de envío

// Variables para "desempaquetar" lo que recibimos
byte dir_envio     = 0; // ¿Para quién dice la carta que es?
byte dir_remite    = 0; // ¿Quién la firmó?
String paqueteRcb  = "";
byte paqRcb_ID     = 0;
byte paqRcb_Estado = 0; // Semáforo: 1=Aceptado, 2=Corrupto, 3=No es para mí

// Bandera de interrupción (El "Timbre" de la puerta)
volatile bool paqueteRecibidoFlag = false;

// ==========================================
// 4. TEMPORIZACIÓN (EVITAR CAOS)
// ==========================================
boolean serial_msj = true;
String sensorEstado = "ON"; 

long tiempo_antes     = 0;
long tiempo_intervalo = 6000; // Enviar cada 6 segundos
// Añadimos un tiempo aleatorio extra (Random) para que si dos placas
// encienden a la vez, no hablen "al mismo tiempo" eternamente.
long tiempo_espera = tiempo_intervalo + random(3000);

// Esta función se ejecuta AUTOMÁTICAMENTE cuando llega un mensaje
// Es como si alguien tocara el timbre de tu casa.
#if defined(ESP8266) || defined(ESP32)
  ICACHE_RAM_ATTR
#endif
void setFlag(void) {
  paqueteRecibidoFlag = true; // ¡Alguien tocó el timbre!
}

// --- DATOS DE CONEXIÓN ---
const char* ssid = "Totalplay-B5A8";        
const char* password = "B5A8DF86EmzPSVXy";  

void setup() {
  Serial.begin(115200);

  Serial.println("Entra al Setup");
  // Intentamos iniciar el sensor en la dirección I2C por defecto (0x68)

  // boton pantallas
  pinMode(BTN_PIN, INPUT);
  /// botones para suspender tasks
  for(int i = 0; i<NUM_BOTONES; i++){
    pinMode(buttonPin[i], INPUT_PULLUP);
  }
  //PANTALLA//////////////////////
	VextON( );
	delay(100);
	factory_display.init();
	factory_display.clear();
	factory_display.display();


  ////////TAREAS/////////////////////7
    // 1. Tarea WiFi -> Core 0
  // Usamos el Core 0 porque generalmente maneja las cosas de fondo del sistema.
  xTaskCreatePinnedToCore(
    TaskWiFi,    // Función a ejecutar
    "WiFi Task", // Nombre (para depuración)
    4096,        // Memoria RAM asignada (Stack). WiFi consume mucho, así que 4096 es seguro.
    NULL,        // Parámetros
    0,           // Prioridad (1 = normal)
    NULL,        // NO guardamos el Handle, porque no planeamos pausar el WiFi.
    0            // <--- ID DEL NÚCLEO: 0
  );

  xTaskCreatePinnedToCore(
    TaskLora,    // Función a ejecutar
    "Lora Task", // Nombre (para depuración)
    4096,        // Memoria RAM asignada (Stack). Lora consume mucho, así que 4096 es seguro.
    NULL,        // Parámetros
    0,           // Prioridad (1 = normal)
    NULL,        // NO guardamos el Handle, porque no planeamos pausar el Lora.
    0            // <--- ID DEL NÚCLEO: 0
  );


  xTaskCreatePinnedToCore(
    TaskSupendTasks,       // Función
    "SupendTasks Task",       // Nombre
    4096,             // Memoria RAM
    NULL,             // Parámetros
    1,                // Prioridad
    NULL, // <--- ¡CRÍTICO! Pasamos la dirección (&) para guardar el "Control Remoto"
    1                 // <--- ID DEL NÚCLEO: 1
  );


  // --- PASO 2: RADIO LORA ---
  // Asignamos los pines SPI manualmente para el ESP32-S3
  SPI.begin(9, 11, 10, 8); // SCK, MISO, MOSI, SS

  Serial.print(F("[SX1262] Iniciando... "));
  int state = radio.begin(FREQUENCY, BANDWIDTH, SPREAD_FACTOR, CODING_RATE);
  
  if (state == RADIOLIB_ERR_NONE) {
    Serial.println(F("Exito!"));
    factory_display.drawString(0, 20, "Radio OK. Esperando...");
  } else {
    Serial.print(F("Fallo, codigo "));
    Serial.println(state);
    factory_display.drawString(0, 20, "FALLO DE RADIO");
    factory_display.display();
    //while (true); // Si falla la radio, nos detenemos aquí.
  }
  factory_display.display();

  // Configurar la interrupción: "Avísame en el pin DIO1 cuando llegue algo"
  radio.setDio1Action(setFlag);

  // MODO ESCUCHA ACTIVO: Dejamos la radio con la oreja puesta.
  radio.startReceive(); 
}

void loop() {
  //Serial.println("Entra al Loop");

  // --- IMPRESIÓN DE DATOS FORMATEADA ---
  // --- Lectura botón (con flanco) ---
  bool btnState = digitalRead(BTN_PIN);

  if (lastBtnState == HIGH && btnState == LOW) {
    pantalla++;
    if (pantalla > 3) pantalla = 0; // 4 pantallas (0-3)
  }

  lastBtnState = btnState;

  StaticJsonDocument<200> docLeido;
  DeserializationError error = deserializeJson(docLeido, payload);
  
  // 1. Validar payload
  if (payload.length() == 0) {
    //Serial.println("Payload vacío");
  }
  // 2. Validar JSON
  else if (error) {
    //Serial.print("Error JSON: ");
    //Serial.println(error.c_str());
  }
  else{
    ultimoDocValido = docLeido;
  }
  
  // --- SWITCH DE PANTALLAS ---
  switch (pantalla) {

    // =========================
    case 0: {
      // 4. Usar valores seguros (evita null)
      String datosSensores[4][2] = {
        {"ACC:", ultimoDocValido["a"] | "N/A"},
        {"GYR:", ultimoDocValido["g"] | "N/A"},
        {"Temp:", ultimoDocValido["t"] | "N/A"},
        {"Luz:", ultimoDocValido["l"] | "N/A"}
      };

      impresion(datosSensores, 4);
      break;
    }

    // =========================
    case 1: {
      float voltage = getBatteryVoltage();
      int percent = getBatteryPercentage(voltage);

      String datosBateria[2][2] = {
        {"Voltaje:", String(voltage, 2) + " V"},
        {"Bateria:", String(percent) + "%"}
      };

      impresion(datosBateria, 2);
      break;
    }

    // =========================
    case 2: {

      String datosLora[4][2] = {
        {"Dir Local:", "0x" + String(dir_local, HEX)},
        {"Dir Dest:", "0x" + String(dir_destino, HEX)},
        {"RSSI:" + String(rssi), "SNR:" + String(snr)},
        {"LoRa:", "OK"}
      };

      impresion(datosLora, 4);
      break;
    }

    // =========================
    case 3: {
      String datosWifi[4][2] = {
        {"SSID:", ssid},
        {"IP:", WiFi.localIP().toString()},
        {"Broker:", brokerMQTT},
        {"Topic:", topicMQTT}
      };

      impresion(datosWifi, 4);
      break;
    }
  }
}

// =========================================================================
// TAREA 1: GESTIÓN DE WIFI (CORE 0 - El Comunicador)
// Esta tarea vive en su propio mundo (Núcleo 0). Si el WiFi se cae o tarda,
// NO afecta a la lectura del sensor ni al botón.
// =========================================================================
void TaskWiFi(void *pvParameters) {
  // Diagnóstico: Confirmamos que estamos en el Núcleo 0
  Serial.print(">> [Core 0] Iniciando WiFi en Núcleo: ");
  Serial.println(xPortGetCoreID());

  WiFi.begin(ssid, password);

  // Bucle de espera de conexión inicial
  while (WiFi.status() != WL_CONNECTED) {
    vTaskDelay(500 / portTICK_PERIOD_MS); // Espera no bloqueante
    Serial.print(".");
  }

  Serial.println("\n>> [Core 0] ¡WiFi Conectado!");
  Serial.print(">> [Core 0] Dirección IP: ");
  Serial.println(WiFi.localIP());


  client.setServer(brokerMQTT, 1883);
  // --- BUCLE INFINITO DE LA TAREA ---
  // Una tarea en RTOS nunca debe terminar (void). Debe vivir para siempre.
  for(;;) {

    if (WiFi.status() == WL_CONNECTED) {

      if (!client.connected()) {
        reconnectMQTT();
      }

      client.loop();

      if (payload.length() > 0) {
        Serial.println(payload);
        client.publish(topicMQTT, payload.c_str());
        //payload = ""; //IMPORTANTE
      }

    } else {
      Serial.println("WiFi desconectado...");
      WiFi.reconnect();
    }

    vTaskDelay(5000 / portTICK_PERIOD_MS);
  }
}

void TaskSupendTasks(void *pvParameters) {
  Serial.print(">> [Core 1] Iniciando task para suspende task: ");
  Serial.println(xPortGetCoreID());

  static bool lastState[NUM_BOTONES] = {HIGH, HIGH};

  for(;;) {

    for(int i=0; i<NUM_BOTONES; i++) {

      bool current = digitalRead(buttonPin[i]);

      if (lastState[i] == HIGH && current == LOW) {
        
        if (!taskSuspended[i]) {
          Serial.printf("\n--- BOTÓN[%d]: DETENIENDO ---\n", i);
          vTaskSuspend(SensorTaskHandle[i]);
          taskSuspended[i] = true;
        } else {
          Serial.printf("\n--- BOTÓN[%d]: REANUDANDO ---\n", i);
          vTaskResume(SensorTaskHandle[i]);
          taskSuspended[i] = false;
        }
      }

      lastState[i] = current;
    }

    vTaskDelay(PAUSA / portTICK_PERIOD_MS);
  }
}


void TaskLora(void *pvParameters) {
  Serial.print(">> [Core 1] Iniciando task para comunicacion Lora: ");
  Serial.println(xPortGetCoreID());

  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t intervalo = pdMS_TO_TICKS(5000); // 5 segundos base
  
  for(;;) {

 
    // -------------------------------------------------------
    // ROL DE RECEPTOR (Escuchar)
    // -------------------------------------------------------
    if (paqueteRecibidoFlag) {
      // Si entramos aquí, es porque sonó el timbre (interrupción)
      paqueteRecibidoFlag = false; // Bajamos la bandera

      // Descargamos los datos del chip al buffer
      int state = radio.readData(bufferPaquete, radio.getPacketLength());

      if (state == RADIOLIB_ERR_NONE) {
        // Analizamos el contenido (Desencapsulamiento)
        recibe_lora(radio.getPacketLength());

        // Solo mostramos si el mensaje es válido y PARA NOSOTROS
        if (serial_msj && paqRcb_Estado == 1) {
          //Serial.print("Recibido de 0x"); Serial.print(dir_remite, HEX);
          //Serial.print(": "); Serial.println(paqueteRcb);
          payload = paqueteRcb;
          // Mostrar métricas de calidad de señal
          // RSSI: Fuerza de señal (cerca de -40 es fuerte, -120 es límite)
          //Serial.print("RSSI: "); Serial.println(radio.getRSSI());
            
          if (state == RADIOLIB_ERR_NONE) {
            rssi = radio.getRSSI();
            snr = radio.getSNR();
          }

        }
        
        // Parpadeo CORTO = He recibido
        digitalWrite(LED_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(50)); digitalWrite(LED_PIN, LOW);
      }

      // CRÍTICO: Después de recibir, la radio se duerme. 
      // Hay que decirle explícitamente "Vuelve a escuchar".
      radio.startReceive();
    }
  }
  
  delay(10); // Pequeño respiro para la CPU
}

/****************MQTT*******************/
void reconnectMQTT() {
  while (!client.connected()) {
    Serial.print("Intentando MQTT...");

    if (client.connect(("ESP32-" + String(random(1000))).c_str())) {
      Serial.println("conectado");
    } else {
      Serial.print("Error, rc=");
      Serial.print(client.state());
      Serial.println(" reintentando en 2s");
      vTaskDelay(2000 / portTICK_PERIOD_MS);
    }
  }
}

/****************Bateria*******************/

float getBatteryVoltage() {
  uint16_t raw = analogRead(BATTERY_PIN);
  
  // Conversión ADC (12 bits → 0-4095, referencia 3.3V)
  float voltage = ((float)raw / 4095.0) * 3.3;

  // Ajuste por divisor de voltaje (factor típico 2)
  voltage = voltage * 2;

  return voltage;
}

int getBatteryPercentage(float voltage) {
  int percentage = (voltage - 3.3) / (4.2 - 3.3) * 100;

  if (percentage > 100) percentage = 100;
  if (percentage < 0) percentage = 0;

  return percentage;
}

/****************Vext Pantalla*******************/
void VextON(void)
{
  pinMode(Vext,OUTPUT);
  digitalWrite(Vext, LOW);
}

void VextOFF(void) //Vext default OFF
{
  pinMode(Vext,OUTPUT);
  digitalWrite(Vext, HIGH);
}

/****************Impresion Pantalla*******************/
void impresion(String datos[][2], int numRegistros) {
  
  factory_display.clear();

  factory_display.setFont(ArialMT_Plain_10);
  factory_display.setTextAlignment(TEXT_ALIGN_CENTER);
  factory_display.drawString(64, 0, "Proyecto Ruta Segura");

  for (int i = 0; i < numRegistros; i++) {
    
    int y = 15 + (10 * i);  // margen para el título

    factory_display.setTextAlignment(TEXT_ALIGN_LEFT);
    factory_display.drawString(0, y, datos[i][0]);

    factory_display.setTextAlignment(TEXT_ALIGN_RIGHT);
    factory_display.drawString(128, y, datos[i][1]);
  }

  factory_display.display();
}

/********************************************************************************************/
/***************************************LORA*************************************************/
/********************************************************************************************/

/*
 * ---------------------------------------------------------------------------
 * FUNCIÓN: envia_lora (El Cartero)
 * EXPLICACIÓN: Construye el paquete byte a byte.
 * Estructura del Sobre: [DESTINO][REMITENTE][ID][LARGO][CONTENIDO...]
 * ---------------------------------------------------------------------------
 */
void envia_lora(byte destino, byte remite, byte paqueteID, String paquete) {
  
  int i = 0;
  // 1. ESCRIBIMOS LA CABECERA (METADATOS)
  bufferPaquete[i++] = destino;        // Byte 0: ¿Para quién es?
  bufferPaquete[i++] = remite;         // Byte 1: ¿Quién soy yo?
  bufferPaquete[i++] = paqueteID;      // Byte 2: Folio del mensaje
  bufferPaquete[i++] = (byte)paquete.length(); // Byte 3: ¿Qué tan largo es el texto?
  
  // 2. ESCRIBIMOS EL CONTENIDO (PAYLOAD)
  for (int j = 0; j < paquete.length(); j++) {
    bufferPaquete[i++] = paquete.charAt(j);
  }
  
  // 3. ENVIAR AL AIRE
  // radio.transmit envía todo el buffer. La función bloquea hasta terminar.
  int state = radio.transmit(bufferPaquete, i);

  if (state != RADIOLIB_ERR_NONE) {
     Serial.println(F("Error transmitiendo (Radio ocupada o fallo)"));
  }

  // IMPORTANTE: Al terminar de hablar, volvemos a escuchar.
  radio.startReceive();
}

/*
 * ---------------------------------------------------------------------------
 * FUNCIÓN: recibe_lora (El Filtro)
 * EXPLICACIÓN: Lee lo que llegó y decide si nos sirve.
 * ---------------------------------------------------------------------------
 */
void recibe_lora(int tamano) {
  if (tamano == 0) return; 
  
  paqueteRcb = ""; 
  int idx = 0;

  // 1. LEER CABECERA
  dir_envio  = bufferPaquete[idx++]; 
  dir_remite = bufferPaquete[idx++]; 
  paqRcb_ID  = bufferPaquete[idx++]; 
  byte len   = bufferPaquete[idx++]; 
  
  // 2. LEER MENSAJE
  while (idx < tamano) {
    paqueteRcb += (char)bufferPaquete[idx++];
  }
  
  // 3. CONTROL DE CALIDAD (Integridad)
  // ¿La longitud que dice la cabecera coincide con lo que leí?
  if (len != paqueteRcb.length()) { 
    paqRcb_Estado = 2; // Error: Paquete roto o incompleto
    return; 
  }
  
  // 4. FILTRO DE PRIVACIDAD (Direccionamiento)
  // ¿Es para mí (dir_local) O es un mensaje de difusión (0xFF)?
  if (dir_envio != dir_local && dir_envio != 0xFF) { 
    paqRcb_Estado = 3; // Ignorado: Es correo ajeno
    return; 
  }
  
  paqRcb_Estado = 1; // ¡Paquete válido y aceptado!
}

void sensor_revisa() {
  // Simulación simple: Alternar estado
  if (sensorEstado == "ON") {
    sensorEstado = "OFF";
  } else {
    sensorEstado = "ON";
  }
}