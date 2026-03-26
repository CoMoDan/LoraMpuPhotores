/*
 * LIBRERÍAS NECESARIAS
 */
#include <RadioLib.h>
#include <Adafruit_MPU6050.h> // Proporciona las funciones para hablar con el MPU6050.
#include <Adafruit_Sensor.h>   // Define la estructura de los datos (aceleración, presión, etc).
#include <Wire.h>              // Gestiona el protocolo I2C (pines SDA y SCL).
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

//VAriables globales Lora
      int rssi = 0;
      float snr = 0;

//Constantes
const int PAUSA = 500;
const int NUM_BOTONES = 2;
// --- CONCEPTO CLAVE: EL HANDLE (MANEJADOR) ---
TaskHandle_t SensorTaskHandle[NUM_BOTONES] = {NULL, NULL};

bool taskSuspended[NUM_BOTONES] =  {false, false};
//Botones
const int buttonPin[NUM_BOTONES] = {6,7};

int photoR = 0;

////MQtt
  String payload;
// ==========================================
// 2. IDENTIDAD (EL "PROTOCOLO")
// ==========================================
byte dir_local   = 0xC1; // MI NOMBRE (Hexadecimal)
byte dir_destino = 0xD1; // A QUIÉN LE HABLO

byte id_msjLoRa  = 0;    // Número de ticket (para saber si perdí alguno)
String paqueteEnv = "";  // El contenido real (Payload)

// El módulo LoRa SX1262 tiene conexiones internas específicas en esta placa.
// NSS: 8, DIO1: 14, RST: 12, BUSY: 13
SX1262 radio = new Module(8, 14, 12, 13);

// =======================
// CREAR BUS I2C PARA MPU
// =======================
TwoWire I2C_MPU = TwoWire(1);

//Acelerometro
Adafruit_MPU6050 mpu;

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

/*
 * VARIABLES DE COMPENSACIÓN (OFFSETS)
 * La normalización consiste en restar estos errores a la lectura "cruda".
 * Ejemplo: Si el sensor dice que hay 1° de giro por segundo pero está quieto, 
 * nuestro offset es 1. Al restar 1 - 1, normalizamos el dato a 0.
 */
float accX_off = 0, accY_off = 0, accZ_off = 0;
float gyrX_off = 0, gyrY_off = 0, gyrZ_off = 0;
float ax, ay, az, gx, gy, gz, temperatura;

//Variable Uuid rfid
String uidStr = "";

void calibrarMPU(int muestras);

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

  // -------- MPU (I2C separado) --------
  I2C_MPU.begin(41, 42);

  if (!mpu.begin(0x68, &I2C_MPU, 0)) {
    Serial.println("MPU6050 NO detectado");

    factory_display.clear();
    factory_display.drawString(0, 0, "ERROR MPU6050");
    factory_display.display();

    while (true);
  }

  Serial.println("MPU6050 OK");

    /*
   * CONFIGURACIÓN DE RANGOS:
   * Imagina que una regla mide hasta 30cm. Aquí configuramos el "largo de la regla".
   */
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G); // Rango de aceleración hasta 8 veces la gravedad.
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);      // Rango de giro hasta 500 grados por segundo.
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);   // Filtro para eliminar vibraciones eléctricas/ruido.

  // Realizamos la calibración con el sensor totalmente inmóvil
  calibrarMPU(300); 
  
  Serial.println("--- Sistema Listo: Iniciando Monitoreo ---");

  ////////TAREAS/////////////////////

  // 2. Tarea Sensor -> Core 1
  // Usamos el Core 1 porque es donde corre normalmente el código de usuario.
  xTaskCreatePinnedToCore(
    TaskAccelerometer,       // Función
    "Accelerometer Task",       // Nombre
    4096,             // Memoria RAM
    NULL,             // Parámetros
    1,                // Prioridad
    &SensorTaskHandle[0], // <--- ¡CRÍTICO! Pasamos la dirección (&) para guardar el "Control Remoto"
    1                 // <--- ID DEL NÚCLEO: 1
  );
  xTaskCreatePinnedToCore(
    TaskPhotoresistor,       // Función
    "Photoresistor Task",       // Nombre
    4096,             // Memoria RAM
    NULL,             // Parámetros
    1,                // Prioridad
    &SensorTaskHandle[1], // <--- ¡CRÍTICO! Pasamos la dirección (&) para guardar el "Control Remoto"
    1                 // <--- ID DEL NÚCLEO: 1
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

  xTaskCreatePinnedToCore(
    TaskLora,    // Función a ejecutar
    "Lora Task", // Nombre (para depuración)
    4096,        // Memoria RAM asignada (Stack). Lora consume mucho, así que 4096 es seguro.
    NULL,        // Parámetros
    0,           // Prioridad (1 = normal)
    NULL,        // NO guardamos el Handle, porque no planeamos pausar el Lora.
    0            // <--- ID DEL NÚCLEO: 0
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
    if (pantalla > 2) pantalla = 0; // 4 pantallas (0-3)
  }

  lastBtnState = btnState;

  //Armado json
  StaticJsonDocument<200> doc;

  doc["a"] = "X:" + String(ax,1) + " Y:" + String(ay,1) + " Z:" + String(az,1);
  doc["g"] = "X:" + String(gx,1) + " Y:" + String(gy,1) + " Z:" + String(gz,1);
  doc["t"] = String(temperatura,1) + " C";
  doc["l"] = String(photoR);

  serializeJson(doc, payload);

  StaticJsonDocument<200> docLeido;
  DeserializationError error = deserializeJson(docLeido, payload);

  // --- SWITCH DE PANTALLAS ---
  switch (pantalla) {

    // =========================
    case 0: {
      String datosSensores[4][2] = {
        {"ACC:", String(docLeido["a"].as<const char*>())},
        {"GYR:", String(docLeido["g"].as<const char*>())},
        {"Temp:", String(docLeido["t"].as<const char*>())},
        {"Luz:", String(docLeido["l"].as<const char*>())}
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

    // ========================
  }
}

/*
 * FUNCIÓN DE CALIBRACIÓN:
 * Toma múltiples muestras del sensor en reposo para identificar el "ruido" o error.
 */
void calibrarMPU(int muestras) {
  Serial.println("Calibrando... NO MUEVAS EL SENSOR.");
  
  float sAX = 0, sAY = 0, sAZ = 0;
  float sGX = 0, sGY = 0, sGZ = 0;

  for (int i = 0; i < muestras; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    // Acumulamos lecturas para sacar un promedio más adelante
    sAX += a.acceleration.x; sAY += a.acceleration.y; sAZ += a.acceleration.z;
    sGX += g.gyro.x; sGY += g.gyro.y; sGZ += g.gyro.z;
    
    //Barrita para que se vea chido
    factory_display.clear();
    int progress = (muestras / 300) % 100;
    factory_display.drawProgressBar(0, 40, 120, 10, progress);
    factory_display.drawString(50, 20, String(progress) + "%");

    delay(5); // Pequeña espera para obtener datos frescos en cada ciclo
  }

  // Cálculo del promedio (Offset = Suma total / número de lecturas)
  accX_off = sAX / muestras;
  accY_off = sAY / muestras;
  // En Z restamos la gravedad teórica (9.81). El resto es el error del sensor.
  accZ_off = (sAZ / muestras) - 9.81; 

  gyrX_off = sGX / muestras;
  gyrY_off = sGY / muestras;
  gyrZ_off = sGZ / muestras;

  Serial.println("Calibración Exitosa. Errores compensados.");
}


// =========================================================================
// TAREA 2: LECTURA DE SENSOR (CORE 1 - El Trabajador)
// =========================================================================
void TaskAccelerometer(void *pvParameters) {
  Serial.print(">> [Core 1] Iniciando Sensor Aceleracion en Núcleo: ");
  Serial.println(xPortGetCoreID());

  for(;;) {
      /* sensors_event_t: Son estructuras de datos que actúan como "fotos" de un instante. */
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    /* * 1. NORMALIZACIÓN DEL ACELERÓMETRO (m/s²)
    * Restamos el error promedio. En Z, el sensor debe marcar 9.81 (Gravedad).
    */
    ax = a.acceleration.x - accX_off;
    ay = a.acceleration.y - accY_off;
    az = a.acceleration.z - accZ_off;
    
    /* * 2. NORMALIZACIÓN DEL GIROSCOPIO (rad/s)
    * El giroscopio mide qué tan rápido gira el sensor sobre su propio eje.
    * Sin moverlo, la lectura normalizada DEBE ser cercana a 0.00.
    */
    gx = g.gyro.x - gyrX_off;
    gy = g.gyro.y - gyrY_off;
    gz = g.gyro.z - gyrZ_off;
    
    /* * 3. LECTURA DE TEMPERATURA (°C)
    * El sensor tiene un termómetro interno para compensar errores por calor.
    */
    temperatura = temp.temperature;
    
    // 3. Descanso
    // IMPORTANTE: Durante estos 2 segundos de espera, el procesador queda LIBRE.
    // Esto permite que otras tareas de prioridad menor (como el Loop) se ejecuten.
    vTaskDelay(PAUSA / portTICK_PERIOD_MS); 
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


void TaskPhotoresistor(void *pvParameters) {
  Serial.print(">> [Core 1] Iniciando Sensor de luz en Núcleo: ");
  Serial.println(xPortGetCoreID());

  for(;;) {
    photoR = analogRead(4);
    // 3. Descanso
    // IMPORTANTE: Durante estos 2 segundos de espera, el procesador queda LIBRE.
    // Esto permite que otras tareas de prioridad menor (como el Loop) se ejecuten.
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
    // ROL DE EMISOR (Hablar)
    // -------------------------------------------------------
    // 1. Simulación de lectura de sensor
    sensor_revisa(); 
    paqueteEnv = sensorEstado;
    
    // 2. Empaquetar y enviar la carta
    envia_lora(dir_destino, dir_local, id_msjLoRa, payload);
    
    // 3. Feedback para el humano
    id_msjLoRa++;
    if (serial_msj) {
      Serial.print("--> Enviando Paquete ID: "); Serial.println(id_msjLoRa-1);
    }
    
    // Parpadeo LARGO = He transmitido
    digitalWrite(LED_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(100)); digitalWrite(LED_PIN, LOW);
  }
  
  delay(10); // Pequeño respiro para la CPU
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