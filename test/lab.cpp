/*
 * ============================================================================
 * SERVOSISTEMA DIGITAL - Control de Posición Motor XSpaceV2
 * Basado en el código que funciona - Adaptado para XSpace
 * 
 * IMPORTANTE: Ejecuta primero el script MATLAB:
 *             diseno_servosistema_motor_XSpace.m
 *             Y copia los valores de K1, K2_pos, K2_vel que obtengas
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>

// ========== DEFINICIÓN DE PINES ==========
#define IN1 32
#define IN2 33
#define SLEEP 25
#define CH_A 34
#define CH_B 35

// ========== PARÁMETROS DEL CONTROLADOR ==========
const double T = 0.075;          // Periodo de muestreo [seg]
const double K1 = 0.022248;         // Ganancia del integrador 
const double K2_pos = 0.194631;    // Ganancia de posición 
const double K2_vel = 0.038720;    // Ganancia de velocidad 

// ========== PARÁMETROS DEL ENCODER ==========
const double Resolucion = 1280.0;  // Pulsos por revolución

// ========== VARIABLES GLOBALES DEL ENCODER ==========
volatile double periodo = 10000000;
volatile unsigned long tiempo = 0;
volatile double velang = 0;
volatile double velangfa = 0;
volatile double velangfb = 0;
volatile double velangfc = 0;
volatile double velangf2 = 0;  // Velocidad filtrada
volatile double vel_1 = 0;
volatile double vel_2 = 0;
volatile int numbuffer = 0;
volatile long contador = 0;
volatile double posicion = 0;  // Posición en grados

// ========== VARIABLES DE CONTROL ==========
double tetad = 100;  // Referencia de posición [grados]
double u = 0;        // Voltaje de control [V]

// ========== WIFI Y MQTT ==========
WiFiClient espClient;
PubSubClient client(espClient);

// ========== CALLBACK MQTT ==========
void Mqtt_Callback(char* topicx, byte* Data, unsigned int DataLen) {
  String RecivedData = String((char*)Data, DataLen);
  String Topic = String((char*)topicx);

  if (Topic == "xspaceserver/prueba90") {
    tetad = RecivedData.toDouble();
    Serial.print("Nueva referencia recibida: ");
    Serial.println(tetad);
  }
}

// ========== ISR DEL ENCODER ==========
void IRAM_ATTR ISR_FUN() {
  double velangf;

  // Calcular periodo entre pulsos
  periodo = micros() - tiempo;
  tiempo = micros();

  // Determinar dirección y calcular velocidad
  if (digitalRead(CH_B) == HIGH) {
    velang = 360.0 / (periodo * 0.000001 * Resolucion);
    contador++;
  } else {
    velang = -360.0 / (periodo * 0.000001 * Resolucion);
    contador--;
  }

  // Filtro mediana para la velocidad
  if (((velang < vel_1) && (velang >= vel_2)) ||
      ((velang >= vel_1) && (velang < vel_2))) {
    velangf = velang;
  } else if (((vel_1 < velang) && (vel_1 >= vel_2)) ||
             ((vel_1 >= velang) && (vel_1 < vel_2))) {
    velangf = vel_1;
  } else if (((vel_2 < velang) && (vel_2 >= vel_1)) ||
             ((vel_2 >= velang) && (vel_2 < vel_1))) {
    velangf = vel_2;
  }

  // Actualizar histórico
  vel_2 = vel_1;
  vel_1 = velang;

  // Calcular posición angular
  posicion = 360.0 * contador / Resolucion;

  // Double buffering para la velocidad filtrada
  if (numbuffer == 0) {
    velangfa = velangf;
    numbuffer = 1;
  } else {
    velangfb = velangf;
    numbuffer = 0;
  }
  velangfc = velangf;
}

// ========== FUNCIÓN PARA LEER VELOCIDAD (double buffering) ==========
double velocidad(void) {
  if (numbuffer == 0) {
    return velangfb;
  } else {
    return velangfa;
  }
}

// ========== FUNCIÓN PARA ENVIAR VOLTAJE AL MOTOR ==========
void env_volt(double vmotor) {
  const double vm = 5.0;  // Voltaje máximo del sistema
  uint32_t D;

  // Saturación del voltaje a ±3V
  if (vmotor > 3.0) {
    vmotor = 3.0;
  }
  if (vmotor < -3.0) {
    vmotor = -3.0;
  }

  // Generar PWM según la polaridad
  if (vmotor >= 0) {
    D = (uint32_t)((1.0 - vmotor / vm) * 1024);
    ledcWrite(1, 1024);  // IN1 al 100%
    ledcWrite(2, D);     // IN2 con PWM
  } else {
    D = (uint32_t)((1.0 + vmotor / vm) * 1024);
    ledcWrite(1, D);     // IN1 con PWM
    ledcWrite(2, 1024);  // IN2 al 100%
  }
}

// ========== TAREA: FILTRADO DE VELOCIDAD ==========
void filtrar_vel(void *pvParameters) {
  double yp;
  const double Tf = 0.005;  // Periodo del filtro
  const double wc = 50;     // Frecuencia de corte
  double y_1 = 0;
  double y = 0;

  while (1) {
    // Filtro pasa-bajos de primer orden
    yp = (velangfc - y) * wc;
    y = y_1 + yp * Tf;
    velangf2 = y;
    y_1 = y;

    vTaskDelay(5 / portTICK_PERIOD_MS);
  }
}

// ========== TAREA: MOSTRAR DATOS POR SERIAL ==========
void mostrar_pos_y_vel(void *pvParameters) {
  double t = 0;
  
  Serial.println("\n===== INICIO DEL SERVOSISTEMA =====");
  Serial.println("Tiempo[ms], Posicion[grados], Velocidad[grados/s], Voltaje[V]");

  while (1) {
    // Formato: Tiempo, Posición, Velocidad, Voltaje
    Serial.print(t);
    Serial.print(", ");
    Serial.print(posicion);
    Serial.print(", ");
    Serial.print(velangf2);
    Serial.print(", ");
    Serial.println(u);

    t = t + 20;
    vTaskDelay(20 / portTICK_PERIOD_MS);
  }
}

// ========== TAREA: SERVOSISTEMA DE CONTROL ==========
void servosistema_control(void *pvParameters) {
  
  // Variables del integrador (DEBEN SER STATIC para persistir)
  static double xi = 0.0;      // Estado del integrador del error
  static double xi_ant = 0.0;  // Estado anterior (para anti-windup)
  
  double e_pos;  // Error de posición
  double u_local;  // Voltaje de control (local)

  // Convertir periodo T a ticks de FreeRTOS
  const TickType_t xFrequency = (T * 1000) / portTICK_PERIOD_MS;
  TickType_t xLastWakeTime = xTaskGetTickCount();

  Serial.println("\n===== PARÁMETROS DEL CONTROLADOR =====");
  Serial.print("T = ");
  Serial.print(T, 6);
  Serial.println(" seg");
  Serial.print("K1 = ");
  Serial.println(K1, 6);
  Serial.print("K2_pos = ");
  Serial.println(K2_pos, 6);
  Serial.print("K2_vel = ");
  Serial.println(K2_vel, 6);
  Serial.println("=====================================\n");

  while (1) {
    // 1. ESPERAR EL PERIODO DE MUESTREO
    vTaskDelayUntil(&xLastWakeTime, xFrequency);

    // 2. LEER ESTADOS Y REFERENCIA
    // 'posicion' y 'velangf2' se actualizan en la ISR y en filtrar_vel()
    e_pos = tetad - posicion;

    // 3. ACTUALIZAR EL INTEGRADOR (provisional)
    xi = xi_ant + e_pos;

    // 4. LEY DE CONTROL DEL SERVOSISTEMA
    // u = K1*xi - K2_pos*x1 - K2_vel*x2
    // donde: xi = integral del error
    //        x1 = posición
    //        x2 = velocidad
    u_local = (K1 * xi) - (K2_pos * posicion) - (K2_vel * velangf2);

    // 5. SATURACIÓN Y ANTI-WINDUP (¡¡¡CRÍTICO!!!)
    // Si el voltaje satura, NO actualizamos el integrador
    if (u_local > 3.0) {
      u_local = 3.0;
      xi = xi_ant;  // Revertir el integrador (anti-windup)
    } else if (u_local < -3.0) {
      u_local = -3.0;
      xi = xi_ant;  // Revertir el integrador (anti-windup)
    }

    // 6. ENVIAR VOLTAJE AL MOTOR
    env_volt(u_local);
    u = u_local;  // Guardar para telemetría

    // 7. GUARDAR ESTADO DEL INTEGRADOR PARA EL SIGUIENTE CICLO
    xi_ant = xi;

    // 8. MQTT - MANTENER CONEXIÓN Y PUBLICAR (OPCIONAL)
    // Comentado por defecto para evitar retardos
    /*
    client.loop();
    char msg_temp[50];
    sprintf(msg_temp, "%.3f", posicion);
    client.publish("the_xspacer/posicion", msg_temp);
    */
  }
}

// ========== SETUP ==========
void setup() {
  // Inicializar Serial
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n\n========================================");
  Serial.println("  SERVOSISTEMA DIGITAL - Motor XSpace");
  Serial.println("========================================\n");

  // Configurar pines del motor
  pinMode(SLEEP, OUTPUT);
  digitalWrite(SLEEP, HIGH);  // Habilitar driver

  // Configurar PWM
  ledcSetup(1, 20000, 10);  // Canal 1, 20kHz, 10 bits
  ledcSetup(2, 20000, 10);  // Canal 2, 20kHz, 10 bits
  ledcAttachPin(IN1, 1);
  ledcAttachPin(IN2, 2);

  // Configurar pines del encoder
  pinMode(CH_A, INPUT_PULLUP);
  pinMode(CH_B, INPUT_PULLUP);

  // Configurar interrupción del encoder
  attachInterrupt(digitalPinToInterrupt(CH_A), ISR_FUN, RISING);
  tiempo = micros();

  // Conectar a WiFi
  Serial.println("Conectando a WiFi...");
  WiFi.begin("redpucp", "C9AA28BA93");
  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.print(".");
  }
  Serial.println("\n✓ Conectado a WiFi");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());

  // Conectar a MQTT
  Serial.println("\nConectando a MQTT...");
  client.setServer("www.xspace.pe", 1883);
  while (!client.connected()) {
    Serial.print(".");
    if (client.connect("ESP32Client_XSpace")) {
      Serial.println("\n✓ Conectado a MQTT");
    } else {
      Serial.print("\nError MQTT: ");
      Serial.println(client.state());
      delay(1000);
    }
  }

  // Configurar callback y suscribirse
  client.setCallback(Mqtt_Callback);
  client.subscribe("xspaceserver/prueba90");
  client.loop();

  Serial.println("\n===== CREANDO TAREAS =====");

  // Crear tareas de FreeRTOS
  xTaskCreatePinnedToCore(
    filtrar_vel,
    "FiltradoVel",
    4000,
    NULL,
    3,     // Prioridad alta
    NULL,
    1      // Núcleo 1
  );

  xTaskCreatePinnedToCore(
    servosistema_control,
    "ServoControl",
    4000,
    NULL,
    3,     // Prioridad alta
    NULL,
    1      // Núcleo 1
  );

  xTaskCreatePinnedToCore(
    mostrar_pos_y_vel,
    "Telemetria",
    4000,
    NULL,
    2,     // Prioridad media
    NULL,
    1      // Núcleo 1
  );

  Serial.println("✓ Todas las tareas creadas");
  Serial.println("\n===== SISTEMA LISTO =====\n");
}

// ========== LOOP PRINCIPAL ==========
void loop() {
  // El loop principal no hace nada
  // Todo el control se hace en las tareas de FreeRTOS
  vTaskDelay(1000 / portTICK_PERIOD_MS);
}

