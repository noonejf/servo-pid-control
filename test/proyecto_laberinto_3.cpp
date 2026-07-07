#include <Arduino.h>
#include <math.h>
#include <NimBLEDevice.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ============================================================================
// IMU
// ============================================================================
Adafruit_MPU6050 mpu;
float gyro_z_offset = 0.0;  // Calibración del giroscopio
float phi_gyro = 0.0;        // Orientación desde el giroscopio
unsigned long tiempo_gyro_anterior = 0;

// ============================================================================
// PARÁMETROS DEL ROBOT
// ============================================================================
const double RADIO_RUEDA = 0.065/2;
const double DISTANCIA_RUEDAS = 0.164;
const double Resolucion = 330.0;
const double PUNTO_CONTROL_A = 0.072;

#define IN1 26
#define IN2 27
#define PWMA 25
#define BIN1 12
#define BIN2 13
#define PWMB 14
#define STBY 33
#define M1A 35
#define M1B 34
#define M2A 18
#define M2B 19

const double VMAX_CONTROL = 3.0;
const double PID_SAMPLE_TIME_S = 0.020;

const double Kp_A = 0.0090;
const double Ki_A = 0.0337;
const double Kd_A = 0.0000;

const double Kp_B = 0.0086;
const double Ki_B = 0.0324;  
const double Kd_B = 0.0000;

const double Tes = 3.0;
const double K1 = 4.0 / Tes;
const double K2 = 4.0 / Tes;

#define PWM_CHANNEL_A 0
#define PWM_CHANNEL_B 1
#define PWM_FREQ 20000
#define PWM_RESOLUTION 10
#define MAX_DUTY 1023

// ============================================================================
// VARIABLES DE CONTROL
// ============================================================================
volatile bool comando_inicio = false;
volatile bool comando_pausa = false;
volatile bool comando_reset = false;

bool moviendo = false;
bool pausado = false;
unsigned long tiempo_inicio = 0;
unsigned long tiempo_pausa_acumulado = 0;
unsigned long tiempo_pausa_inicio = 0;
double tiempo_trayectoria = 0.0;

// ============================================================================
// VARIABLES DE MOTORES
// ============================================================================
double setpoint_A = 0.0;
double setpoint_B = 0.0;
double control_voltage_A = 0.0;
double control_voltage_B = 0.0;

double error_anterior_A = 0.0;
double integral_A = 0.0;
double error_anterior_B = 0.0;
double integral_B = 0.0;

volatile double tiempo_A = 0.0;
volatile double velang_A = 0.0;
volatile double velangf_A = 0.0;
double vel_1_A = 0.0;
double vel_2_A = 0.0;

volatile double tiempo_B = 0.0;
volatile double velang_B = 0.0;
volatile double velangf_B = 0.0;
double vel_1_B = 0.0;
double vel_2_B = 0.0;

volatile long pulsos_A = 0;
volatile long pulsos_B = 0;

// ============================================================================
// ODOMETRÍA (AHORA USA GIROSCOPIO PARA PHI)
// ============================================================================
double x_c = 0.0;
double y_c = 0.0;
double phi = 0.0;  // ← AHORA viene del giroscopio, no de encoders
long pulsos_A_anterior = 0;
long pulsos_B_anterior = 0;

// ============================================================================
// TRAYECTORIA
// ============================================================================
double xd = 0.0;
double yd = 0.0;
double xdp = 0.0;
double ydp = 0.0;

double rampa_suavizado = 0.0;
const double TIEMPO_RAMPA = 0.8;

// ============================================================================
// BLE
// ============================================================================
BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected = false;

#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

String data_buffer = "";
SemaphoreHandle_t xMutex;

// ============================================================================
// PARÁMETROS DE TRAYECTORIA (SIN FACTORES DE COMPENSACIÓN)
// ============================================================================
const double DISTANCIA_RECTA_1 = 0.12;
const double RADIO_GIRO_1 = 0.15;
const double RADIO_GIRO_2 = 0.15;
const double DISTANCIA_RECTA_2 = 0.60;
const double RADIO_GIRO_3 = 0.125;
const double RADIO_GIRO_4 = 0.125;
const double DISTANCIA_RECTA_3 = 0.125;
const double VELOCIDAD_LINEAL = 0.20;

// ============================================================================
// CALIBRAR GIROSCOPIO
// ============================================================================
void calibrarGiroscopio() {
    Serial.println("Calibrando giroscopio... NO MUEVAS EL ROBOT");
    
    float suma = 0.0;
    int muestras = 1000;
    
    for (int i = 0; i < muestras; i++) {
        sensors_event_t a, g, temp;
        mpu.getEvent(&a, &g, &temp);
        suma += g.gyro.z;
        delay(2);
    }
    
    gyro_z_offset = suma / muestras;
    Serial.print("Offset giroscopio Z: ");
    Serial.println(gyro_z_offset, 6);
    Serial.println("Calibración completa!");
}

// ============================================================================
// ACTUALIZAR ORIENTACIÓN DESDE GIROSCOPIO
// ============================================================================
void actualizarGiroscopio() {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    
    unsigned long ahora = micros();
    double dt = (ahora - tiempo_gyro_anterior) / 1000000.0;  // En segundos
    tiempo_gyro_anterior = ahora;
    
    // Integrar velocidad angular para obtener ángulo
    float gyro_z = g.gyro.z - gyro_z_offset;  // Restar offset
    phi_gyro += gyro_z * dt;  // Integración
    
    // Mantener en rango [-PI, PI]
    while (phi_gyro > PI) phi_gyro -= 2.0 * PI;
    while (phi_gyro < -PI) phi_gyro += 2.0 * PI;
    
    // IMPORTANTE: Actualizar phi con el valor del giroscopio
    phi = phi_gyro;
}

// ============================================================================
// APAGAR MOTORES
// ============================================================================
void apagarMotores() {
    digitalWrite(STBY, LOW);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    ledcWrite(PWM_CHANNEL_A, 0);
    ledcWrite(PWM_CHANNEL_B, 0);
    
    setpoint_A = 0.0;
    setpoint_B = 0.0;
    control_voltage_A = 0.0;
    control_voltage_B = 0.0;
    integral_A = 0.0;
    integral_B = 0.0;
    error_anterior_A = 0.0;
    error_anterior_B = 0.0;
}

// ============================================================================
// ISR ENCODERS (IGUAL QUE ANTES)
// ============================================================================
void IRAM_ATTR ISR_MOTOR_A() {
    static unsigned long ultimo_tiempo = 0;
    unsigned long ahora = micros();
    
    if ((ahora - ultimo_tiempo) < 100) return;
    ultimo_tiempo = ahora;
    
    double periodo = ahora - tiempo_A;
    tiempo_A = ahora;
    
    if (digitalRead(M1B) == LOW) {
        velang_A = 360.0 / (periodo * 0.000001 * Resolucion);
        pulsos_A++;
    } else {
        velang_A = -360.0 / (periodo * 0.000001 * Resolucion);
        pulsos_A--;
    }
    
    if (abs(velang_A) > 800.0) {
        velang_A = 0.0;
        return;
    }

    if (((velang_A < vel_1_A) && (velang_A >= vel_2_A)) || 
        ((velang_A >= vel_1_A) && (velang_A < vel_2_A))) {
        velangf_A = velang_A;
    }
    if (((vel_1_A < velang_A) && (vel_1_A >= vel_2_A)) || 
        ((vel_1_A >= velang_A) && (vel_1_A < vel_2_A))) {
        velangf_A = vel_1_A;
    }
    if (((vel_2_A < velang_A) && (vel_2_A >= vel_1_A)) || 
        ((vel_2_A >= velang_A) && (vel_2_A < vel_1_A))) {
        velangf_A = vel_2_A;
    }
    
    vel_2_A = vel_1_A;
    vel_1_A = velang_A;
}

void IRAM_ATTR ISR_MOTOR_B() {
    static unsigned long ultimo_tiempo = 0;
    unsigned long ahora = micros();
    
    if ((ahora - ultimo_tiempo) < 100) return;
    ultimo_tiempo = ahora;
    
    double periodo = ahora - tiempo_B;
    tiempo_B = ahora;
    
    if (digitalRead(M2B) == LOW) {
        velang_B = 360.0 / (periodo * 0.000001 * Resolucion);
        pulsos_B++;
    } else {
        velang_B = -360.0 / (periodo * 0.000001 * Resolucion);
        pulsos_B--;
    }

    if (abs(velang_B) > 800.0) {
        velang_B = 0.0;
        return;
    }
    
    if (((velang_B < vel_1_B) && (velang_B >= vel_2_B)) || 
        ((velang_B >= vel_1_B) && (velang_B < vel_2_B))) {
        velangf_B = velang_B;
    }
    if (((vel_1_B < velang_B) && (vel_1_B >= vel_2_B)) || 
        ((vel_1_B >= velang_B) && (vel_1_B < vel_2_B))) {
        velangf_B = vel_1_B;
    }
    if (((vel_2_B < velang_B) && (vel_2_B >= vel_1_A)) || 
        ((vel_2_B >= velang_B) && (vel_2_B < vel_1_B))) {
        velangf_B = vel_2_B;
    }
    
    vel_2_B = vel_1_B;
    vel_1_B = velang_B;
}

// ============================================================================
// CONTROL DE MOTORES
// ============================================================================
void env_volt_A(double vmotor) {
    vmotor = constrain(vmotor, -VMAX_CONTROL, VMAX_CONTROL);
    
    if (vmotor == 0.0) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, HIGH);
        ledcWrite(PWM_CHANNEL_A, 0);
        return;
    }
    
    uint32_t duty_cycle = (uint32_t)((abs(vmotor) / VMAX_CONTROL) * MAX_DUTY);
    
    if (vmotor > 0) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
    } else {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
    }
    ledcWrite(PWM_CHANNEL_A, duty_cycle);
}

void env_volt_B(double vmotor) {
    vmotor = constrain(vmotor, -VMAX_CONTROL, VMAX_CONTROL);
    
    if (vmotor == 0.0) {
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, HIGH);
        ledcWrite(PWM_CHANNEL_B, 0);
        return;
    }
    
    uint32_t duty_cycle = (uint32_t)((abs(vmotor) / VMAX_CONTROL) * MAX_DUTY);
    
    if (vmotor > 0) {
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, HIGH);
    } else {
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, LOW);
    }
    ledcWrite(PWM_CHANNEL_B, duty_cycle);
}

// ============================================================================
// PID
// ============================================================================
void calcular_PID_A() {
    double error = setpoint_A - velangf_A;
    double P_out = Kp_A * error;
    
    double voltage_test = P_out + Ki_A * integral_A;
    if (abs(voltage_test) < VMAX_CONTROL * 0.95) {
        integral_A += error * PID_SAMPLE_TIME_S;
    }
    double I_out = Ki_A * integral_A;
    
    double derivada = (error - error_anterior_A) / PID_SAMPLE_TIME_S;
    double D_out = Kd_A * derivada;
    
    error_anterior_A = error;
    control_voltage_A = P_out + I_out + D_out;
}

void calcular_PID_B() {
    double error = setpoint_B - velangf_B;
    double P_out = Kp_B * error;
    
    double voltage_test = P_out + Ki_B * integral_B;
    if (abs(voltage_test) < VMAX_CONTROL * 0.95) {
        integral_B += error * PID_SAMPLE_TIME_S;
    }
    double I_out = Ki_B * integral_B;
    
    double derivada = (error - error_anterior_B) / PID_SAMPLE_TIME_S;
    double D_out = Kd_B * derivada;
    
    error_anterior_B = error;
    control_voltage_B = P_out + I_out + D_out;
}

// ============================================================================
// ODOMETRÍA (USA GIROSCOPIO PARA PHI)
// ============================================================================
void actualizarOdometria() {
    noInterrupts();
    long pA = pulsos_A;
    long pB = pulsos_B;
    interrupts();
    
    long delta_A = pA - pulsos_A_anterior;
    long delta_B = pB - pulsos_B_anterior;
    
    pulsos_A_anterior = pA;
    pulsos_B_anterior = pB;
    
    // Calcular distancias
    double dist_A = (delta_A / Resolucion) * (2.0 * PI * RADIO_RUEDA);
    double dist_B = -(delta_B / Resolucion) * (2.0 * PI * RADIO_RUEDA);
    
    double dist_centro = (dist_A + dist_B) / 2.0;
    
    // IMPORTANTE: NO calcular delta_phi de encoders
    // En vez de eso, usar phi que ya viene del giroscopio
    
    // Actualizar posición X, Y usando phi del giroscopio
    x_c += dist_centro * cos(phi);
    y_c += dist_centro * sin(phi);
}

// ============================================================================
// GENERADOR DE TRAYECTORIA (TU VERSIÓN SIN FACTORES)
// ============================================================================
void generarTrayectoria(double t) {
    // SEGMENTO 1: Recta derecha
    double v1 = VELOCIDAD_LINEAL;
    double dist1 = DISTANCIA_RECTA_1;
    double t1 = dist1 / v1;
    
    // SEGMENTO 2: Giro 180° IZQUIERDA
    double v2 = VELOCIDAD_LINEAL;
    double R2 = RADIO_GIRO_1;
    double xc2 = DISTANCIA_RECTA_1;
    double yc2 = R2;
    double arco2 = R2 * PI;  // ← SIN factor de compensación
    double t2 = arco2 / v2;
    double w2 = v2 / R2;
    
    // SEGMENTO 3: Giro 180° DERECHA
    double v3 = VELOCIDAD_LINEAL;
    double R3 = RADIO_GIRO_2;
    double xc3 = DISTANCIA_RECTA_1;
    double yc3 = R2 + R2 + R3;
    double arco3 = R3 * PI;  // ← SIN factor de compensación
    double t3 = arco3 / v3;
    double w3 = v3 / R3;
    
    // SEGMENTO 4: Recta derecha
    double v4 = VELOCIDAD_LINEAL;
    double dist4 = DISTANCIA_RECTA_2;
    double t4 = dist4 / v4;
    
    // SEGMENTO 5: Giro 180° DERECHA
    double v5 = VELOCIDAD_LINEAL;
    double R5 = RADIO_GIRO_3;
    double xc5 = DISTANCIA_RECTA_1 + DISTANCIA_RECTA_2;
    double yc5 = R2 + R2 + R3;
    double arco5 = R5 * PI;  // ← SIN factor de compensación
    double t5 = arco5 / v5;
    double w5 = v5 / R5;
    
    // SEGMENTO 6: Giro 90° IZQUIERDA
    double v6 = VELOCIDAD_LINEAL;
    double R6 = RADIO_GIRO_4;
    double xc6 = DISTANCIA_RECTA_1 + DISTANCIA_RECTA_2;
    double yc6 = R2;
    double arco6 = R6 * (PI / 2.0);  // ← SIN factor de compensación
    double t6 = arco6 / v6;
    double w6 = v6 / R6;
    
    // SEGMENTO 7: Recta hacia ABAJO
    double v7 = VELOCIDAD_LINEAL;
    double dist7 = DISTANCIA_RECTA_3;
    double t7 = dist7 / v7;
    
    // Tiempos acumulados
    double T1 = t1;
    double T2 = T1 + t2;
    double T3 = T2 + t3;
    double T4 = T3 + t4;
    double T5 = T4 + t5;
    double T6 = T5 + t6;
    double T7 = T6 + t7;
    
    // LÓGICA DE SEGMENTOS
    if (t >= 0 && t < T1) {
        xd = v1 * t;
        yd = 0;
        xdp = v1;
        ydp = 0;
    }
    else if (t >= T1 && t < T2) {
        double dt = t - T1;
        double theta = -PI/2.0 + w2 * dt;
        xd = xc2 + R2 * cos(theta);
        yd = yc2 + R2 * sin(theta);
        xdp = -v2 * sin(theta);
        ydp = v2 * cos(theta);
    }
    else if (t >= T2 && t < T3) {
        double dt = t - T2;
        double theta = -PI/2.0 - w3 * dt;
        xd = xc3 + R3 * cos(theta);
        yd = yc3 + R3 * sin(theta);
        xdp = v3 * sin(theta);
        ydp = -v3 * cos(theta);
    }
    else if (t >= T3 && t < T4) {
        double dt = t - T3;
        xd = DISTANCIA_RECTA_1 + v4 * dt;
        yd = R2 + R2 + R3 + R3;
        xdp = v4;
        ydp = 0;
    }
    else if (t >= T4 && t < T5) {
        double dt = t - T4;
        double theta = PI/2.0 - w5 * dt;
        xd = xc5 + R5 * cos(theta);
        yd = yc5 + R5 * sin(theta);
        xdp = v5 * sin(theta);
        ydp = -v5 * cos(theta);
    }
    else if (t >= T5 && t < T6) {
        double dt = t - T5;
        double theta = PI/2.0 + w6 * dt;
        xd = xc6 + R6 * cos(theta);
        yd = yc6 + R6 * sin(theta);
        xdp = -v6 * sin(theta);
        ydp = v6 * cos(theta);
    }
    else if (t >= T6 && t < T7) {
        double dt = t - T6;
        xd = DISTANCIA_RECTA_1 + DISTANCIA_RECTA_2 - R6;
        yd = R2 - v7 * dt;
        xdp = 0;
        ydp = -v7;
    }
    else {
        xd = DISTANCIA_RECTA_1 + DISTANCIA_RECTA_2 - R6;
        yd = 0.0;
        xdp = 0.0;
        ydp = 0.0;
    }
}

// [RESTO DEL CÓDIGO IGUAL: calcularControlTrayectoria, cinematicaInversa, BLE callbacks, taskBLE]

void calcularControlTrayectoria(double &U_ref, double &W_ref) {
    double x = x_c + PUNTO_CONTROL_A * cos(phi);
    double y = y_c + PUNTO_CONTROL_A * sin(phi);
    double xe = xd - x, ye = yd - y;
    double av1 = K1 * xe + xdp, av2 = K2 * ye + ydp;
    double cos_phi = cos(phi), sin_phi = sin(phi);
    U_ref = cos_phi * av1 + sin_phi * av2;
    W_ref = -sin_phi / PUNTO_CONTROL_A * av1 + cos_phi / PUNTO_CONTROL_A * av2;
}

void cinematicaInversa(double U_ref, double W_ref) {
    double wd_ref = (U_ref * 2.0 / RADIO_RUEDA + W_ref * DISTANCIA_RUEDAS / RADIO_RUEDA) / 2.0;
    double wi_ref = (U_ref * 2.0 / RADIO_RUEDA - W_ref * DISTANCIA_RUEDAS / RADIO_RUEDA) / 2.0;
    setpoint_A = constrain(wd_ref * (180.0 / PI), -600.0, 600.0);
    setpoint_B = constrain(-wi_ref * (180.0 / PI), -600.0, 600.0);
}

class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
        deviceConnected = true;
        Serial.println("BLE Conectado");
    }
    void onDisconnect(BLEServer* pServer) {
        deviceConnected = false;
        Serial.println("BLE Desconectado");
        comando_pausa = true;
        BLEDevice::startAdvertising();
    }
};

class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
        std::string value = pCharacteristic->getValue();
        if (value.length() > 0) {
            String cmd = String(value.c_str());
            cmd.trim();
            
            if (cmd == "START") {
                comando_inicio = true;
                comando_pausa = false;
            }
            else if (cmd == "PAUSE") {
                comando_pausa = true;
            }
            else if (cmd == "RESET") {
                comando_reset = true;
            }
        }
    }
};

void taskBLE(void *parameter) {
    while(true) {
        if (deviceConnected && moviendo && !pausado) {
            double x = x_c + PUNTO_CONTROL_A * cos(phi);
            double y = y_c + PUNTO_CONTROL_A * sin(phi);
            
            char buffer[150];
            snprintf(buffer, sizeof(buffer), "%.3f,%.4f,%.4f,%.2f,%.4f,%.4f,%.1f,%.1f",
                     tiempo_trayectoria, x, y, phi * 180.0 / PI,
                     xd, yd, velangf_A, velangf_B);
            
            if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
                pCharacteristic->setValue(buffer);
                pCharacteristic->notify();
                xSemaphoreGive(xMutex);
            }
        }
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    Serial.begin(115200);
    
    // Inicializar I2C para el IMU
    Wire.begin();  // SDA=21, SCL=22 por defecto en ESP32
    
    // Inicializar MPU6050
    if (!mpu.begin()) {
        Serial.println("ERROR: No se detectó el MPU6050!");
        while (1) {
            delay(10);
        }
    }
    Serial.println("MPU6050 detectado!");
    
    // Configurar MPU6050
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    
    delay(100);
    calibrarGiroscopio();  // ← Calibrar antes de empezar
    
    pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(PWMA, OUTPUT);
    pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
    pinMode(STBY, OUTPUT);
    pinMode(M1A, INPUT_PULLUP); pinMode(M1B, INPUT_PULLUP);
    pinMode(M2A, INPUT_PULLUP); pinMode(M2B, INPUT_PULLUP);
    
    ledcSetup(PWM_CHANNEL_A, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMA, PWM_CHANNEL_A);
    ledcSetup(PWM_CHANNEL_B, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMB, PWM_CHANNEL_B);
    
    apagarMotores();
    
    attachInterrupt(digitalPinToInterrupt(M1A), ISR_MOTOR_A, RISING);
    attachInterrupt(digitalPinToInterrupt(M2A), ISR_MOTOR_B, RISING);
    
    tiempo_A = micros(); tiempo_B = micros();
    tiempo_gyro_anterior = micros();  // ← Inicializar tiempo del giroscopio
    
    // Iniciar BLE
    BLEDevice::init("ESP32_Trayectoria");
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());
    BLEService *pService = pServer->createService(SERVICE_UUID);
    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY
    );
    pCharacteristic->setCallbacks(new MyCallbacks());
    pService->start();
    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    BLEDevice::startAdvertising();
    
    xMutex = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(taskBLE, "TaskBLE", 10000, NULL, 1, NULL, 1);
    
    Serial.println("\n=== ROBOT LISTO ===");
    Serial.println("Esperando conexion BLE...");
}

// ============================================================================
// LOOP (CORE 0 - CONTROL)
// ============================================================================
void loop() {
    static unsigned long last_control = 0;
    
    if (comando_reset) {
        comando_reset = false;
        moviendo = false;
        pausado = false;
        apagarMotores();
        pulsos_A = 0; pulsos_B = 0;
        pulsos_A_anterior = 0; pulsos_B_anterior = 0;
        x_c = 0.0; y_c = 0.0; 
        phi = 0.0;
        phi_gyro = 0.0;  // ← Resetear giroscopio
        tiempo_pausa_acumulado = 0;
        Serial.println("RESET");
    }
    
    if (comando_inicio && !moviendo) {
        comando_inicio = false;
        moviendo = true;
        pausado = false;
        
        integral_A = 0.0;
        integral_B = 0.0;
        error_anterior_A = 0.0;
        error_anterior_B = 0.0;
        control_voltage_A = 0.0;
        control_voltage_B = 0.0;
        setpoint_A = 0.0;
        setpoint_B = 0.0;
        
        velangf_A = 0.0;
        velangf_B = 0.0;
        vel_1_A = 0.0;
        vel_2_A = 0.0;
        vel_1_B = 0.0;
        vel_2_B = 0.0;
        
        delay(50);
        
        digitalWrite(STBY, HIGH);
        tiempo_inicio = millis();
        tiempo_pausa_acumulado = 0;
        Serial.println("INICIO");
    }
    
    if (comando_pausa && moviendo && !pausado) {
        comando_pausa = false;
        pausado = true;
        tiempo_pausa_inicio = millis();
        apagarMotores();
        Serial.println("PAUSA");
    }
    
    if (comando_inicio && pausado) {
        comando_inicio = false;
        pausado = false;
        tiempo_pausa_acumulado += (millis() - tiempo_pausa_inicio);
        
        integral_A = 0.0;
        integral_B = 0.0;
        error_anterior_A = 0.0;
        error_anterior_B = 0.0;
        
        delay(50);
        
        digitalWrite(STBY, HIGH);
        Serial.println("CONTINUAR");
    }
    
    // Control a 20ms
    if (millis() - last_control >= 20) {
        last_control = millis();
        
        // ← ACTUALIZAR GIROSCOPIO (CRÍTICO)
        actualizarGiroscopio();
        
        // Actualizar odometría (usa phi del giroscopio)
        actualizarOdometria();
        
        if (moviendo && !pausado) {
            tiempo_trayectoria = (millis() - tiempo_inicio - tiempo_pausa_acumulado) / 1000.0;
            generarTrayectoria(tiempo_trayectoria);
            
            if (xdp == 0.0 && ydp == 0.0 && tiempo_trayectoria > 5.0) {
                moviendo = false;
                apagarMotores();
                Serial.println("COMPLETADO");
            } else {
                if (tiempo_trayectoria < TIEMPO_RAMPA) {
                    rampa_suavizado = tiempo_trayectoria / TIEMPO_RAMPA;
                    rampa_suavizado = rampa_suavizado * rampa_suavizado;
                } else {
                    rampa_suavizado = 1.0;
                }
                
                double U_ref, W_ref;
                calcularControlTrayectoria(U_ref, W_ref);
                
                U_ref *= rampa_suavizado;
                W_ref *= rampa_suavizado;
                
                cinematicaInversa(U_ref, W_ref);
            }
        } else {
            setpoint_A = 0; setpoint_B = 0;
        }
        
        noInterrupts();
        double last_A = tiempo_A, last_B = tiempo_B;
        interrupts();
        if ((micros() - last_A) > 500000) velangf_A = 0.0;
        if ((micros() - last_B) > 500000) velangf_B = 0.0;
        
        if (setpoint_A != 0.0 || velangf_A != 0.0) calcular_PID_A();
        else { control_voltage_A = 0.0; integral_A = 0.0; }
        
        if (setpoint_B != 0.0 || velangf_B != 0.0) calcular_PID_B();
        else { control_voltage_B = 0.0; integral_B = 0.0; }
        
        if (!pausado && moviendo) {
            env_volt_A(control_voltage_A);
            env_volt_B(control_voltage_B);
        }
    }
}