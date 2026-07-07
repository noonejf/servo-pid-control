#include <Arduino.h>
#include <math.h>
#include <NimBLEDevice.h>

// ============================================================================
// PARÁMETROS DEL ROBOT
// ============================================================================
const double RADIO_RUEDA = 0.065/2;
const double DISTANCIA_RUEDAS = 0.164;
const double Resolucion = 330.0;
const double PUNTO_CONTROL_A = 0.072;

// ============================================================================
// PINES
// ============================================================================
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

// ============================================================================
// CONSTANTES DE CONTROL
// ============================================================================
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

// ============================================================================
// PWM
// ============================================================================
#define PWM_CHANNEL_A 0
#define PWM_CHANNEL_B 1
#define PWM_FREQ 20000
#define PWM_RESOLUTION 10
#define MAX_DUTY 1023

// ============================================================================
// VARIABLES DE CONTROL (COMPARTIDAS ENTRE CORES)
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
// ODOMETRÍA
// ============================================================================
double x_c = 0.0;
double y_c = 0.0;
double phi = 0.0;
long pulsos_A_anterior = 0;
long pulsos_B_anterior = 0;

// ============================================================================
// TRAYECTORIA
// ============================================================================
double xd = 0.0;
double yd = 0.0;
double xdp = 0.0;
double ydp = 0.0;

// ============================================================================
// BLE
// ============================================================================
BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected = false;

#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// Buffer para datos a enviar
String data_buffer = "";
SemaphoreHandle_t xMutex;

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
// ISR ENCODERS
// ============================================================================
void IRAM_ATTR ISR_MOTOR_A() {
    static unsigned long ultimo_tiempo = 0;
    unsigned long ahora = micros();
    
    // IGNORA interrupciones menores a 100 microsegundos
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
    
    // IGNORA interrupciones menores a 100 microsegundos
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
    if (((vel_2_B < velang_B) && (vel_2_B >= vel_1_B)) || 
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
// ODOMETRÍA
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
    
    double dist_A = (delta_A / Resolucion) * (2.0 * PI * RADIO_RUEDA);
    double dist_B = -(delta_B / Resolucion) * (2.0 * PI * RADIO_RUEDA);
    
    double dist_centro = (dist_A + dist_B) / 2.0;
    double delta_phi = (dist_A - dist_B) / DISTANCIA_RUEDAS;
    
    x_c += dist_centro * cos(phi + delta_phi / 2.0);
    y_c += dist_centro * sin(phi + delta_phi / 2.0);
    phi += delta_phi;
    
    while (phi > PI) phi -= 2.0 * PI;
    while (phi < -PI) phi += 2.0 * PI;
}

// ============================================================================
// GENERADOR DE TRAYECTORIA
// ============================================================================
void generarTrayectoria(double t) {
    double v1 = 0.2, dist1 = 1.0, t1 = dist1 / v1;
    double v2 = 0.2, R2 = 0.3, xc2 = 1.0, yc2 = 0.3;
    double longitud_arco2 = R2 * (3.0 * PI / 2.0), t2 = longitud_arco2 / v2, w2 = v2 / R2;
    double v3 = 0.1, R3 = 0.1, xc3 = 0.6, yc3 = 0.3;
    double longitud_arco3 = R3 * (PI / 2.0), t3 = longitud_arco3 / v3, w3 = v3 / R3;
    double v4 = 0.2, t4 = 0.2 / v4, xd04 = 0.6, yd04 = 0.2;
    double v5 = 0.1, R5 = 0.1, xc5 = 0.4, yc5 = 0.3;
    double longitud_arco5 = R5 * (PI / 2.0), t5 = longitud_arco5 / v5, w5 = v5 / R5;
    double v6 = 0.2, R6 = 0.3, xc6 = 0.0, yc6 = 0.3;
    double longitud_arco6 = R6 * (3.0 * PI / 2.0), t6 = longitud_arco6 / v6, w6 = v6 / R6;
    
    double T1 = t1, T2 = t1 + t2, T3 = t1 + t2 + t3;
    double T4 = t1 + t2 + t3 + t4, T5 = t1 + t2 + t3 + t4 + t5;
    double T6 = t1 + t2 + t3 + t4 + t5 + t6;
    
    if (t >= 0 && t < T1) {
        xd = v1 * t; yd = 0; xdp = v1; ydp = 0;
    }
    else if (t >= T1 && t < T2) {
        double dt = t - T1, theta = -PI/2.0 + w2 * dt;
        xd = xc2 + R2 * cos(theta); yd = yc2 + R2 * sin(theta);
        xdp = -v2 * sin(theta); ydp = v2 * cos(theta);
    }
    else if (t >= T2 && t < T3) {
        double dt = t - T2, theta = 0 - w3 * dt;
        xd = xc3 + R3 * cos(theta); yd = yc3 + R3 * sin(theta);
        xdp = v3 * sin(theta); ydp = -v3 * cos(theta);
    }
    else if (t >= T3 && t < T4) {
        double dt = t - T3;
        xd = xd04 - v4 * dt; yd = yd04; xdp = -v4; ydp = 0;
    }
    else if (t >= T4 && t < T5) {
        double dt = t - T4, theta = -PI/2.0 - w5 * dt;
        xd = xc5 + R5 * cos(theta); yd = yc5 + R5 * sin(theta);
        xdp = v5 * sin(theta); ydp = -v5 * cos(theta);
    }
    else if (t >= T5 && t < T6) {
        double dt = t - T5, theta = 0 + w6 * dt;
        xd = xc6 + R6 * cos(theta); yd = yc6 + R6 * sin(theta);
        xdp = -v6 * sin(theta); ydp = v6 * cos(theta);
    }
    else {
        xd = 0.0; yd = 0.0; xdp = 0.0; ydp = 0.0;
    }
}

// ============================================================================
// CONTROLADOR DE TRAYECTORIA
// ============================================================================
void calcularControlTrayectoria(double &U_ref, double &W_ref) {
    double x = x_c + PUNTO_CONTROL_A * cos(phi);
    double y = y_c + PUNTO_CONTROL_A * sin(phi);
    double xe = xd - x, ye = yd - y;
    double av1 = K1 * xe + xdp, av2 = K2 * ye + ydp;
    double cos_phi = cos(phi), sin_phi = sin(phi);
    U_ref = cos_phi * av1 + sin_phi * av2;
    W_ref = -sin_phi / PUNTO_CONTROL_A * av1 + cos_phi / PUNTO_CONTROL_A * av2;
}

// ============================================================================
// CINEMÁTICA INVERSA
// ============================================================================
void cinematicaInversa(double U_ref, double W_ref) {
    double wd_ref = (U_ref * 2.0 / RADIO_RUEDA + W_ref * DISTANCIA_RUEDAS / RADIO_RUEDA) / 2.0;
    double wi_ref = (U_ref * 2.0 / RADIO_RUEDA - W_ref * DISTANCIA_RUEDAS / RADIO_RUEDA) / 2.0;
    setpoint_A = constrain(wd_ref * (180.0 / PI), -600.0, 600.0);
    setpoint_B = constrain(-wi_ref * (180.0 / PI), -600.0, 600.0);
}

// ============================================================================
// BLE CALLBACKS
// ============================================================================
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

// ============================================================================
// TASK BLE (CORE 1)
// ============================================================================
void taskBLE(void *parameter) {
    while(true) {
        if (deviceConnected && moviendo && !pausado) {
            // Preparar datos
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
        vTaskDelay(100 / portTICK_PERIOD_MS);  // Enviar cada 100ms
    }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    Serial.begin(115200);
    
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
    
    // Crear mutex
    xMutex = xSemaphoreCreateMutex();
    
    // Crear task BLE en Core 1
    xTaskCreatePinnedToCore(taskBLE, "TaskBLE", 10000, NULL, 1, NULL, 1);
    
    Serial.println("\n=== ROBOT LISTO ===");
    Serial.println("Esperando conexion BLE...");
}

// ============================================================================
// LOOP (CORE 0 - CONTROL)
// ============================================================================
void loop() {
    static unsigned long last_control = 0;
    
    // Procesar comandos
    if (comando_reset) {
        comando_reset = false;
        moviendo = false;
        pausado = false;
        apagarMotores();
        pulsos_A = 0; pulsos_B = 0;
        pulsos_A_anterior = 0; pulsos_B_anterior = 0;
        x_c = 0.0; y_c = 0.0; phi = 0.0;
        tiempo_pausa_acumulado = 0;
        Serial.println("RESET");
    }
    
    if (comando_inicio && !moviendo) {
        comando_inicio = false;
        moviendo = true;
        pausado = false;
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
        digitalWrite(STBY, HIGH);
        Serial.println("CONTINUAR");
    }
    
    // Control a 20ms
    if (millis() - last_control >= 20) {
        last_control = millis();
        
        actualizarOdometria();
        
        if (moviendo && !pausado) {
            tiempo_trayectoria = (millis() - tiempo_inicio - tiempo_pausa_acumulado) / 1000.0;
            generarTrayectoria(tiempo_trayectoria);
            
            if (xdp == 0.0 && ydp == 0.0 && tiempo_trayectoria > 5.0) {
                moviendo = false;
                apagarMotores();
                Serial.println("COMPLETADO");
            } else {
                double U_ref, W_ref;
                calcularControlTrayectoria(U_ref, W_ref);
                cinematicaInversa(U_ref, W_ref);
            }
        } else {
            setpoint_A = 0; setpoint_B = 0;
        }
        
        // Timeout encoders
        noInterrupts();
        double last_A = tiempo_A, last_B = tiempo_B;
        interrupts();
        if ((micros() - last_A) > 500000) velangf_A = 0.0;
        if ((micros() - last_B) > 500000) velangf_B = 0.0;
        
        // PID
        if (setpoint_A != 0.0 || velangf_A != 0.0) calcular_PID_A();
        else { control_voltage_A = 0.0; integral_A = 0.0; }
        
        if (setpoint_B != 0.0 || velangf_B != 0.0) calcular_PID_B();
        else { control_voltage_B = 0.0; integral_B = 0.0; }
        
        // Aplicar voltajes
        if (!pausado && moviendo) {
            env_volt_A(control_voltage_A);
            env_volt_B(control_voltage_B);
        }
    }
}