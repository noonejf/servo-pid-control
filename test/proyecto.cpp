#include <Arduino.h>
#include <NimBLEDevice.h>

// --- Pines del ESP32 ---
#define IN1 26
#define IN2 27
#define PWMA 25
#define BIN1 12
#define BIN2 13
#define PWMB 14
#define STBY 33

// Encoders
#define M1A 35
#define M1B 34
#define M2A 18
#define M2B 19

// --- Constantes ---
const double Resolucion = 1280; 
const double VMAX_CONTROL = 3.0;

// --- GANANCIAS PID MOTOR A ---
const double Kp_A = 0.0090;
const double Ki_A = 0.0337;  
const double Kd_A = 0.0000;

// --- GANANCIAS PID MOTOR B ---
const double Kp_B = 0.0086;
const double Ki_B = 0.0324;  
const double Kd_B = 0.0000;

const double PID_SAMPLE_TIME_S = 0.020;

// --- Variables de Control ---
double setpoint_A = 0.0;
double setpoint_B = 0.0;
double control_voltage_A = 0.0;
double control_voltage_B = 0.0;

// --- Variables PID Motor A ---
double error_anterior_A = 0.0;
double integral_A = 0.0;

// --- Variables PID Motor B ---
double error_anterior_B = 0.0;
double integral_B = 0.0;

// --- Variables Encoder Motor A ---
volatile double tiempo_A = 0.0;
volatile double velang_A = 0.0;
volatile double velangf_A = 0.0;
double vel_1_A = 0.0;
double vel_2_A = 0.0;

// --- Variables Encoder Motor B ---
volatile double tiempo_B = 0.0;
volatile double velang_B = 0.0;
volatile double velangf_B = 0.0;
double vel_1_B = 0.0;
double vel_2_B = 0.0;

// --- PWM ---
#define PWM_CHANNEL_A 0
#define PWM_CHANNEL_B 1
#define PWM_FREQ 20000
#define PWM_RESOLUTION 10
#define MAX_DUTY 1023

// --- Variables BLE ---
BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected = false;

#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// Variables de control remoto
int velocidad_base = 150;  // Velocidad por defecto (deg/s)
String comando_actual = "STOP";

// --- ISR Motor A ---
void IRAM_ATTR ISR_MOTOR_A() { 
    double periodo = micros() - tiempo_A;
    tiempo_A = micros();

    if (digitalRead(M1B) == LOW) {
        velang_A = 360.0 / (periodo * 0.000001 * Resolucion);
    } else {
        velang_A = -360.0 / (periodo * 0.000001 * Resolucion);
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

// --- ISR Motor B ---
void IRAM_ATTR ISR_MOTOR_B() { 
    double periodo = micros() - tiempo_B;
    tiempo_B = micros();

    if (digitalRead(M2B) == LOW) {
        velang_B = 360.0 / (periodo * 0.000001 * Resolucion);
    } else {
        velang_B = -360.0 / (periodo * 0.000001 * Resolucion);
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

// --- Control de Motores ---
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

// --- PID Motor A ---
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

// --- PID Motor B ---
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

// --- Función para resetear integrales ---
void reset_integrals() {
    integral_A = 0.0;
    integral_B = 0.0;
    error_anterior_A = 0.0;
    error_anterior_B = 0.0;
}

// --- Procesar comandos BLE ---
void procesar_comando(String cmd) {
    cmd.trim();
    cmd.toUpperCase();
    
    Serial.println("Comando recibido: " + cmd);
    
    if (cmd == "STOP") {
        setpoint_A = 0.0;
        setpoint_B = 0.0;
        reset_integrals();
        comando_actual = "STOP";
    }
    else if (cmd == "FORWARD") {
        // Motor A positivo, Motor B negativo para avanzar
        setpoint_A = velocidad_base;
        setpoint_B = -velocidad_base;
        reset_integrals();
        comando_actual = "FORWARD";
    }
    else if (cmd == "BACKWARD") {
        // Invertir para retroceder
        setpoint_A = -velocidad_base;
        setpoint_B = velocidad_base;
        reset_integrals();
        comando_actual = "BACKWARD";
    }
    else if (cmd == "LEFT") {
        // Ambos motores en la misma dirección para girar
        setpoint_A = -velocidad_base * 0.7;
        setpoint_B = -velocidad_base * 0.7;
        reset_integrals();
        comando_actual = "LEFT";
    }
    else if (cmd == "RIGHT") {
        // Ambos motores en la misma dirección (opuesta) para girar
        setpoint_A = velocidad_base * 0.7;
        setpoint_B = velocidad_base * 0.7;
        reset_integrals();
        comando_actual = "RIGHT";
    }
    else if (cmd.startsWith("SPEED:")) {
        // Formato: SPEED:100
        int nueva_vel = cmd.substring(6).toInt();
        if (nueva_vel >= 50 && nueva_vel <= 300) {
            velocidad_base = nueva_vel;
            Serial.println("Velocidad ajustada a: " + String(velocidad_base));
        }
    }
}

// --- Callbacks BLE ---
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
        deviceConnected = true;
        Serial.println("Cliente BLE conectado");
    };

    void onDisconnect(BLEServer* pServer) {
        deviceConnected = false;
        Serial.println("Cliente BLE desconectado");
        // Detener robot al desconectar
        setpoint_A = 0.0;
        setpoint_B = 0.0;
        reset_integrals();
        // Reiniciar advertising
        BLEDevice::startAdvertising();
    }
};

class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
        std::string value = pCharacteristic->getValue();
        if (value.length() > 0) {
            String comando = String(value.c_str());
            procesar_comando(comando);
        }
    }
};

void setup() {
    Serial.begin(115200);

    // Configurar pines
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(PWMA, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);
    pinMode(PWMB, OUTPUT);
    pinMode(STBY, OUTPUT);
    pinMode(M1A, INPUT_PULLUP);
    pinMode(M1B, INPUT_PULLUP);
    pinMode(M2A, INPUT_PULLUP);
    pinMode(M2B, INPUT_PULLUP);

    ledcSetup(PWM_CHANNEL_A, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMA, PWM_CHANNEL_A);
    ledcSetup(PWM_CHANNEL_B, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMB, PWM_CHANNEL_B);
    
    digitalWrite(STBY, HIGH);
    
    attachInterrupt(digitalPinToInterrupt(M1A), ISR_MOTOR_A, RISING);
    attachInterrupt(digitalPinToInterrupt(M2A), ISR_MOTOR_B, RISING);
    
    tiempo_A = micros();
    tiempo_B = micros();

    // Inicializar BLE
    Serial.println("Inicializando BLE...");
    BLEDevice::init("ESP32_Robot");
    
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());
    
    BLEService *pService = pServer->createService(SERVICE_UUID);
    
    pCharacteristic = pService->createCharacteristic(
                        CHARACTERISTIC_UUID,
                        NIMBLE_PROPERTY::READ | 
                        NIMBLE_PROPERTY::WRITE |
                        NIMBLE_PROPERTY::NOTIFY
                      );
    
    pCharacteristic->setCallbacks(new MyCallbacks());
    pCharacteristic->setValue("Robot Listo");
    
    pService->start();
    
    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    Serial.println("\n===========================================");
    Serial.println("ROBOT BLE - Sistema Iniciado");
    Serial.println("===========================================");
    Serial.println("Nombre BLE: ESP32_Robot");
    Serial.println("Esperando conexión...");
    Serial.println("===========================================\n");
}

void loop() {
    static unsigned long last_control_time = 0;
    const unsigned long CONTROL_INTERVAL_MS = 20;

    if (millis() - last_control_time >= CONTROL_INTERVAL_MS) {
        last_control_time = millis();
        
        // Timeout encoders
        noInterrupts();
        double last_pulse_A = tiempo_A;
        double last_pulse_B = tiempo_B;
        interrupts();
        
        if ((micros() - last_pulse_A) > 500000) {
            velangf_A = 0.0;
        }
        if ((micros() - last_pulse_B) > 500000) {
            velangf_B = 0.0;
        }

        // Calcular PIDs
        if (setpoint_A != 0.0 || velangf_A != 0.0) {
            calcular_PID_A();
        } else {
            control_voltage_A = 0.0;
            integral_A = 0.0;
            error_anterior_A = 0.0;
        }

        if (setpoint_B != 0.0 || velangf_B != 0.0) {
            calcular_PID_B();
        } else {
            control_voltage_B = 0.0;
            integral_B = 0.0;
            error_anterior_B = 0.0;
        }
        
        // Aplicar voltajes
        digitalWrite(STBY, HIGH);
        env_volt_A(control_voltage_A);
        env_volt_B(control_voltage_B);

        // Enviar estado por BLE cada 200ms
        static unsigned long last_notify = 0;
        if (deviceConnected && (millis() - last_notify > 200)) {
            last_notify = millis();
            String status = String(comando_actual) + "," + 
                          String(abs(velangf_A), 0) + "," + 
                          String(abs(velangf_B), 0);
            pCharacteristic->setValue(status.c_str());
            pCharacteristic->notify();
        }
    }
}