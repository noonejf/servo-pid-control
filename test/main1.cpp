#include <Arduino.h>

// --- Configuración de Pines del ESP32 ---
#define IN1 26
#define IN2 27
#define PWMA 25
#define BIN1 12
#define BIN2 13
#define PWMB 14
#define STBY 33

// Encoders CORREGIDOS
#define M1A 35      // Encoder Motor A - Canal A (intercambiado)
#define M1B 34      // Encoder Motor A - Canal B (intercambiado)
#define M2A 18      // Encoder Motor B - Canal A (intercambiado)
#define M2B 19      // Encoder Motor B - Canal B (intercambiado)

// --- Constantes ---
const double Resolucion = 1280; 
const double VMAX_CONTROL = 3.0; 
const double VOLTAJE_DE_PRUEBA = 2.0;

// --- Variables de Control ---
volatile double control_voltage_A = 0.0;
volatile double control_voltage_B = 0.0;
char motor_activo = 'N';  // 'A', 'B', o 'N' (ninguno)

// --- Variables del Encoder Motor A ---
volatile double tiempo_A = 0.0;
volatile double velang_A = 0.0;
volatile double velangf_A = 0.0;
double vel_1_A = 0.0;
double vel_2_A = 0.0;
volatile double contador_A = 0.0;

// --- Variables del Encoder Motor B ---
volatile double tiempo_B = 0.0;
volatile double velang_B = 0.0;
volatile double velangf_B = 0.0;
double vel_1_B = 0.0;
double vel_2_B = 0.0;
volatile double contador_B = 0.0;

// --- Variables de Tiempo ---
unsigned long startTime = 0; 
double elapsedTime = 0.0;

// --- Configuración de PWM ---
#define PWM_CHANNEL_A 0
#define PWM_CHANNEL_B 1
#define PWM_FREQ 20000
#define PWM_RESOLUTION 10
#define MAX_DUTY 1023

// --- ISR para Motor A ---
void IRAM_ATTR ISR_MOTOR_A() { 
    double periodo = micros() - tiempo_A;
    tiempo_A = micros();

    if (digitalRead(M1B) == LOW) {
        velang_A = 360.0 / (periodo * 0.000001 * Resolucion);
        contador_A++;
    } else {
        velang_A = -360.0 / (periodo * 0.000001 * Resolucion);
        contador_A--;
    }

    // Filtro mediana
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

// --- ISR para Motor B ---
void IRAM_ATTR ISR_MOTOR_B() { 
    double periodo = micros() - tiempo_B;
    tiempo_B = micros();

    if (digitalRead(M2B) == LOW) {
        velang_B = 360.0 / (periodo * 0.000001 * Resolucion);
        contador_B++;
    } else {
        velang_B = -360.0 / (periodo * 0.000001 * Resolucion);
        contador_B--;
    }

    // Filtro mediana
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

// --- Funciones de Control de Motores ---
void env_volt_A(double vmotor) {
    vmotor = constrain(vmotor, -VMAX_CONTROL, VMAX_CONTROL);
    
    if (vmotor == 0.0) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, HIGH);
        ledcWrite(PWM_CHANNEL_A, 0);
        return;
    }

    double abs_vmotor = abs(vmotor);
    uint32_t duty_cycle = (uint32_t)((abs_vmotor / VMAX_CONTROL) * MAX_DUTY);
    
    if (vmotor > 0) {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
        ledcWrite(PWM_CHANNEL_A, duty_cycle);
    } else {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
        ledcWrite(PWM_CHANNEL_A, duty_cycle);
    }
}

void env_volt_B(double vmotor) {
    vmotor = constrain(vmotor, -VMAX_CONTROL, VMAX_CONTROL);
    
    if (vmotor == 0.0) {
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, HIGH);
        ledcWrite(PWM_CHANNEL_B, 0);
        return;
    }

    double abs_vmotor = abs(vmotor);
    uint32_t duty_cycle = (uint32_t)((abs_vmotor / VMAX_CONTROL) * MAX_DUTY);
    
    if (vmotor > 0) {
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, HIGH);
        ledcWrite(PWM_CHANNEL_B, duty_cycle);
    } else {
        digitalWrite(BIN1, HIGH);
        digitalWrite(BIN2, LOW);
        ledcWrite(PWM_CHANNEL_B, duty_cycle);
    }
}

// --- Control por Teclado ---
void check_serial_command() {
    if (Serial.available()) {
        char command = Serial.read();
        
        if (command == 'a' || command == 'A') {
            motor_activo = 'A';
            control_voltage_A = VOLTAJE_DE_PRUEBA;
            control_voltage_B = 0.0;
            startTime = millis();
            Serial.println("\n% === MOTOR A ACTIVADO ===");
            Serial.println("DD = [");
        } 
        else if (command == 'b' || command == 'B') {
            motor_activo = 'B';
            control_voltage_A = 0.0;
            control_voltage_B = VOLTAJE_DE_PRUEBA;
            startTime = millis();
            Serial.println("\n% === MOTOR B ACTIVADO ===");
            Serial.println("DD = [");
        }
        else if (command == 'p' || command == 'P') {
            control_voltage_A = 0.0;
            control_voltage_B = 0.0;
            motor_activo = 'N';
            startTime = 0;
            Serial.println("];");
            Serial.println("% === MOTORES DETENIDOS ===\n");
        }
    }
}

void setup() {
    Serial.begin(115200);

    // Configuración de pines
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

    // Configuración PWM
    ledcSetup(PWM_CHANNEL_A, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMA, PWM_CHANNEL_A);
    ledcSetup(PWM_CHANNEL_B, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMB, PWM_CHANNEL_B);
    
    digitalWrite(STBY, HIGH);
    
    // Configuración de interrupciones
    attachInterrupt(digitalPinToInterrupt(M1A), ISR_MOTOR_A, RISING);
    attachInterrupt(digitalPinToInterrupt(M2A), ISR_MOTOR_B, RISING);
    
    tiempo_A = micros();
    tiempo_B = micros();

    Serial.println("% =======================================================");
    Serial.println("% SISTEMA DE IDENTIFICACION DE MOTORES");
    Serial.println("% =======================================================");
    Serial.println("% Comandos:");
    Serial.println("%   'A' - Recolectar datos Motor A");
    Serial.println("%   'B' - Recolectar datos Motor B");
    Serial.println("%   'P' - Detener");
    Serial.println("% =======================================================\n");
}

void loop() {
    check_serial_command();

    digitalWrite(STBY, HIGH);
    env_volt_A(control_voltage_A);
    env_volt_B(control_voltage_B);

    static unsigned long last_print_time = 0;
    const unsigned long PRINT_INTERVAL_MS = 20;

    if (millis() - last_print_time >= PRINT_INTERVAL_MS) {
        
        // Timeout
        noInterrupts();
        double last_pulse_A = tiempo_A;
        double last_pulse_B = tiempo_B;
        interrupts();
        
        if ((micros() - last_pulse_A) > 100000) {
            if (control_voltage_A == 0.0 || (micros() - last_pulse_A) > 500000) {
                velangf_A = 0.0;
            }
        }
        
        if ((micros() - last_pulse_B) > 100000) {
            if (control_voltage_B == 0.0 || (micros() - last_pulse_B) > 500000) {
                velangf_B = 0.0;
            }
        }

        // Calcular tiempo transcurrido en MILISEGUNDOS
        if (startTime == 0) {
            elapsedTime = 0.0;
        } else {
            elapsedTime = (millis() - startTime);  // En milisegundos
        }
        
        // IMPRIMIR EN FORMATO MATLAB SOLO SI HAY MOTOR ACTIVO
        if (motor_activo == 'A') {
            // Formato: tiempo_ms  velocidad_abs  voltaje
            Serial.print(elapsedTime, 2);
            Serial.print("  ");
            Serial.print(abs(velangf_A), 2);
            Serial.print("  ");
            Serial.println(control_voltage_A, 1);
        } 
        else if (motor_activo == 'B') {
            Serial.print(elapsedTime, 2);
            Serial.print("  ");
            Serial.print(abs(velangf_B), 2);
            Serial.print("  ");
            Serial.println(control_voltage_B, 1);
        }
        
        last_print_time = millis();
    }
}