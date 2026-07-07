#include <Arduino.h>

// --- Pines del ESP32 ---
#define IN1 26
#define IN2 27
#define PWMA 25
#define BIN1 12
#define BIN2 13
#define PWMB 14
#define STBY 33

// Encoders CORREGIDOS
#define M1A 35      // Motor A - Canal A
#define M1B 34      // Motor A - Canal B
#define M2A 18      // Motor B - Canal A
#define M2B 19      // Motor B - Canal B

// --- Constantes ---
const double Resolucion = 1280; 
const double VMAX_CONTROL = 3.0;

// --- GANANCIAS PID MOTOR A  ---
const double Kp_A = 0.0090;
const double Ki_A = 0.0337;  
const double Kd_A = 0.0000;

// --- GANANCIAS PID MOTOR B  ---
const double Kp_B = 0.0086;
const double Ki_B = 0.0324;  
const double Kd_B = 0.0000;

const double PID_SAMPLE_TIME_S = 0.020; // 20ms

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

unsigned long startTime = 0;

// --- ISR Motor A ---
void IRAM_ATTR ISR_MOTOR_A() { 
    double periodo = micros() - tiempo_A;
    tiempo_A = micros();

    if (digitalRead(M1B) == LOW) {
        velang_A = 360.0 / (periodo * 0.000001 * Resolucion);
    } else {
        velang_A = -360.0 / (periodo * 0.000001 * Resolucion);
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

// --- ISR Motor B ---
void IRAM_ATTR ISR_MOTOR_B() { 
    double periodo = micros() - tiempo_B;
    tiempo_B = micros();

    if (digitalRead(M2B) == LOW) {
        velang_B = 360.0 / (periodo * 0.000001 * Resolucion);
    } else {
        velang_B = -360.0 / (periodo * 0.000001 * Resolucion);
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
    
    // *** DIRECCIÓN INVERTIDA PARA MOTOR A ***
    if (vmotor > 0) {
        digitalWrite(IN1, HIGH);   // ← CAMBIÓ (antes era LOW)
        digitalWrite(IN2, LOW);    // ← CAMBIÓ (antes era HIGH)
    } else {
        digitalWrite(IN1, LOW);    // ← CAMBIÓ (antes era HIGH)
        digitalWrite(IN2, HIGH);   // ← CAMBIÓ (antes era LOW)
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

// --- Comandos Serie (CORREGIDO) ---
void check_serial_command() {
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        
        if (cmd == "P" || cmd == "p") {
            setpoint_A = 0.0;
            setpoint_B = 0.0;
            integral_A = 0.0;
            integral_B = 0.0;
            error_anterior_A = 0.0;
            error_anterior_B = 0.0;
            Serial.println("% === MOTORES DETENIDOS ===");
        }
        else if (cmd.startsWith("A") || cmd.startsWith("a")) {
            int valor = cmd.substring(1).toInt();
            setpoint_A = valor;
            
            // RESETEAR INTEGRAL AL CAMBIAR SETPOINT
            integral_A = 0.0;
            error_anterior_A = 0.0;
            
            if (startTime == 0) startTime = millis();
            Serial.print("% Motor A: Setpoint = ");
            Serial.println(setpoint_A);
        }
        else if (cmd.startsWith("B") || cmd.startsWith("b")) {
            int valor = cmd.substring(1).toInt();
            setpoint_B = valor;
            
            // RESETEAR INTEGRAL AL CAMBIAR SETPOINT
            integral_B = 0.0;
            error_anterior_B = 0.0;
            
            if (startTime == 0) startTime = millis();
            Serial.print("% Motor B: Setpoint = ");
            Serial.println(setpoint_B);
        }
        else if (cmd == "D" || cmd == "d") {
            setpoint_A = 200.0;
            setpoint_B = 200.0;
            
            // RESETEAR INTEGRALES
            integral_A = 0.0;
            integral_B = 0.0;
            error_anterior_A = 0.0;
            error_anterior_B = 0.0;
            
            if (startTime == 0) startTime = millis();
            Serial.println("% Ambos motores: 200 deg/s");
        }
    }
}

// --- PID Motor A (CORREGIDO CON ANTI-WINDUP CONDICIONAL) ---
void calcular_PID_A() {
    double error = setpoint_A - velangf_A;
    
    double P_out = Kp_A * error;
    
    // Anti-windup condicional: solo acumular si NO estamos saturados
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

// --- PID Motor B (CORREGIDO CON ANTI-WINDUP CONDICIONAL) ---
void calcular_PID_B() {
    double error = setpoint_B - velangf_B;
    
    double P_out = Kp_B * error;
    
    // Anti-windup condicional: solo acumular si NO estamos saturados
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

void setup() {
    Serial.begin(115200);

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

    Serial.println("% =======================================================");
    Serial.println("% CONTROL PID DUAL - MOTORES A Y B (CORREGIDO)");
    Serial.println("% =======================================================");
    Serial.println("% Comandos:");
    Serial.println("%   'A 150' - Motor A a 150 deg/s");
    Serial.println("%   'B 150' - Motor B a 150 deg/s");
    Serial.println("%   'D'     - Ambos a 200 deg/s");
    Serial.println("%   'P'     - Detener");
    Serial.println("% =======================================================\n");
}

void loop() {
    check_serial_command();

    static unsigned long last_control_time = 0;
    const unsigned long CONTROL_INTERVAL_MS = 20;

    if (millis() - last_control_time >= CONTROL_INTERVAL_MS) {
        last_control_time = millis();
        
        // Timeout Motor A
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

        // Tiempo transcurrido
        double elapsedTime = (startTime == 0) ? 0.0 : (millis() - startTime) / 1000.0;
        
        // Imprimir
        Serial.print(elapsedTime, 2);
        Serial.print("  SetA: ");
        Serial.print(setpoint_A, 0);
        Serial.print("  VelA: ");
        Serial.print(abs(velangf_A), 2);
        Serial.print("  IntA: ");
        Serial.print(integral_A, 4);
        double error_A = setpoint_A - velangf_A;
        Serial.print("  ErrorA: ");
        Serial.print(error_A, 2);
        Serial.print("  SetB: ");
        Serial.print(setpoint_B, 0);
        Serial.print("  VelB: ");
        Serial.print(abs(velangf_B), 2);
        Serial.print("  IntB: ");
        Serial.print(integral_B, 4);
        Serial.print("  VA: ");
        Serial.print(control_voltage_A, 2);
        Serial.print("  VB: ");
        Serial.println(control_voltage_B, 2);
    }
}