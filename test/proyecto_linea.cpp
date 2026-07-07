#include <Arduino.h>
#include <math.h>

// ============================================================================
// PARÁMETROS DEL ROBOT
// ============================================================================
const double RADIO_RUEDA = 0.065/2;
const double DISTANCIA_RUEDAS = 0.164;
const double Resolucion = 330.0;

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
// CONSTANTES
// ============================================================================
const double VMAX_CONTROL = 3.0;
const double PID_SAMPLE_TIME_S = 0.020;

const double Kp_A = 0.0090;
const double Ki_A = 0.0337;
const double Kd_A = 0.0000;

const double Kp_B = 0.0086;
const double Ki_B = 0.0324;
const double Kd_B = 0.0000;

// ============================================================================
// VARIABLES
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

#define PWM_CHANNEL_A 0
#define PWM_CHANNEL_B 1
#define PWM_FREQ 20000
#define PWM_RESOLUTION 10
#define MAX_DUTY 1023

bool moviendo = false;
unsigned long tiempo_inicio = 0;
const double DISTANCIA_OBJETIVO = 1.0;

// ============================================================================
// ISR ENCODERS
// ============================================================================
void IRAM_ATTR ISR_MOTOR_A() {
    double periodo = micros() - tiempo_A;
    tiempo_A = micros();
    
    if (digitalRead(M1B) == LOW) {
        velang_A = 360.0 / (periodo * 0.000001 * Resolucion);
        pulsos_A++;
    } else {
        velang_A = -360.0 / (periodo * 0.000001 * Resolucion);
        pulsos_A--;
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
    double periodo = micros() - tiempo_B;
    tiempo_B = micros();
    
    if (digitalRead(M2B) == LOW) {
        velang_B = 360.0 / (periodo * 0.000001 * Resolucion);
        pulsos_B++;
    } else {
        velang_B = -360.0 / (periodo * 0.000001 * Resolucion);
        pulsos_B--;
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
// SETUP
// ============================================================================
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
    
    delay(2000);
    
    Serial.println("\n========================================");
    Serial.println("TEST: 1 METRO EN LÍNEA RECTA");
    Serial.println("========================================");
    Serial.println("Comandos: START | STOP | RESET");
    Serial.println("========================================\n");
}

// ============================================================================
// LOOP
// ============================================================================
void loop() {
    static unsigned long last_control = 0;
    
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        cmd.toUpperCase();
        
        if (cmd == "START") {
            pulsos_A = 0;
            pulsos_B = 0;
            tiempo_inicio = millis();
            moviendo = true;
            
            setpoint_A = 100.0;
            setpoint_B = -100.0;
            
            Serial.println("Iniciando...");
        }
        else if (cmd == "STOP") {
            moviendo = false;
            setpoint_A = 0;
            setpoint_B = 0;
            Serial.println("Detenido");
        }
        else if (cmd == "RESET") {
            pulsos_A = 0;
            pulsos_B = 0;
            Serial.println("Reset");
        }
    }
    
    if (millis() - last_control >= 20) {
        last_control = millis();
        
        noInterrupts();
        long pA = pulsos_A;
        long pB = pulsos_B;
        double last_A = tiempo_A;
        double last_B = tiempo_B;
        interrupts();
        
        double dist_A = (pA / Resolucion) * (2.0 * PI * RADIO_RUEDA);
        double dist_B = (pB / Resolucion) * (2.0 * PI * RADIO_RUEDA);
        double distancia = (abs(dist_A) + abs(dist_B)) / 2.0;
        
        if (moviendo && distancia >= DISTANCIA_OBJETIVO) {
            moviendo = false;
            setpoint_A = 0;
            setpoint_B = 0;
            Serial.print("\nObjetivo alcanzado: ");
            Serial.print(distancia, 3);
            Serial.println(" m\n");
        }
        
        if ((micros() - last_A) > 500000) velangf_A = 0.0;
        if ((micros() - last_B) > 500000) velangf_B = 0.0;
        
        if (setpoint_A != 0.0 || velangf_A != 0.0) {
            calcular_PID_A();
        } else {
            control_voltage_A = 0.0;
            integral_A = 0.0;
        }
        
        if (setpoint_B != 0.0 || velangf_B != 0.0) {
            calcular_PID_B();
        } else {
            control_voltage_B = 0.0;
            integral_B = 0.0;
        }
        
        digitalWrite(STBY, HIGH);
        env_volt_A(control_voltage_A);
        env_volt_B(control_voltage_B);
        
        static unsigned long last_print = 0;
        if (millis() - last_print > 200 && moviendo) {
            last_print = millis();
            
            double t = (millis() - tiempo_inicio) / 1000.0;
            double x = distancia;
            double y = 0.0;
            double theta = 0.0;
            double xd = min(distancia + 0.1, DISTANCIA_OBJETIVO);
            double yd = 0.0;
            
            Serial.print(t, 3);
            Serial.print(",");
            Serial.print(x, 4);
            Serial.print(",");
            Serial.print(y, 4);
            Serial.print(",");
            Serial.print(theta, 2);
            Serial.print(",");
            Serial.print(xd, 4);
            Serial.print(",");
            Serial.print(yd, 4);
            Serial.print(",");
            Serial.print(velangf_A, 1);
            Serial.print(",");
            Serial.println(velangf_B, 1);
        }
    }
}