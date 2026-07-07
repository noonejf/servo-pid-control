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
long pulsos_inicio_giro_A = 0;
long pulsos_inicio_giro_B = 0;

#define PWM_CHANNEL_A 0
#define PWM_CHANNEL_B 1
#define PWM_FREQ 20000
#define PWM_RESOLUTION 10
#define MAX_DUTY 1023

// ============================================================================
// VARIABLES DE TRAYECTORIA
// ============================================================================
bool moviendo = false;
unsigned long tiempo_inicio = 0;
int tramo_actual = 0; // 0=parado, 1=linea recta, 2=giro

// TRAMO 1: Línea recta
const double DISTANCIA_OBJETIVO = 1.0;

// TRAMO 2: Arco circular
const double v2 = 0.2;           // velocidad lineal del robot [m/s]
const double R2 = 0.3;           // radio del arco [m]
const double longitud_arco2 = R2 * (3.0 * PI / 2.0);  // longitud del arco

// Variables de odometría simple
double x_robot = 0.0;
double y_robot = 0.0;
double theta_robot = 0.0;
long pulsos_A_anterior = 0;
long pulsos_B_anterior = 0;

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
// ODOMETRÍA SIMPLE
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
    double delta_theta = (dist_A - dist_B) / DISTANCIA_RUEDAS;
    
    x_robot += dist_centro * cos(theta_robot + delta_theta / 2.0);
    y_robot += dist_centro * sin(theta_robot + delta_theta / 2.0);
    theta_robot += delta_theta;
    
    while (theta_robot > PI) theta_robot -= 2.0 * PI;
    while (theta_robot < -PI) theta_robot += 2.0 * PI;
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
    Serial.println("TEST: LÍNEA RECTA + GIRO");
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
            pulsos_A_anterior = 0;
            pulsos_B_anterior = 0;
            x_robot = 0.0;
            y_robot = 0.0;
            theta_robot = 0.0;
            tiempo_inicio = millis();
            moviendo = true;
            tramo_actual = 1;
            
            // Velocidades para línea recta
            setpoint_A = 353.0;
            setpoint_B = -353.0;
            
            Serial.println("Iniciando TRAMO 1: Línea recta...");
        }
        else if (cmd == "STOP") {
            moviendo = false;
            tramo_actual = 0;
            setpoint_A = 0;
            setpoint_B = 0;
            Serial.println("Detenido");
        }
        else if (cmd == "RESET") {
            pulsos_A = 0;
            pulsos_B = 0;
            x_robot = 0.0;
            y_robot = 0.0;
            theta_robot = 0.0;
            Serial.println("Reset");
        }
    }
    
    if (millis() - last_control >= 20) {
        last_control = millis();
        
        // Actualizar odometría
        actualizarOdometria();
        
        noInterrupts();
        long pA = pulsos_A;
        long pB = pulsos_B;
        double last_A = tiempo_A;
        double last_B = tiempo_B;
        interrupts();
        
        // Calcular distancia total
        double dist_A = (pA / Resolucion) * (2.0 * PI * RADIO_RUEDA);
        double dist_B = (pB / Resolucion) * (2.0 * PI * RADIO_RUEDA);
        double distancia_total = (abs(dist_A) + abs(dist_B)) / 2.0;
        
        // ====== MÁQUINA DE ESTADOS ======
        if (moviendo) {
            if (tramo_actual == 1) {
                // TRAMO 1: Línea recta hasta 1 metro
                if (distancia_total >= DISTANCIA_OBJETIVO) {
                    Serial.println("\n¡Línea recta completada!");
                    Serial.println("Iniciando TRAMO 2: Giro...\n");
                    
                    // Guardar posición actual de encoders
                    pulsos_inicio_giro_A = pA;
                    pulsos_inicio_giro_B = pB;
                    
                    // Cambiar a tramo 2
                    tramo_actual = 2;
                    
                    // Calcular velocidades para el giro
                    // v = velocidad lineal, R = radio, L = distancia entre ruedas
                    // Para robot diferencial:
                    // omega = v / R (velocidad angular del robot)
                    // vel_rueda_derecha = (v + omega*L/2) / r
                    // vel_rueda_izquierda = (v - omega*L/2) / r
                    
                    double omega_robot = v2 / R2;  // velocidad angular [rad/s]
                    
                    // Velocidades lineales de cada rueda
                    double v_derecha = v2 + omega_robot * DISTANCIA_RUEDAS / 2.0;
                    double v_izquierda = v2 - omega_robot * DISTANCIA_RUEDAS / 2.0;
                    
                    // Convertir a velocidad angular de cada rueda [rad/s]
                    double omega_derecha = v_derecha / RADIO_RUEDA;
                    double omega_izquierda = v_izquierda / RADIO_RUEDA;
                    
                    // Convertir a grados/s (lo que usa el PID)
                    setpoint_A = omega_derecha * (180.0 / PI);
                    setpoint_B = -omega_izquierda * (180.0 / PI);  // negativo por montaje
                }
            }
            else if (tramo_actual == 2) {
                // TRAMO 2: Giro circular
                // Calcular cuánto hemos girado
                long pulsos_giro_A = pA - pulsos_inicio_giro_A;
                long pulsos_giro_B = pB - pulsos_inicio_giro_B;
                
                double dist_giro_A = (pulsos_giro_A / Resolucion) * (2.0 * PI * RADIO_RUEDA);
                double dist_giro_B = (pulsos_giro_B / Resolucion) * (2.0 * PI * RADIO_RUEDA);
                double dist_giro = (abs(dist_giro_A) + abs(dist_giro_B)) / 2.0;
                
                // Verificar si completamos el arco
                if (dist_giro >= longitud_arco2) {
                    moviendo = false;
                    tramo_actual = 0;
                    setpoint_A = 0;
                    setpoint_B = 0;
                    Serial.println("\n¡TRAYECTORIA COMPLETA!\n");
                }
            }
        }
        
        // Timeout encoders
        if ((micros() - last_A) > 500000) velangf_A = 0.0;
        if ((micros() - last_B) > 500000) velangf_B = 0.0;
        
        // Calcular PID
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
        
        // Aplicar voltajes
        digitalWrite(STBY, HIGH);
        env_volt_A(control_voltage_A);
        env_volt_B(control_voltage_B);
        
        // Debug (mismo formato que antes)
        static unsigned long last_print = 0;
        if (millis() - last_print > 200 && moviendo) {
            last_print = millis();
            
            double t = (millis() - tiempo_inicio) / 1000.0;
            double xd = x_robot;  // simplificado
            double yd = y_robot;  // simplificado
            
            Serial.print(t, 3);
            Serial.print(",");
            Serial.print(x_robot, 4);
            Serial.print(",");
            Serial.print(y_robot, 4);
            Serial.print(",");
            Serial.print(theta_robot * 180.0 / PI, 2);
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