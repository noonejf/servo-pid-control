#include <Arduino.h>
#include <math.h>

// ============================================================================
// PARÁMETROS DEL ROBOT
// ============================================================================
const double RADIO_RUEDA = 0.065/2;
const double DISTANCIA_RUEDAS = 0.164;
const double Resolucion = 330.0;

// Parámetro del punto de control (como en MATLAB)
const double PUNTO_CONTROL_A = 0.072;  // 72mm adelante del centro

// TIEMPO DE ESPERA ANTES DE INICIAR (segundos)
const int TIEMPO_ESPERA = 5;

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

// GANANCIAS DEL CONTROLADOR DE TRAYECTORIA (como en MATLAB)
const double Tes = 3.0;
const double K1 = 4.0 / Tes;  // 1.333
const double K2 = 4.0 / Tes;  // 1.333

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

// ============================================================================
// VARIABLES DE TRAYECTORIA
// ============================================================================
bool moviendo = false;
bool terminado = false;
unsigned long tiempo_inicio = 0;
double tiempo_trayectoria = 0.0;

// Odometría del centro del robot (x_c, y_c)
double x_c = 0.0;
double y_c = 0.0;
double phi = 0.0;  // Orientación
long pulsos_A_anterior = 0;
long pulsos_B_anterior = 0;

// Trayectoria deseada
double xd = 0.0;
double yd = 0.0;
double xdp = 0.0;
double ydp = 0.0;

// ============================================================================
// FUNCIÓN PARA APAGAR MOTORES COMPLETAMENTE
// ============================================================================
void apagarMotores() {
    digitalWrite(STBY, LOW);  // Desactivar driver
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    ledcWrite(PWM_CHANNEL_A, 0);
    ledcWrite(PWM_CHANNEL_B, 0);
    
    // Resetear variables de control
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
// GENERADOR DE TRAYECTORIA (igual que MATLAB)
// ============================================================================
void generarTrayectoria(double t) {
    double v1 = 0.2;
    double dist1 = 1.0;
    double t1 = dist1 / v1;
    
    double v2 = 0.2;
    double R2 = 0.3;
    double longitud_arco2 = R2 * (3.0 * PI / 2.0);
    double t2 = longitud_arco2 / v2;
    double w2 = v2 / R2;
    double xc2 = 1.0;
    double yc2 = 0.3;
    
    double v3 = 0.1;
    double R3 = 0.1;
    double longitud_arco3 = R3 * (PI / 2.0);
    double t3 = longitud_arco3 / v3;
    double w3 = v3 / R3;
    double xc3 = 0.6;
    double yc3 = 0.3;
    
    double v4 = 0.2;
    double t4 = 0.2 / v4;
    double xd04 = 0.6;
    double yd04 = 0.2;
    
    double v5 = 0.1;
    double R5 = 0.1;
    double longitud_arco5 = R5 * (PI / 2.0);
    double t5 = longitud_arco5 / v5;
    double w5 = v5 / R5;
    double xc5 = 0.4;
    double yc5 = 0.3;
    
    double v6 = 0.2;
    double R6 = 0.3;
    double longitud_arco6 = R6 * (3.0 * PI / 2.0);
    double t6 = longitud_arco6 / v6;
    double w6 = v6 / R6;
    double xc6 = 0.0;
    double yc6 = 0.3;
    
    double T1 = t1;
    double T2 = t1 + t2;
    double T3 = t1 + t2 + t3;
    double T4 = t1 + t2 + t3 + t4;
    double T5 = t1 + t2 + t3 + t4 + t5;
    double T6 = t1 + t2 + t3 + t4 + t5 + t6;
    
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
        double theta = 0 - w3 * dt;
        
        xd = xc3 + R3 * cos(theta);
        yd = yc3 + R3 * sin(theta);
        xdp = v3 * sin(theta);
        ydp = -v3 * cos(theta);
    }
    else if (t >= T3 && t < T4) {
        double dt = t - T3;
        xd = xd04 - v4 * dt;
        yd = yd04;
        xdp = -v4;
        ydp = 0;
    }
    else if (t >= T4 && t < T5) {
        double dt = t - T4;
        double theta = -PI/2.0 - w5 * dt;
        
        xd = xc5 + R5 * cos(theta);
        yd = yc5 + R5 * sin(theta);
        xdp = v5 * sin(theta);
        ydp = -v5 * cos(theta);
    }
    else if (t >= T5 && t < T6) {
        double dt = t - T5;
        double theta = 0 + w6 * dt;
        
        xd = xc6 + R6 * cos(theta);
        yd = yc6 + R6 * sin(theta);
        xdp = -v6 * sin(theta);
        ydp = v6 * cos(theta);
    }
    else {
        xd = 0.0;
        yd = 0.0;
        xdp = 0.0;
        ydp = 0.0;
    }
}

// ============================================================================
// CONTROLADOR DE TRAYECTORIA (como en MATLAB)
// ============================================================================
void calcularControlTrayectoria(double &U_ref, double &W_ref) {
    // Calcular posición del punto de control
    double x = x_c + PUNTO_CONTROL_A * cos(phi);
    double y = y_c + PUNTO_CONTROL_A * sin(phi);
    
    // Errores
    double xe = xd - x;
    double ye = yd - y;
    
    // Variables auxiliares
    double av1 = K1 * xe + xdp;
    double av2 = K2 * ye + ydp;
    
    // Control (igual que MATLAB)
    double cos_phi = cos(phi);
    double sin_phi = sin(phi);
    
    U_ref = cos_phi * av1 + sin_phi * av2;
    W_ref = -sin_phi / PUNTO_CONTROL_A * av1 + cos_phi / PUNTO_CONTROL_A * av2;
}

// ============================================================================
// CINEMÁTICA INVERSA (como en MATLAB)
// ============================================================================
void cinematicaInversa(double U_ref, double W_ref) {
    // Conversión a velocidades de ruedas [rad/s]
    double wd_ref = (U_ref * 2.0 / RADIO_RUEDA + W_ref * DISTANCIA_RUEDAS / RADIO_RUEDA) / 2.0;
    double wi_ref = (U_ref * 2.0 / RADIO_RUEDA - W_ref * DISTANCIA_RUEDAS / RADIO_RUEDA) / 2.0;
    
    // Convertir a grados/s
    setpoint_A = wd_ref * (180.0 / PI);
    setpoint_B = -wi_ref * (180.0 / PI);
    
    // Limitar
    setpoint_A = constrain(setpoint_A, -600.0, 600.0);
    setpoint_B = constrain(setpoint_B, -600.0, 600.0);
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
    
    // APAGAR TODO ANTES DE EMPEZAR
    apagarMotores();
    
    attachInterrupt(digitalPinToInterrupt(M1A), ISR_MOTOR_A, RISING);
    attachInterrupt(digitalPinToInterrupt(M2A), ISR_MOTOR_B, RISING);
    
    tiempo_A = micros();
    tiempo_B = micros();
    
    Serial.println("\n========================================");
    Serial.println("CONTROL DE TRAYECTORIA AUTOMATICO");
    Serial.println("========================================");
    Serial.print("Esperando ");
    Serial.print(TIEMPO_ESPERA);
    Serial.println(" segundos para iniciar...");
    
    // CUENTA REGRESIVA - MOTORES APAGADOS
    for (int i = TIEMPO_ESPERA; i > 0; i--) {
        Serial.print(i);
        Serial.println("...");
        delay(1000);
    }
    
    // INICIAR AUTOMATICAMENTE
    pulsos_A = 0;
    pulsos_B = 0;
    pulsos_A_anterior = 0;
    pulsos_B_anterior = 0;
    x_c = 0.0;
    y_c = 0.0;
    phi = 0.0;
    tiempo_inicio = millis();
    moviendo = true;
    terminado = false;
    
    // AHORA SI ACTIVAR MOTORES
    digitalWrite(STBY, HIGH);
    
    Serial.println("\n¡INICIANDO TRAYECTORIA!");
    Serial.println("========================================\n");
}

// ============================================================================
// LOOP
// ============================================================================
void loop() {
    static unsigned long last_control = 0;
    
    // Si ya terminó, no hacer nada más
    if (terminado) {
        return;
    }
    
    if (millis() - last_control >= 20) {
        last_control = millis();
        
        actualizarOdometria();
        
        if (moviendo) {
            tiempo_trayectoria = (millis() - tiempo_inicio) / 1000.0;
            
            generarTrayectoria(tiempo_trayectoria);
            
            // DETECTAR FIN DE TRAYECTORIA
            if (xdp == 0.0 && ydp == 0.0 && tiempo_trayectoria > 5.0) {
                moviendo = false;
                terminado = true;
                
                // APAGAR TODO COMPLETAMENTE
                apagarMotores();
                
                Serial.println("\n¡TRAYECTORIA COMPLETADA! - MOTORES APAGADOS\n");
                return;  // Salir inmediatamente
            }
            
            double U_ref, W_ref;
            calcularControlTrayectoria(U_ref, W_ref);
            cinematicaInversa(U_ref, W_ref);
        }
        
        noInterrupts();
        double last_A = tiempo_A;
        double last_B = tiempo_B;
        interrupts();
        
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
        
        env_volt_A(control_voltage_A);
        env_volt_B(control_voltage_B);
        
        // DEBUG
        static unsigned long last_print = 0;
        if (millis() - last_print > 200 && moviendo) {
            last_print = millis();
            
            double x = x_c + PUNTO_CONTROL_A * cos(phi);
            double y = y_c + PUNTO_CONTROL_A * sin(phi);
            
            Serial.print(tiempo_trayectoria, 3);
            Serial.print(",");
            Serial.print(x, 4);
            Serial.print(",");
            Serial.print(y, 4);
            Serial.print(",");
            Serial.print(phi * 180.0 / PI, 2);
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