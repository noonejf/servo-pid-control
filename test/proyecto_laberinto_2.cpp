#include <Arduino.h>
#include <math.h>
#include <NimBLEDevice.h>

//
const double RADIO_RUEDA = 0.065/2;
const double DISTANCIA_RUEDAS = 0.164;
const double Resolucion = 330.0;
const double PUNTO_CONTROL_A = 0.095;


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

double rampa_suavizado = 0.0;
const double TIEMPO_RAMPA = 0.8;  // Rampa de 0.5 segundos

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
// PARÁMETROS DE TRAYECTORIA (MODIFICABLES)
// ============================================================================
// --- DISTANCIAS RECTAS ---
const double DISTANCIA_RECTA_1 = 0.30;  
const double DISTANCIA_RECTA_2 = 0.70;  
const double DISTANCIA_RECTA_3 = 0.125;

const double DISTANCIA_INTERMEDIA_1 = 0.05; 
const double DISTANCIA_INTERMEDIA_2 = 0.02; 

// --- RADIOS DE GIRO ---
const double RADIO_GIRO_1 = 0.12;
const double RADIO_GIRO_2 = 0.03;
const double RADIO_GIRO_3 = 0.125;
const double RADIO_GIRO_4 = 0.125;

const double VELOCIDAD_LINEAL = 0.20;

// --- FACTORES DE COMPENSACIÓN (1.0 = Teórico, >1.0 = Corrección) ---
const double FACTOR_GIRO_1 = 1.00;  // Primer giro (Izq)
const double FACTOR_GIRO_2 = 1.00;  // Segundo giro (Der)
const double FACTOR_GIRO_3 = 1.1;  // Tercer giro (Der)
const double FACTOR_GIRO_4 = 1.15;  // Cuarto giro (Izq)

// ============================================================================
// GENERADOR DE TRAYECTORIA - CON TRAMOS INTERMEDIOS
// ============================================================================
void generarTrayectoria(double t) {
    // ------------------------------------------------------------------------
    // CÁLCULO DE ANCLAJES (GEOMETRÍA DINÁMICA)
    // ------------------------------------------------------------------------
    
    // --- TRAMO 1: Recta Inicial ---
    double v1 = VELOCIDAD_LINEAL;
    double t1 = DISTANCIA_RECTA_1 / v1;


    // --- TRAMO 2: Giro Izquierda ---
    double v2 = VELOCIDAD_LINEAL;
    double R2 = RADIO_GIRO_1;
    double arco2 = R2 * PI * FACTOR_GIRO_1;
    double t2 = arco2 / v2;
    double w2 = v2 / R2;
    // Anclaje T2:
    double xc2 = DISTANCIA_RECTA_1; 
    double yc2 = R2; 
    double ang_inicio_2 = -PI/2.0; // En coordenadas polares del círculo
    double ang_fin_2 = ang_inicio_2 + (PI * FACTOR_GIRO_1);
    
    // Calcular dónde termina EXACTAMENTE el giro 2 (x, y, y ángulo tangente)
    double x_fin_2 = xc2 + R2 * cos(ang_fin_2);
    double y_fin_2 = yc2 + R2 * sin(ang_fin_2);
    double theta_salida_2 = ang_fin_2 + PI/2.0; // Tangente al círculo

    // --- TRAMO 3 (NUEVO): Intermedio Recto ---
    double v3 = VELOCIDAD_LINEAL;
    double dist3 = DISTANCIA_INTERMEDIA_1;
    double t3 = dist3 / v3;

    double x_fin_3 = x_fin_2 + dist3 * cos(theta_salida_2);
    double y_fin_3 = y_fin_2 + dist3 * sin(theta_salida_2);

    // --- TRAMO 4: Giro Derecha ---
    double v4 = VELOCIDAD_LINEAL;
    double R4 = RADIO_GIRO_2;
    double arco4 = R4 * PI * FACTOR_GIRO_2;
    double t4 = arco4 / v4;
    double w4 = v4 / R4;
    
    double ang_centro_4 = theta_salida_2 - PI/2.0; 
    double xc4 = x_fin_3 + R4 * cos(ang_centro_4);
    double yc4 = y_fin_3 + R4 * sin(ang_centro_4);
    
    double ang_inicio_4 = atan2(y_fin_3 - yc4, x_fin_3 - xc4);
    double ang_fin_4 = ang_inicio_4 - (PI * FACTOR_GIRO_2); // Restamos porque es giro Der
    
    double x_fin_4 = xc4 + R4 * cos(ang_fin_4);
    double y_fin_4 = yc4 + R4 * sin(ang_fin_4);
    double theta_salida_4 = ang_fin_4 - PI/2.0; 

    // --- TRAMO 5: Recta Larga ---
    double v5 = VELOCIDAD_LINEAL;
    double dist5 = DISTANCIA_RECTA_2;
    double t5 = dist5 / v5;
    double x_fin_5 = x_fin_4 + dist5 * cos(theta_salida_4);
    double y_fin_5 = y_fin_4 + dist5 * sin(theta_salida_4);

    // --- TRAMO 6: Giro Derecha ---
    double v6 = VELOCIDAD_LINEAL;
    double R6 = RADIO_GIRO_3;
    double arco6 = R6 * PI * FACTOR_GIRO_3;
    double t6 = arco6 / v6;
    double w6 = v6 / R6;
    
    double ang_centro_6 = theta_salida_4 - PI/2.0;
    double xc6 = x_fin_5 + R6 * cos(ang_centro_6);
    double yc6 = y_fin_5 + R6 * sin(ang_centro_6);
    double ang_inicio_6 = atan2(y_fin_5 - yc6, x_fin_5 - xc6);
    double ang_fin_6 = ang_inicio_6 - (PI * FACTOR_GIRO_3);

    double x_fin_6 = xc6 + R6 * cos(ang_fin_6);
    double y_fin_6 = yc6 + R6 * sin(ang_fin_6);
    double theta_salida_6 = ang_fin_6 - PI/2.0;

    // --- TRAMO 7 (NUEVO): Intermedio Recto ---
    double v7 = VELOCIDAD_LINEAL;
    double dist7 = DISTANCIA_INTERMEDIA_2;
    double t7 = dist7 / v7;
    double x_fin_7 = x_fin_6 + dist7 * cos(theta_salida_6);
    double y_fin_7 = y_fin_6 + dist7 * sin(theta_salida_6);

    // --- TRAMO 8: Giro Izquierda (90 grados) ---
    double v8 = VELOCIDAD_LINEAL;
    double R8 = RADIO_GIRO_4;
    double arco8 = R8 * (PI / 2.0) * FACTOR_GIRO_4;
    double t8 = arco8 / v8;
    double w8 = v8 / R8;
    // Centro a la izquierda (+90 grados de la velocidad actual)
    double ang_centro_8 = theta_salida_6 + PI/2.0;
    double xc8 = x_fin_7 + R8 * cos(ang_centro_8);
    double yc8 = y_fin_7 + R8 * sin(ang_centro_8);
    double ang_inicio_8 = atan2(y_fin_7 - yc8, x_fin_7 - xc8);
    double ang_fin_8 = ang_inicio_8 + ((PI/2.0) * FACTOR_GIRO_4); // Sumamos (Izq)

    double x_fin_8 = xc8 + R8 * cos(ang_fin_8);
    double y_fin_8 = yc8 + R8 * sin(ang_fin_8);
    double theta_salida_8 = ang_fin_8 + PI/2.0;

    // --- TRAMO 9: Recta Final ---
    double v9 = VELOCIDAD_LINEAL;
    double dist9 = DISTANCIA_RECTA_3;
    double t9 = dist9 / v9;

    // --- TIEMPOS ACUMULADOS ---
    double T1 = t1;
    double T2 = T1 + t2;
    double T3 = T2 + t3; // Fin intermedio 1
    double T4 = T3 + t4;
    double T5 = T4 + t5;
    double T6 = T5 + t6;
    double T7 = T6 + t7; // Fin intermedio 2
    double T8 = T7 + t8;
    double T9 = T8 + t9;

    // ------------------------------------------------------------------------
    // LÓGICA DE SELECCIÓN DE TRAMO
    // ------------------------------------------------------------------------
    if (t >= 0 && t < T1) {
        // SEGMENTO 1: Recta Inicial
        xd = v1 * t;
        yd = 0;
        xdp = v1;
        ydp = 0;
    }
    else if (t >= T1 && t < T2) {
        // SEGMENTO 2: Giro IZQUIERDA
        double dt = t - T1;
        double theta = ang_inicio_2 + w2 * dt;
        xd = xc2 + R2 * cos(theta);
        yd = yc2 + R2 * sin(theta);
        xdp = -v2 * sin(theta);
        ydp = v2 * cos(theta);
    }
    else if (t >= T2 && t < T3) {
        // SEGMENTO 3 (NUEVO): Recta Intermedia
        double dt = t - T2;
        // Se mueve desde el fin del tramo 2 con su ángulo de salida
        xd = x_fin_2 + v3 * dt * cos(theta_salida_2);
        yd = y_fin_2 + v3 * dt * sin(theta_salida_2);
        xdp = v3 * cos(theta_salida_2);
        ydp = v3 * sin(theta_salida_2);
    }
    else if (t >= T3 && t < T4) {
        // SEGMENTO 4: Giro DERECHA
        double dt = t - T3;
        double theta = ang_inicio_4 - w4 * dt; // Restamos omega por ser derecha
        xd = xc4 + R4 * cos(theta);
        yd = yc4 + R4 * sin(theta);
        // Derivadas para giro derecha (horario)
        xdp = v4 * sin(theta);  // Ojo a los signos en giro horario
        ydp = -v4 * cos(theta);
    }
    else if (t >= T4 && t < T5) {
        // SEGMENTO 5: Recta Larga
        double dt = t - T4;
        xd = x_fin_4 + v5 * dt * cos(theta_salida_4);
        yd = y_fin_4 + v5 * dt * sin(theta_salida_4);
        xdp = v5 * cos(theta_salida_4);
        ydp = v5 * sin(theta_salida_4);
    }
    else if (t >= T5 && t < T6) {
        // SEGMENTO 6: Giro DERECHA
        double dt = t - T5;
        double theta = ang_inicio_6 - w6 * dt;
        xd = xc6 + R6 * cos(theta);
        yd = yc6 + R6 * sin(theta);
        xdp = v6 * sin(theta);
        ydp = -v6 * cos(theta);
    }
    else if (t >= T6 && t < T7) {
        // SEGMENTO 7 (NUEVO): Recta Intermedia
        double dt = t - T6;
        xd = x_fin_6 + v7 * dt * cos(theta_salida_6);
        yd = y_fin_6 + v7 * dt * sin(theta_salida_6);
        xdp = v7 * cos(theta_salida_6);
        ydp = v7 * sin(theta_salida_6);
    }
    else if (t >= T7 && t < T8) {
        // SEGMENTO 8: Giro IZQUIERDA
        double dt = t - T7;
        double theta = ang_inicio_8 + w8 * dt; // Sumamos omega por ser izquierda
        xd = xc8 + R8 * cos(theta);
        yd = yc8 + R8 * sin(theta);
        xdp = -v8 * sin(theta);
        ydp = v8 * cos(theta);
    }
    else if (t >= T8 && t < T9) {
        // SEGMENTO 9: Recta Final
        double dt = t - T8;
        xd = x_fin_8 + v9 * dt * cos(theta_salida_8);
        yd = y_fin_8 + v9 * dt * sin(theta_salida_8);
        xdp = v9 * cos(theta_salida_8);
        ydp = v9 * sin(theta_salida_8);
    }
    else {
        // FIN
        double dt_final = t9; // Posición final estática
        xd = x_fin_8 + v9 * dt_final * cos(theta_salida_8);
        yd = y_fin_8 + v9 * dt_final * sin(theta_salida_8);
        xdp = 0.0;
        ydp = 0.0;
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
        
        // ← NUEVO: Resetear variables del PID y control
        integral_A = 0.0;
        integral_B = 0.0;
        error_anterior_A = 0.0;
        error_anterior_B = 0.0;
        control_voltage_A = 0.0;
        control_voltage_B = 0.0;
        setpoint_A = 0.0;
        setpoint_B = 0.0;
        
        // ← NUEVO: Limpiar velocidades filtradas de encoders
        velangf_A = 0.0;
        velangf_B = 0.0;
        vel_1_A = 0.0;
        vel_2_A = 0.0;
        vel_1_B = 0.0;
        vel_2_B = 0.0;
        
        // ← NUEVO: Pequeño delay antes de activar motores
        delay(50);  // 50ms de espera
        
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
        
        // ← NUEVO: Resetear variables del PID al continuar
        integral_A = 0.0;
        integral_B = 0.0;
        error_anterior_A = 0.0;
        error_anterior_B = 0.0;
        
        delay(50);  // 50ms de espera
        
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
                // ← NUEVO: Rampa de aceleración suave (soft-start)
                if (tiempo_trayectoria < TIEMPO_RAMPA) {
                    rampa_suavizado = tiempo_trayectoria / TIEMPO_RAMPA;  // De 0 a 1
                    rampa_suavizado = rampa_suavizado * rampa_suavizado;  // Curva suave (cuadrática)
                } else {
                    rampa_suavizado = 1.0;  // Velocidad completa después de la rampa
                }
                
                double U_ref, W_ref;
                calcularControlTrayectoria(U_ref, W_ref);
                
                // ← NUEVO: Aplicar suavizado a las referencias
                U_ref *= rampa_suavizado;
                W_ref *= rampa_suavizado;
                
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