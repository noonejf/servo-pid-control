#include <Arduino.h>

// --- Configuración de Pines del ESP32 ---
#define IN1 26      // Pin ESP32 -> Schmitt -> AI1 (Invertido)
#define IN2 27      // Pin ESP32 -> Schmitt -> AI2 (Invertido)
#define PWMA 25     // Pin ESP32 -> PWMA
#define STBY 33     // Pin ESP32 -> STBY (Habilitación General)
#define BIN1 12     // Pin ESP32 -> Schmitt -> BI1 (Invertido)
#define BIN2 13     // Pin ESP32 -> Schmitt -> BI2 (Invertido)
#define PWMB 14     // Pin ESP32 -> PWMB
#define CH_A 34     // Encoder Channel A
#define CH_B 35     // Encoder Channel B

// --- Constantes de Control y Encoder ---
const double Resolucion = 1280; 
const double VMAX_CONTROL = 3.0; 

// --- Constantes del Controlador PID (Diseño Manual) ---
const double Kp = 0.0385;
const double Ki = 0.2444;
const double Kd = 0.0012;
const double PID_SAMPLE_TIME_S = 0.020; // PID se ejecuta cada 20ms (50Hz)
const double SETPOINT_OBJETIVO = 200.0; // Velocidad deseada (deg/s)

// --- Variables del Controlador PID ---
volatile double control_voltage_A = 0.0; // Voltaje de control (Salida del PID)
double setpoint_velocidad = 0.0;       // Velocidad deseada (deg/s)
double error_anterior = 0.0;
double integral_acumulada = 0.0;

// --- Variables Globales del Encoder ---
volatile double tiempo = 0.0;         
volatile double velang = 0.0;           
volatile double velangf = 0.0;          // Velocidad filtrada (Feedback del PID)
volatile double velangfc = 0.0;         
double vel_1 = 0.0;                     
double vel_2 = 0.0;                     
int numbuffer = 0;
double velangfa = 0.0;
double velangfb = 0.0;
volatile double contador = 0.0;         
volatile double posicion = 0.0;         

// --- Variables de Tiempo de Movimiento ---
unsigned long startTime = 0; 
double elapsedTime = 0.0;    

// --- Configuración de PWM ---
#define PWM_CHANNEL_A 0     // Canal 0 para PWMA
#define PWM_CHANNEL_B 1     // Canal 1 para PWMB
#define PWM_FREQ 20000      
#define PWM_RESOLUTION 10   
#define MAX_DUTY 1023       


// --- Funciones del Encoder (sin cambios) ---
void IRAM_ATTR ISR_FUN() { 
    double periodo; 
    periodo = micros() - tiempo;
    tiempo = micros(); 

    if (digitalRead(CH_B) == LOW) { // ADELANTE
        velang = 360.0 / (periodo * 0.000001 * Resolucion);
        contador = contador + 1.0;
    } else { // ATRÁS
        velang = -360.0 / (periodo * 0.000001 * Resolucion);
        contador = contador - 1.0;
    }

    // Filtro mediana
    if (((velang < vel_1) && (velang >= vel_2)) || ((velang >= vel_1) && (velang < vel_2))) {
        velangf = velang;
    }
    if (((vel_1 < velang) && (vel_1 >= vel_2)) || ((vel_1 >= velang) && (vel_1 < vel_2))) {
        velangf = vel_1;
    }
    if (((vel_2 < velang) && (vel_2 >= vel_1)) || ((vel_2 >= velang) && (vel_2 < vel_1))) {
        velangf = vel_2;
    }

    posicion = 360.0 * contador / Resolucion;
    vel_2 = vel_1;
    vel_1 = velang;

    if (numbuffer == 0) {
        velangfa = velangf;
        numbuffer = 1;
    } else {
        velangfb = velangf;
        numbuffer = 0;
    }
    velangfc = velangf; // velangf es la salida filtrada
}

// --- Funciones de Control de Motores (sin cambios) ---
void env_volt_A(double vmotor) {
    vmotor = constrain(vmotor, -VMAX_CONTROL, VMAX_CONTROL);
    
    if (vmotor == 0.0) {
        digitalWrite(IN1, HIGH); // AI1 LOW (Invertido)
        digitalWrite(IN2, HIGH); // AI2 LOW (Invertido)
        ledcWrite(PWM_CHANNEL_A, 0); 
        return; 
    }
    double abs_vmotor = abs(vmotor);
    uint32_t duty_cycle = (uint32_t)((abs_vmotor / VMAX_CONTROL) * MAX_DUTY);
    if (vmotor > 0) {
        digitalWrite(IN1, LOW);  // AI1 HIGH (Invertido)
        digitalWrite(IN2, HIGH); // AI2 LOW (Invertido)
        ledcWrite(PWM_CHANNEL_A, duty_cycle); 
    } else {
        digitalWrite(IN1, HIGH); // AI1 LOW (Invertido)
        digitalWrite(IN2, LOW);  // AI2 HIGH (Invertido)
        ledcWrite(PWM_CHANNEL_A, duty_cycle); 
    }
}
void env_volt_B(double vmotor) {
    vmotor = constrain(vmotor, -VMAX_CONTROL, VMAX_CONTROL);
    
    if (vmotor == 0.0) {
        digitalWrite(BIN1, HIGH); // BI1 LOW (Invertido)
        digitalWrite(BIN2, HIGH); // BI2 LOW (Invertido)
        ledcWrite(PWM_CHANNEL_B, 0); 
        return; 
    }
    double abs_vmotor = abs(vmotor);
    uint32_t duty_cycle = (uint32_t)((abs_vmotor / VMAX_CONTROL) * MAX_DUTY);
    if (vmotor > 0) {
        digitalWrite(BIN1, LOW);  // BI1 HIGH (Invertido)
        digitalWrite(BIN2, HIGH); // BI2 LOW (Invertido)
        ledcWrite(PWM_CHANNEL_B, duty_cycle); 
    } else {
        digitalWrite(BIN1, HIGH); // BI1 LOW (Invertido)
        digitalWrite(BIN2, LOW);  // BI2 HIGH (Invertido)
        ledcWrite(PWM_CHANNEL_B, duty_cycle); 
    }
}

// --- Control por Teclado (Modificado para PID) ---
void check_serial_command() {
    if (Serial.available()) {
        char command = Serial.read();
        
        if (command == 'p' || command == 'P') {
            control_voltage_A = 0.0;
            setpoint_velocidad = 0.0; // Pone el objetivo a 0
            integral_acumulada = 0.0; // Resetea la integral
            error_anterior = 0.0;     // Resetea el derivativo
            startTime = 0; 
            Serial.println("\n--- COMANDO: 'P'. PID DETENIDO. ---");
        } else if (command == 'r' || command == 'R') {
            if (startTime == 0) { // Solo reinicia el tiempo si estaba detenido
                startTime = millis(); 
            }
            setpoint_velocidad = SETPOINT_OBJETIVO; // Establece el objetivo
            Serial.print("\n--- COMANDO: 'R'. Setpoint = ");
            Serial.print(setpoint_velocidad); Serial.println(" deg/s ---");
        }
    }
}


void setup() {
    Serial.begin(115200);

    // --- Configuración de Pines ---
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(PWMA, OUTPUT); 
    pinMode(BIN1, OUTPUT); 
    pinMode(BIN2, OUTPUT); 
    pinMode(PWMB, OUTPUT); 
    pinMode(STBY, OUTPUT); 
    pinMode(CH_A, INPUT_PULLUP);
    pinMode(CH_B, INPUT_PULLUP);

    // --- Configuración de PWM (LEDC) ---
    ledcSetup(PWM_CHANNEL_A, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMA, PWM_CHANNEL_A); 
    ledcSetup(PWM_CHANNEL_B, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMB, PWM_CHANNEL_B); 
    
    digitalWrite(STBY, HIGH); 
    
    // --- Configuración de Interrupción ---
    attachInterrupt(CH_A, ISR_FUN, RISING);
    tiempo = micros(); 

    Serial.println("-------------------------------------------------------");
    Serial.println("Controlador PID de Velocidad (SOLO MOTOR A) Iniciado.");
    Serial.println("Presiona 'R' para iniciar (Setpoint 200 deg/s).");
    Serial.println("Presiona 'P' para detener.");
    Serial.println("-------------------------------------------------------");
    
    startTime = 0; // Inicia detenido
}


void loop() {
    check_serial_command();

    static unsigned long last_control_time = 0;
    const unsigned long CONTROL_INTERVAL_MS = 20; // 20ms = 50Hz

    // --- BUCLE DE CONTROL Y LECTURA (cada 20ms) ---
    if (millis() - last_control_time >= CONTROL_INTERVAL_MS) {
        last_control_time = millis(); 
        
        // --- LÓGICA DE TIMEOUT (para velangf) ---
        noInterrupts();
        double last_pulse_time = tiempo; 
        interrupts();
        if ((micros() - last_pulse_time) > 100000) { // 100ms
            if (setpoint_velocidad == 0.0 || (micros() - last_pulse_time) > 500000) { // 500ms
                 velangf = 0.0; 
                 velangfc = 0.0;
            }
        }
        // --- FIN DEL TIMEOUT ---

        // --- CÁLCULO DEL CONTROLADOR PID (SOLO MOTOR A) ---
        if (setpoint_velocidad != 0.0 || velangf != 0.0) { 
            
            // 1. Calcular Error
            double error = setpoint_velocidad - velangf; // Usa la velocidad filtrada

            // 2. Término Proporcional
            double P_out = Kp * error;

            // 3. Término Integral (con anti-windup)
            integral_acumulada += error * PID_SAMPLE_TIME_S;
            integral_acumulada = constrain(integral_acumulada, -VMAX_CONTROL / Ki, VMAX_CONTROL / Ki); 
            double I_out = Ki * integral_acumulada;

            // 4. Término Derivativo
            double derivada = (error - error_anterior) / PID_SAMPLE_TIME_S;
            double D_out = Kd * derivada;

            // 5. Guardar error para la próxima iteración
            error_anterior = error;

            // 6. Sumar todo (Voltaje de Salida)
            control_voltage_A = P_out + I_out + D_out;
            
        } else {
            // Si el setpoint es 0 y la velocidad es 0, resetea el PID
            control_voltage_A = 0.0;
            integral_acumulada = 0.0;
            error_anterior = 0.0;
        }
        
        // --- ¡¡¡MODIFICACIÓN IMPORTANTE AQUÍ!!! ---
        // Aplicar el voltaje del PID solo al Motor A
        // Aplicar 0.0V (Frenado) al Motor B
        digitalWrite(STBY, HIGH); 
        env_volt_A(control_voltage_A);
        env_volt_B(0.0); // <-- Motor B siempre frenado
        // --- FIN DEL PID ---


        // --- CÁLCULO DE TIEMPO TRANSCURRIDO ---
        if (startTime == 0) { 
            elapsedTime = 0.0;
        } else {
            elapsedTime = (millis() - startTime) / 1000.0; // Calcular tiempo en segundos
        }
        
        // --- IMPRESIÓN SERIAL ACTUALIZADA ---
        Serial.print(elapsedTime, 2); 
        Serial.print("  Set(A): ");
        Serial.print(setpoint_velocidad, 0); 
        Serial.print("  Vel(A): ");
        Serial.print(velangf, 2); 
        Serial.print("  V_out(A): ");
        Serial.println(control_voltage_A, 2); 
    }
}