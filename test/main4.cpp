#include <Arduino.h>

// --- Pines Motor A ---
#define IN1 26
#define IN2 27
#define PWMA 25
#define STBY 33
#define M1A 35
#define M1B 34

// --- Constantes ---
const double Resolucion = 1280; 
const double VMAX_CONTROL = 3.0;
const double VMIN_ARRANQUE = 0.65;  // Voltaje mínimo para vencer fricción

// --- GANANCIAS PID ---
const double Kp_A = 0.0064;
const double Ki_A = 0.003;   // BAJADO más
const double Kd_A = 0.0001;  // Un poco de derivada ayuda

const double PID_SAMPLE_TIME_S = 0.020;

// --- Variables ---
double setpoint_A = 0.0;
double control_voltage_A = 0.0;
double error_anterior_A = 0.0;
double integral_A = 0.0;

volatile double tiempo_A = 0.0;
volatile double velang_A = 0.0;
volatile double velangf_A = 0.0;
double vel_1_A = 0.0;
double vel_2_A = 0.0;

// Contador para detectar motor trabado
int ciclos_motor_parado = 0;

#define PWM_CHANNEL_A 0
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

// --- Control Motor ---
void env_volt_A(double vmotor) {
    vmotor = constrain(vmotor, -VMAX_CONTROL, VMAX_CONTROL);
    
    if (abs(vmotor) < 0.05) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, HIGH);
        ledcWrite(PWM_CHANNEL_A, 0);
        return;
    }

    // KICKSTART: Si el voltaje está en zona muerta de fricción, subirlo
    if (abs(vmotor) > 0.05 && abs(vmotor) < VMIN_ARRANQUE) {
        vmotor = (vmotor > 0) ? VMIN_ARRANQUE : -VMIN_ARRANQUE;
    }

    uint32_t duty_cycle = (uint32_t)((abs(vmotor) / VMAX_CONTROL) * MAX_DUTY);
    
    if (vmotor > 0) {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
    } else {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
    }
    ledcWrite(PWM_CHANNEL_A, duty_cycle);
}

void check_serial_command() {
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        
        if (cmd == "P" || cmd == "p") {
            setpoint_A = 0.0;
            integral_A = 0.0;
            error_anterior_A = 0.0;
            ciclos_motor_parado = 0;
            Serial.println("% Motor detenido");
        }
        else if (cmd.startsWith("A") || cmd.startsWith("a")) {
            int valor = cmd.substring(1).toInt();
            setpoint_A = valor;
            integral_A = 0.0;
            error_anterior_A = 0.0;
            ciclos_motor_parado = 0;
            if (startTime == 0) startTime = millis();
            Serial.print("% Setpoint = ");
            Serial.println(setpoint_A);
        }
    }
}

void calcular_PID_A() {
    double error = setpoint_A - velangf_A;
    
    // Proporcional
    double P_out = Kp_A * error;
    
    // Anti-windup condicional
    double voltage_test = P_out + Ki_A * integral_A;
    if (abs(voltage_test) < VMAX_CONTROL * 0.90) {
        integral_A += error * PID_SAMPLE_TIME_S;
    }
    double I_out = Ki_A * integral_A;
    
    // Derivativo
    double derivada = (error - error_anterior_A) / PID_SAMPLE_TIME_S;
    double D_out = Kd_A * derivada;
    
    error_anterior_A = error;
    
    control_voltage_A = P_out + I_out + D_out;
}

void setup() {
    Serial.begin(115200);

    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(PWMA, OUTPUT);
    pinMode(STBY, OUTPUT);
    pinMode(M1A, INPUT_PULLUP);
    pinMode(M1B, INPUT_PULLUP);

    ledcSetup(PWM_CHANNEL_A, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMA, PWM_CHANNEL_A);
    
    digitalWrite(STBY, HIGH);
    
    attachInterrupt(digitalPinToInterrupt(M1A), ISR_MOTOR_A, RISING);
    
    tiempo_A = micros();

    Serial.println("% CONTROL PID - SOLO MOTOR A (CORREGIDO)");
    Serial.println("% Comandos: 'A 150' o 'P' para parar\n");
}

void loop() {
    check_serial_command();

    static unsigned long last_control_time = 0;
    const unsigned long CONTROL_INTERVAL_MS = 20;

    if (millis() - last_control_time >= CONTROL_INTERVAL_MS) {
        last_control_time = millis();
        
        // Timeout
        noInterrupts();
        double last_pulse_A = tiempo_A;
        interrupts();
        
        if ((micros() - last_pulse_A) > 500000) {
            velangf_A = 0.0;
        }

        // Detectar motor trabado
        if (setpoint_A > 0 && velangf_A < 1.0) {
            ciclos_motor_parado++;
            
            // Si después de 2 segundos el motor NO arrancó, resetear integral
            if (ciclos_motor_parado > 100) {  // 100 ciclos = 2 segundos
                integral_A = 0.0;
                ciclos_motor_parado = 0;
                Serial.println("% MOTOR TRABADO - Reset integral");
            }
        } else {
            ciclos_motor_parado = 0;
        }

        // Calcular PID
        if (setpoint_A != 0.0 || velangf_A != 0.0) {
            calcular_PID_A();
        } else {
            control_voltage_A = 0.0;
            integral_A = 0.0;
            error_anterior_A = 0.0;
        }
        
        // Aplicar voltaje
        digitalWrite(STBY, HIGH);
        env_volt_A(control_voltage_A);

        double elapsedTime = (startTime == 0) ? 0.0 : (millis() - startTime) / 1000.0;
        
        Serial.print(elapsedTime, 2);
        Serial.print("  Set: ");
        Serial.print(setpoint_A, 0);
        Serial.print("  Vel: ");
        Serial.print(abs(velangf_A), 2);
        Serial.print("  V: ");
        Serial.print(control_voltage_A, 2);
        Serial.print("  I: ");
        Serial.println(integral_A, 3);
    }
}