/*
 * PRUEBA DE RESOLUCIÓN DEL ENCODER
 * =================================
 * 
 * Este código te ayuda a determinar la resolución de tu encoder
 * si no estás seguro del valor.
 * 
 * CÓMO USAR:
 * 1. Sube este código al ESP32
 * 2. Abre el Serial Monitor a 115200 baudios
 * 3. Cuando veas "LISTO!", gira la rueda LENTAMENTE
 * 4. Cuenta las vueltas completas que das
 * 5. El programa te dirá cuántos pulsos por vuelta tiene tu encoder
 * 
 * IMPORTANTE: Gira la rueda COMPLETA (360 grados)
 */

#include <Arduino.h>

// ===== CONFIGURACIÓN DE PINES =====
// Ajusta estos pines según tu conexión
#define ENCODER_A 35  // Pin del canal A del encoder (Motor A)
#define ENCODER_B 34  // Pin del canal B del encoder (Motor A)

// ===== VARIABLES =====
volatile long pulsos_totales = 0;
volatile long pulsos_ultima_vuelta = 0;
bool midiendo = false;
unsigned long tiempo_inicio = 0;

// ===== INTERRUPCIÓN DEL ENCODER =====
void IRAM_ATTR contar_pulsos() {
    // Incrementar contador
    if (digitalRead(ENCODER_B) == LOW) {
        pulsos_totales++;
    } else {
        pulsos_totales--;
    }
}

// ===== SETUP =====
void setup() {
    Serial.begin(115200);
    
    // Configurar pines del encoder
    pinMode(ENCODER_A, INPUT_PULLUP);
    pinMode(ENCODER_B, INPUT_PULLUP);
    
    // Configurar interrupción
    attachInterrupt(digitalPinToInterrupt(ENCODER_A), contar_pulsos, RISING);
    
    delay(2000);
    
    // Instrucciones
    Serial.println("\n========================================");
    Serial.println("PRUEBA DE RESOLUCIÓN DEL ENCODER");
    Serial.println("========================================\n");
    
    Serial.println("INSTRUCCIONES:");
    Serial.println("1. Marca un punto de referencia en la rueda (con cinta)");
    Serial.println("2. Escribe 'START' y presiona Enter");
    Serial.println("3. Gira la rueda LENTAMENTE hasta que la marca vuelva al inicio");
    Serial.println("4. Escribe 'STOP' y presiona Enter");
    Serial.println("5. El programa calculará la resolución\n");
    
    Serial.println("========================================");
    Serial.println("Esperando comando START...");
    Serial.println("========================================\n");
}

// ===== LOOP =====
void loop() {
    // Leer comandos del Serial
    if (Serial.available() > 0) {
        String comando = Serial.readStringUntil('\n');
        comando.trim();
        comando.toUpperCase();
        
        if (comando == "START" && !midiendo) {
            // Iniciar medición
            pulsos_totales = 0;
            midiendo = true;
            tiempo_inicio = millis();
            
            Serial.println("\n🟢 MEDICIÓN INICIADA");
            Serial.println("   Gira la rueda 1 vuelta completa (360°)");
            Serial.println("   Cuando termines, escribe STOP\n");
        }
        else if (comando == "STOP" && midiendo) {
            // Detener medición
            midiendo = false;
            long pulsos_final = pulsos_totales;
            unsigned long tiempo_total = (millis() - tiempo_inicio) / 1000;
            
            Serial.println("\n🔴 MEDICIÓN DETENIDA");
            Serial.println("========================================");
            Serial.println("RESULTADOS:");
            Serial.println("========================================");
            Serial.print("   Pulsos contados: ");
            Serial.println(abs(pulsos_final));
            Serial.print("   Tiempo: ");
            Serial.print(tiempo_total);
            Serial.println(" segundos");
            Serial.println("\n┌────────────────────────────────────────┐");
            Serial.print("│ RESOLUCIÓN DEL ENCODER = ");
            Serial.print(abs(pulsos_final));
            Serial.println(" pulsos/vuelta │");
            Serial.println("└────────────────────────────────────────┘\n");
            
            // Verificar si es valor común
            long ppr = abs(pulsos_final);
            if (ppr >= 1200 && ppr <= 1300) {
                Serial.println("✅ Esto coincide con el motor Xspace (1280 ppr)");
                Serial.println("   Usa: const double Resolucion = 1280.0;");
            }
            else if (ppr >= 400 && ppr <= 450) {
                Serial.println("ℹ️  Parece un encoder de ~420 ppr");
                Serial.print("   Usa: const double Resolucion = ");
                Serial.print(ppr);
                Serial.println(".0;");
            }
            else if (ppr >= 900 && ppr <= 1100) {
                Serial.println("ℹ️  Parece un encoder de ~1000 ppr");
                Serial.print("   Usa: const double Resolucion = ");
                Serial.print(ppr);
                Serial.println(".0;");
            }
            else {
                Serial.println("ℹ️  Resolución detectada");
                Serial.print("   Usa: const double Resolucion = ");
                Serial.print(ppr);
                Serial.println(".0;");
            }
            
            Serial.println("\n========================================");
            Serial.println("Para otra medición, escribe START");
            Serial.println("========================================\n");
        }
        else if (comando == "HELP") {
            Serial.println("\nCOMANDOS DISPONIBLES:");
            Serial.println("  START - Iniciar medición");
            Serial.println("  STOP  - Detener medición");
            Serial.println("  HELP  - Mostrar esta ayuda\n");
        }
    }
    
    // Mostrar pulsos en tiempo real si está midiendo
    if (midiendo) {
        static unsigned long ultimo_print = 0;
        if (millis() - ultimo_print > 200) {
            ultimo_print = millis();
            Serial.print("   Pulsos: ");
            Serial.print(abs(pulsos_totales));
            Serial.println(" (girando...)");
        }
    }
    
    delay(10);
}

