#include <Arduino.h>
#include <XSpaceLib.h>

XSpaceV2Board board;
XSpaceControl controller;

#define R_EN 17
#define L_EN 16
#define RPWM 22
#define LPWM 21

double vel_f=0;
double pos_f=0;

/*Se aplica un filtro pasa bajos cada 1 ms*/
void FiltroX(void *pv){
  double vel;
  double pos;

  while(1){
    vel = board.GetEncoderSpeed(DEGREES_PER_SECOND);
    pos = board.GetEncoderPosition(DEGREES);
    vel_f = controller.SecondOrderLPF(vel,10,0.001);
    pos_f = controller.FirstOrderLPF(pos,10,0.001);
    vTaskDelay(1);
  }
  vTaskDelete(NULL);
}

void ControlPosicion(void *pv){

  board.BTS7960_Wake();

  // ⚠️⚠️⚠️ LLENAR CON TUS VALORES CALCULADOS ⚠️⚠️⚠️
  double k1 = 0;  // ← PONER valor de MATLAB aquí
  double k2 = 0;  // ← PONER valor de MATLAB aquí
  double ge = 0;  // ← PONER valor calculado aquí

  double v;
  double u;
  double ve;
  double e;
  double e_1 = 0;
  double Ts = 0.01;
  
  // ⚠️ CAMBIAR si quieres otra posición (0 a 180 grados)
  double pos_d = 90;  // Posición deseada en grados

  while(1){
    e = (pos_d - pos_f);
    ve = (e - e_1)/Ts;
    e_1 = e;

    // Ley de control con linealización
    u = k1*e + k2*ve + ge*sin(pos_f*3.1416/180);

    // Saturador de seguridad
    if (u>3) {
      u=3;
    }
    if (u<-3) {
      u=-3;
    }

    board.BTS7960_Voltage(u);
    
    // Mostrar datos
    Serial.print("Setpoint: ");
    Serial.print(pos_d);
    Serial.print(" | Posicion: ");
    Serial.print(pos_f);
    Serial.print(" | Error: ");
    Serial.print(e);
    Serial.print(" | Voltaje: ");
    Serial.println(u);
    
    vTaskDelay(10);
  }

  vTaskDelete(NULL);
}

void setup() {
  Serial.begin(1000000);
  board.init_encoder(700);
  board.init_BTS7960(R_EN,L_EN,RPWM,LPWM,5000,12);

  xTaskCreate(FiltroX,"",2000,NULL,1,NULL);
  xTaskCreate(ControlPosicion,"",2000,NULL,1,NULL);
}

void loop() {
  
}