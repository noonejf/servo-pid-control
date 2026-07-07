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

void MedirGravedad(void *pv){

  board.BTS7960_Wake();

  // ⚠️ PUEDES CAMBIAR ESTE VOLTAJE (entre 1.0 y 2.5)
  double voltaje_prueba = 1.5;
  
  board.BTS7960_Voltage(voltaje_prueba);

  while(1){
    Serial.print("Voltaje aplicado: ");
    Serial.print(voltaje_prueba);
    Serial.print(" V | Posicion actual: ");
    Serial.print(pos_f);
    Serial.println(" grados");
    
    vTaskDelay(100);
  }

  vTaskDelete(NULL);
}

void setup() {
  Serial.begin(1000000);
  board.init_encoder(700);
  board.init_BTS7960(R_EN,L_EN,RPWM,LPWM,5000,12);

  xTaskCreate(FiltroX,"",2000,NULL,1,NULL);
  xTaskCreate(MedirGravedad,"",2000,NULL,1,NULL);
}

void loop() {
  
}