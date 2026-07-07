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

/*Obtención de la curva dinámica para identificación del motor*/
void CurvaDinamica(void *pv){

  board.BTS7960_Wake();

  Serial.println("t = 0:0.002:9.998");
  Serial.println("u = [ones(1,1000)*2 ones(1,1000)*3 ones(1,1000)*1 ones(1,1000)*-1 ones(1,1000)*-3];");
  Serial.print("vel_f = [");
  for(int i=0; i<5000; i++){
    if(i==0)board.BTS7960_Voltage(2);
    if(i==1000)board.BTS7960_Voltage(3);
    if(i==2000)board.BTS7960_Voltage(1);
    if(i==3000)board.BTS7960_Voltage(-1);
    if(i==4000)board.BTS7960_Voltage(-3);

    Serial.print(vel_f);
    Serial.print(" ");
    vTaskDelay(2);
  }
  Serial.println("];");
  Serial.println("plot(t,vel_f)");

  board.BTS7960_Sleep();

  vTaskDelete(NULL);
}

void ControlPosicion(void *pv){

  board.BTS7960_Wake();

  //Ganancias del controlador PD
  double k1 = 0;  //completar
  double k2 = 0;  //completar

  double v;
  double u;
  double ve;
  double e;
  double e_1 = 0;
  double Ts = 0.01; //Periodo de muestreo del control
  
  //voltaje experimental (𝑢𝑒) hasta que se pueda obtener un punto de equilibrio en 𝜃 = 90° (𝑢𝑒 = ge)
  double ge = 0;  //completar
  
  //Posición deseada
  double pos_d = 45;

  while(1){
    e = (pos_d - pos_f);
    ve = (e - e_1)/Ts;
    e_1 = e;

    //Ley de control
    u = k1*e + k2*ve + ge*sin(pos_f*3.1416/180);

    //Saturador
    if (u>3) {
      u=3;
    }
    if (u<-3) {
      u=-3;
    }

    board.BTS7960_Voltage(u);
    Serial.println(pos_f);
    vTaskDelay(10);
  }

  vTaskDelete(NULL);
}

void setup() {
  Serial.begin(1000000);
  board.init_encoder(700);
  board.init_BTS7960(R_EN,L_EN,RPWM,LPWM,5000,12);

  xTaskCreate(FiltroX,"",2000,NULL,1,NULL);
  xTaskCreate(CurvaDinamica,"",2000,NULL,1,NULL);
  //xTaskCreate(ControlPosicion,"",2000,NULL,1,NULL);

}

void loop() {
  
}