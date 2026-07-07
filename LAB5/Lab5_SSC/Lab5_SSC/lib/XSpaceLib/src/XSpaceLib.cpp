/*
  XSpace v1.2 beta 092620230716

  Version   :  1.2
  Autor     :  Pablo Cardenas
  Fecha     :  09/26/2023
  Hora      :  7:16am

  This is an open source library but dont remeber to reference!

*/

#include <XSpaceLib.h>
#include <SPI.h>

volatile double T = 0;
volatile double Periodo = 1000000;
volatile double Tant = 0;
volatile double counter = 0;

WiFiClient XSpaceV2WifiClient;
PubSubClient XSpaceV2MQTT(XSpaceV2WifiClient);
void Mqtt_Callback(char* topic, byte* payload, unsigned int length);

void IRAM_ATTR ISR_encoder()
{
    T = micros();

    Periodo = T - Tant;
    Tant = T;

    if(digitalRead(encoder_CHB) == LOW){
        Periodo = (-1)*Periodo;
        counter--;
    }else counter++;
    
}

/*****************************XSpaceV2Board******************************************/

void XSpaceV2Board::init(int freq, double resolution){
    pinMode(nSLEEP,OUTPUT);

    ledcAttachPin(IN1, 1);
    ledcAttachPin(IN2, 2);

    ledcSetup(1, freq, 10);
    ledcSetup(2, freq, 10);

    pinMode(encoder_CHA,INPUT_PULLDOWN);
    pinMode(encoder_CHB,INPUT_PULLDOWN);
    attachInterrupt(encoder_CHA, ISR_encoder, HIGH);

    this->_resolution = resolution;
 
}

void XSpaceV2Board::DRV8837_Sleep(){
    digitalWrite(nSLEEP,LOW);
}

void XSpaceV2Board::DRV8837_Wake(){
    digitalWrite(nSLEEP,HIGH);
}

void XSpaceV2Board::DRV8837_Voltage(double vp){

    double vm = 5;

    if(vp>5) vp = 5;
    if(vp<-5) vp = -5;
    int Duty = (int) ( (1 - abs(vp)/vm) * 1024.0);


    if(vp<0){
        ledcWrite(1, Duty);
        ledcWrite(2, 1024);
    }else{
        ledcWrite(1, 1024);
        ledcWrite(2, Duty);
    }
}


void XSpaceV2Board::init_encoder(double resolution){

    pinMode(encoder_CHA,INPUT);
    pinMode(encoder_CHB,INPUT);
    attachInterrupt(encoder_CHA, ISR_encoder, HIGH);

    this->_resolution = resolution;

}

void XSpaceV2Board::init_BTS7960(int R_ENx, int L_ENx, int RPWMx, int LPWMx, int freq, double vm){
    vm_BTS7960 = vm;

    this->R_EN = R_ENx;
    this->L_EN = L_ENx;
    this->RPWM = RPWMx;
    this->LPWM = LPWMx;
    
    pinMode(R_EN,OUTPUT);
    pinMode(L_EN,OUTPUT);
    pinMode(RPWM,OUTPUT);
    pinMode(LPWM,OUTPUT);

    digitalWrite(R_EN,HIGH);    //Habilitar ambos lados del puente
    digitalWrite(L_EN,HIGH);

    ledcAttachPin(RPWM, 1); //Salida RPWM es PWM y conectada al canal 1
    ledcAttachPin(LPWM, 2);

    ledcSetup(1, freq, 10);
    ledcSetup(2, freq, 10);

}

void XSpaceV2Board::BTS7960_Sleep(){
    digitalWrite(R_EN,LOW);
    digitalWrite(L_EN,LOW);
}

void XSpaceV2Board::BTS7960_Wake(){
    digitalWrite(R_EN,HIGH);
    digitalWrite(L_EN,HIGH);
}

void XSpaceV2Board::BTS7960_Voltage(double vp){
    
    if(vp>vm_BTS7960) vp = vm_BTS7960;
    if(vp<-vm_BTS7960) vp = -vm_BTS7960;
    int Duty = (int) ( (abs(vp)/vm_BTS7960) * 1024.0);

    //Definir sentido de giro. Intercambio para variar positivo a negativo. O puedo intercambiar la conexion de canales del encoder.
    if(vp<0){
        ledcWrite(1, Duty);
        ledcWrite(2, 0);
    }else{
        ledcWrite(1, 0);
        ledcWrite(2, Duty);
    }
}


double XSpaceV2Board::GetEncoderSpeed(int modo){
    double vel=0;

    switch (modo)
    {
    case DEGREES_PER_SECOND:
        vel = 360000000.0/(this->_resolution*Periodo);
        //if(abs(vel)>4000)vel=vel_ant;
        //if(abs(vel-vel_ant)>500)vel=vel_ant;
        break;
    case RADS_PER_SECOND:
        vel = 6283185.30717/(this->_resolution*Periodo);
        break;
    
    default:
        break;
    }

    vel_ant = vel;

    return vel;
}
double XSpaceV2Board::GetEncoderPosition(int modo){
    double pos=0;

    switch (modo)
    {
    case DEGREES:
        pos = counter/this->_resolution*360.0;
        break;
    case RADS:
        pos = counter/this->_resolution*2*PI;
        break;
    
    default:
        break;
    }

    return pos;
}

/* Metodos reescritos para un mejor entendimiento */

void XSpaceV2Board::Wifi_init(const char* ssid, const char* password){
	
    if(this->XSpace_info){
        Serial.println();
	    Serial.print("Conectando a ssid: ");
	    Serial.println(ssid);
    }

	WiFi.begin(ssid, password);

	while (WiFi.status() != WL_CONNECTED) {
		delay(500);
		if(this->XSpace_info) Serial.print(".");
	}

    if(this->XSpace_info){
	    Serial.println("");
	    Serial.println("Conectado!!");
	    Serial.println("Dirección IP: ");
	    Serial.println(WiFi.localIP());
    }
    WiFi.setSleep(false);

}

void XSpaceV2Board::Mqtt_Connect(const char *clientId, const char *mqtt_user, const char *mqtt_pass){

	while (!XSpaceV2MQTT.connected()) {
		
		
		// Intentamos conectar
		if (XSpaceV2MQTT.connect(clientId,mqtt_user,mqtt_pass)) {
				if(this->XSpace_info) Serial.println("Conectado al Broker!");
                
		}else {
			if(this->XSpace_info){
                Serial.print("falló :( con error -> ");
			    Serial.print(XSpaceV2MQTT.state());
			    Serial.println(" Intentamos de nuevo en 5 segundos");
			    delay(5000);
            }
		}
	}

}

void XSpaceV2Board::Mqtt_init(const char *mqtt_server, uint16_t mqtt_port){
    XSpaceV2MQTT.setServer(mqtt_server, mqtt_port);
    XSpaceV2MQTT.setCallback([this] (char* topic, byte* payload, unsigned int length) { Mqtt_Callback(topic, payload, length); });
}

bool XSpaceV2Board::Mqtt_IsConnected(){
    return XSpaceV2MQTT.connected();
}

void XSpaceV2Board::Mqtt_Publish(const char* topic, const char* payload){
    XSpaceV2MQTT.publish(topic,payload);
}

void XSpaceV2Board::Mqtt_Suscribe(const char* topic){
    if(this->Mqtt_IsConnected()){
         XSpaceV2MQTT.subscribe(topic);
         if(this->XSpace_info){
             Serial.print("Suscrito a: ");
             Serial.println(topic);
         }else{
             Serial.println("Subscripcion fallida, no se tiene conexion con el broker");
         }
    }
   

}

void XSpaceV2Board::Mqtt_KeepAlive(){
    XSpaceV2MQTT.loop();
}

void XSpaceV2Board::SerialInfo(bool mode){
    this->XSpace_info = mode;
}


/************************XSpaceControl***************************/

double XSpaceControl::ControlLaw(double sensed_output, double set_point, double Kp, double Ki,double Ts, int aprox){
    double u=0;

    double e = (set_point - sensed_output)*3.1416/180; 

    switch (aprox)
    {
    case FORWARD_EULER:
        u = 0;
        break;
    case TUSTIN:
        u = (Kp+Ts/2*Ki)*e + (Ts/2*Ki-Kp)*this->e_1 + this->u_1;
        this->e_1 = e;
        this->u_1 = u;
        break;
    
    default:
        break;
    }

    return u;
    
}

double XSpaceControl::FirstOrderLPF(double signal_input, double freq, double Ts){
    double uk = signal_input;
    double Tau = 1/(2*PI*freq);
    double yk = Ts/Tau*uk_1 - (Ts-Tau)/Tau*yk_1;
    uk_1 = uk;
    yk_1 = yk;

    return yk;
}

double XSpaceControl::SecondOrderLPF(double signal_input, double freq, double Ts){
    double uk2 = signal_input;
    double a = freq*(2*PI);
    double yk2 = a*a*Ts*Ts*uk2_2 - (2*a*Ts-2)*yk2_1 - (a*a*Ts*Ts+1-2*a*Ts)*yk2_2;

    uk2_2 = uk2_1;
    yk2_2 = yk2_1;
    uk2_1 = uk2;
    yk2_1 = yk2;

    return yk2;
}


/******************************XSpaceBio***********************************/

#define AFE44XX_SPI_SPEED 2000000
SPISettings SPI_SETTINGS(AFE44XX_SPI_SPEED, MSBFIRST, SPI_MODE0); 

unsigned long IRtemp,REDtemp;

unsigned long XSpaceBio::AFE4490_GetIR(){
  AFE4490_write(CONTROL0, 0x000001);
  return AFE4490_read(LED1ABSVAL);
}

unsigned long XSpaceBio::AFE4490_GetRED(){
  AFE4490_write(CONTROL0, 0x000001);
  return AFE4490_read(LED2ABSVAL);
}

void XSpaceBio::AFE4490_init(int cs_pinx, int pwdn_pinx){
    SPI.begin();

    cs_pin=cs_pinx;
    
    pwdn_pin=pwdn_pinx;
 
    pinMode(cs_pin, OUTPUT);
    digitalWrite(cs_pin,HIGH);

    pinMode (pwdn_pin,OUTPUT);

    digitalWrite(pwdn_pin, LOW);
    delay(500);
    digitalWrite(pwdn_pin, HIGH);
    delay(500);

    //afe4490Write(CONTROL0, 0x000000);
    AFE4490_write(CONTROL0, 0x000008); //reset all registers

    AFE4490_write(LED2STC, 0x0017C0);
    AFE4490_write(LED2ENDC, 0x001F3E);
    AFE4490_write(LED2LEDSTC, 0x001770);
    AFE4490_write(LED2LEDENDC, 0x001F3F);
    AFE4490_write(ALED2STC, 0x000050);
    AFE4490_write(ALED2ENDC, 0x0007CE);

    AFE4490_write(LED1STC, 0x000820);
    AFE4490_write(LED1ENDC, 0x000F9E);
    AFE4490_write(LED1LEDSTC, 0x0007D0);
    AFE4490_write(LED1LEDENDC, 0x000F9F);
    AFE4490_write(ALED1STC, 0x000FF0);
    AFE4490_write(ALED1ENDC, 0x00176E);

    AFE4490_write(LED2CONVST, 0x000006);
    AFE4490_write(LED2CONVEND, 0x0007CF);
    AFE4490_write(ALED2CONVST, 0x0007D6);
    AFE4490_write(ALED2CONVEND, 0x000F9F);

    AFE4490_write(LED1CONVST, 0x000FA6);
    AFE4490_write(LED1CONVEND, 0x00176F);
    AFE4490_write(ALED1CONVST, 0x001776);
    AFE4490_write(ALED1CONVEND, 0x001F3F);
    AFE4490_write(ADCRSTCNT0, 0x000000);

    AFE4490_write(ADCRSTENDCT0, 0x000005);
    AFE4490_write(ADCRSTCNT1, 0x0007D0);
    AFE4490_write(ADCRSTENDCT1, 0x0007D5);
    AFE4490_write(ADCRSTCNT2, 0x000FA0);
    AFE4490_write(ADCRSTENDCT2, 0x000FA5);
    AFE4490_write(ADCRSTCNT3, 0x001770);
    AFE4490_write(ADCRSTENDCT3, 0x001775);
    
    AFE4490_write(PRPCOUNT, 0x001F3F);
    AFE4490_write(CONTROL1, 0x000101); // Timers ON, average 2 samples
    AFE4490_write(SPARE1, 0x000000);
    AFE4490_write(TIAGAIN, 0x000000); // CF = 5pF, RF = 500kR
    AFE4490_write(TIA_AMB_GAIN, 0x000000);
    AFE4490_write(LEDCNTRL, 0x010000); //RANGE=50mA
    AFE4490_write(CONTROL2, 0x030000); // TX_REF=0.5

    AFE4490_write(SPARE2, 0x000000);
    AFE4490_write(SPARE3, 0x000000);
    AFE4490_write(SPARE4, 0x000000);
    AFE4490_write(ALARM, 0x000000);

    delay(500);
}

void XSpaceBio::AFE4490_write (uint8_t address, uint32_t data)
{
  SPI.beginTransaction(SPI_SETTINGS);
  digitalWrite (cs_pin, LOW); // enable device
  SPI.transfer (address); // send address to device
  SPI.transfer ((data >> 16) & 0xFF); // write top 8 bits
  SPI.transfer ((data >> 8) & 0xFF); // write middle 8 bits
  SPI.transfer (data & 0xFF); // write bottom 8 bits
  digitalWrite (cs_pin, HIGH); // disable device
  SPI.endTransaction();
}

unsigned long XSpaceBio::AFE4490_read (uint8_t address)
{
  unsigned long data = 0;

  SPI.beginTransaction(SPI_SETTINGS);
  digitalWrite (cs_pin, LOW); // enable device
  SPI.transfer (address); // send address to device
  data |= ((unsigned long)SPI.transfer (0) << 16); // read top 8 bits data
  data |= ((unsigned long)SPI.transfer (0) << 8); // read middle 8 bits  data
  data |= SPI.transfer (0); // read bottom 8 bits data
  digitalWrite (cs_pin, HIGH); // disable device
  SPI.endTransaction();

  return data; // return with 24 bits of read data
}

void XSpaceBio::AFE4490_Led_intesity(float percentageIR, float percentageRED){
    uint32_t value1 = uint32_t(percentageIR/100.0*255.0);
    uint32_t value2 = uint32_t(percentageRED/100.0*255.0);

    AFE4490_write(LEDCNTRL, ((value1<<8)|value2));
}