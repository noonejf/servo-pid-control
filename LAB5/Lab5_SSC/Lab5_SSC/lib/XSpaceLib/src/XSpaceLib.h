/*
  XSpace v1.2 beta 092620230716

  Version   :  1.2
  Autor     :  Pablo Cardenas
  Fecha     :  09/26/2023
  Hora      :  7:16am

  This is an open source library but dont remeber to reference!

*/

#ifndef XSPACELIB_H
#define XSPACELIB_H

#include <Arduino.h>
#include <stdint.h>
#include <WiFi.h>
#include <PubSubClient.h>

#define IN1 32
#define IN2 33
#define nSLEEP 25

#define encoder_CHA 34
#define encoder_CHB 35

#define DEGREES_PER_SECOND 1
#define RADS_PER_SECOND 2

#define DEGREES 1
#define RADS 2

extern volatile double Periodo;

class XSpaceV2Board{
    private:
        double vel_ant = 0;
        bool XSpace_info = false;

        double _resolution;


        double vm_BTS7960;

        int R_EN;
        int L_EN;
        int RPWM;
        int LPWM;

    public:
        /*init method
        freq => PWM frequency for applying to to the drv8837 driver (Hz)
        resolution => number of pulses of the encoder per revolution of the ouput shaft*/
        void init(int freq, double resolution);
        void DRV8837_Sleep();
        void DRV8837_Wake();
        void DRV8837_Voltage(double vp);

        void init_encoder(double resolution);
        void init_BTS7960(int R_EN, int L_EN, int RPWM, int LPWM, int freq, double vm);
        void BTS7960_Voltage(double vp);
        void BTS7960_Sleep();
        void BTS7960_Wake();
        
        double GetEncoderSpeed(int modo);
        double GetEncoderPosition(int modo);

        void SerialInfo(bool mode);
        void Wifi_init(const char* ssid, const char* password);
        void Mqtt_init(const char* mqtt_server, uint16_t mqtt_port);
        void Mqtt_Connect(const char *clientId, const char *mqtt_user, const char *mqtt_pass);
        void Mqtt_Publish(const char* topic, const char* payload);
        void Mqtt_Suscribe(const char* topic);
        void Mqtt_KeepAlive();
        
        bool Mqtt_IsConnected();
};

#define FORWARD_EULER 1
#define TUSTIN 2

class XSpaceControl{
  private:
    double e_1 = 0;
    double u_1 = 0;

    //LPF 1st order
    double yk_1 = 0;
    double uk_1 = 0;

    //LPF 2nd order
    double uk2_1 = 0;
    double uk2_2 = 0;
    double yk2_1 = 0;
    double yk2_2 = 0;
  public:

    /*Control System Algorithm
    sensed_output => sensed value of the system output
    set_point => desired value of the system output
    Kp => P gain
    Ki => I gain
    Ts => Sample time of the control system
    aprox => aproximation of discrete controller  (FORWARD_EULER, TUSTIN)
    */
    double ControlLaw(double sensed_output, double set_point, double Kp, double Ki,double Ts, int aprox);

    /*First order Low Pass Filter
    signal_input => filter input
    freq => cutoff frequency (Hz)
    Ts => sample time of the filter (seconds)
    return filtered signal*/
    double FirstOrderLPF(double signal_input, double freq, double Ts);

    /*Second order Low Pass Filter
    signal_input => filter input
    freq => cutoff frequency (Hz)
    Ts => sample time of the filter (seconds)
    return filtered signal*/
    double SecondOrderLPF(double signal_input, double freq, double Ts);

};

//afe44xx Register definition
#define CONTROL0      0x00
#define LED2STC       0x01
#define LED2ENDC      0x02
#define LED2LEDSTC    0x03
#define LED2LEDENDC   0x04
#define ALED2STC      0x05
#define ALED2ENDC     0x06
#define LED1STC       0x07
#define LED1ENDC      0x08
#define LED1LEDSTC    0x09
#define LED1LEDENDC   0x0a
#define ALED1STC      0x0b
#define ALED1ENDC     0x0c
#define LED2CONVST    0x0d
#define LED2CONVEND   0x0e
#define ALED2CONVST   0x0f
#define ALED2CONVEND  0x10
#define LED1CONVST    0x11
#define LED1CONVEND   0x12
#define ALED1CONVST   0x13
#define ALED1CONVEND  0x14
#define ADCRSTCNT0    0x15
#define ADCRSTENDCT0  0x16
#define ADCRSTCNT1    0x17
#define ADCRSTENDCT1  0x18
#define ADCRSTCNT2    0x19
#define ADCRSTENDCT2  0x1a
#define ADCRSTCNT3    0x1b
#define ADCRSTENDCT3  0x1c
#define PRPCOUNT      0x1d
#define CONTROL1      0x1e
#define SPARE1        0x1f
#define TIAGAIN       0x20
#define TIA_AMB_GAIN  0x21
#define LEDCNTRL      0x22
#define CONTROL2      0x23
#define SPARE2        0x24
#define SPARE3        0x25
#define SPARE4        0x26
#define SPARE4        0x26
#define RESERVED1     0x27
#define RESERVED2     0x28
#define ALARM         0x29
#define LED2VAL       0x2a
#define ALED2VAL      0x2b
#define LED1VAL       0x2c
#define ALED1VAL      0x2d
#define LED2ABSVAL    0x2e
#define LED1ABSVAL    0x2f
#define DIAG          0x30

class XSpaceBio{
  private:

    int cs_pin;
    int pwdn_pin;

    void AFE4490_write (uint8_t address, uint32_t data);
    unsigned long AFE4490_read (uint8_t address);

  public:

    void AFE4490_init(int cs_pin, int pwdn_pin);
    unsigned long AFE4490_GetIR();
    unsigned long AFE4490_GetRED();
    void AFE4490_Led_intesity(float percentageIR, float percentageRED);
  

};



#endif