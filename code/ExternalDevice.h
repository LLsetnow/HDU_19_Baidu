#ifndef CODE_EXTERNALDEVICE_H_
#define CODE_EXTERNALDEVICE_H_

#include "zf_common_headfile.h"

extern float BatteryVoltage;
void Get_Battery();


extern uint16 ServoMid;
extern uint16 ServoRange;
void Servo_Init(void);
void Set_Angel(uint16 angel);


extern uint8 MotorFlag;
extern uint32 PWMOut;
extern volatile int16 Set_Ts1;
extern volatile int16 Set_Ts2;
extern volatile int16 Set_Ts3;
extern volatile int16 Set_Ts4;
void Motor_Init(void);
void Set_MoterSpeed(int32 MotorSpeed);


extern int16 EncoderValue;
void Encoder_Init(void);
void EncoderValue_Get(void);


#define BUZZ P20_10
typedef enum
{
    BUZZ0=0,

} BUZZn_e;
typedef enum
{
    BUZZ_ON=0,  //响
    BUZZ_OFF=1, //不响
    BUZZ_RVS=2, //反转
}BUZZs_e;
void Buzz_Init(void);
void Buzz_Ctrl(BUZZn_e BUZZno, BUZZs_e sta);


#define LED0p      P20_8
#define LED1p      P20_9
#define LED2p      P21_4
#define LED3p      P21_5
typedef enum
{
    LED0=0,
    LED1=1,
    LED2=2,
    LED3=3,
    LEDALL=4
} LEDn_e;
typedef enum
{
    ON=0,  //亮
    OFF=1, //灭
    RVS=2, //反转
}LEDs_e;
void Led_Init(void);
void Led_Ctrl(LEDn_e LEDno, LEDs_e sta);

#endif
