#ifndef CODE_EXTERNALDEVICE_H_
#define CODE_EXTERNALDEVICE_H_

#include "zf_common_headfile.h"

/***************************电池****************************/
extern float BatteryVoltage;
void Get_Battery(void);
/***************************电池****************************/


/***************************舵机****************************/
#define ServoMotorPWM             (ATOM1_CH2_P21_4)
#define ServoMotorFREQ            (50)//定义主板上舵机频率 请务必注意范围 50-300
extern uint16 ServoMid;
extern uint16 ServoRange;
void Servo_Init(void);
void Set_Angel(uint16 angel);
/***************************舵机****************************/


/***************************电机****************************/
#define PWMAdvance               ATOM0_CH4_P02_4
#define PWMRetreat               ATOM0_CH5_P02_5
extern uint8 MotorFlag;
extern uint32 PWMOut;
extern volatile int16 Set_Ts1;
extern volatile int16 Set_Ts2;
extern volatile int16 Set_Ts3;
extern volatile int16 Set_Ts4;
void Motor_Init(void);
void Set_MoterSpeed(int32 MotorSpeed);
/***************************电机****************************/


/***************************编码器****************************/
#define EncoderValue_to_RealSpeed  3.42
extern int16 EncoderValue;
extern float CarSpeed;
void Encoder_Init(void);
void EncoderValue_Get(void);
/***************************编码器****************************/


/***************************陀螺仪****************************/
void Get_GyroValue(void);
/***************************陀螺仪****************************/


/***************************蜂鸣器****************************/
#define BUZZ P33_10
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
/***************************蜂鸣器****************************/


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
/***************************LED****************************/

#endif
