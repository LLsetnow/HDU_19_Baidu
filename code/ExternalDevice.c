#include<code/ExternalDevice.h>

/***************************电池****************************/
#define FullBatteryVoltage 12.6
float BatteryVoltage=0.0;

void Get_Battery()
{
    BatteryVoltage = ((adc_mean_filter_convert(ADC0_CH0_A0,5))/255.0)*FullBatteryVoltage;
}
/***************************电池****************************/

/***************************舵机****************************/
#define ServoMotorPWM             (ATOM1_CH2_P21_4)
#define ServoMotorFREQ            (50)//定义主板上舵机频率 请务必注意范围 50-300
uint16 ServoMid=750;
uint16 ServoRange=200;

void Servo_Init()
{
    pwm_init(ServoMotorPWM,ServoMotorFREQ,ServoMid);
}

void Set_Angel(uint16 angel)
{
    pwm_set_duty(ServoMotorPWM,angel);
}
/***************************舵机****************************/

/***************************电机****************************/
#define PWMAdvance               ATOM0_CH4_P02_4
#define PWMRetreat               ATOM0_CH5_P02_5

uint8 MotorFlag=0;
int32 PWMMax=9990;
int32 PWMMin=-9990;
uint32 PWMOut=2000;
volatile int16 Set_Ts1=400;
volatile int16 Set_Ts2=320;
volatile int16 Set_Ts3=256;
volatile int16 Set_Ts4=205;

void Motor_Init()
{
    pwm_init( PWMAdvance , 17000, 0);
    pwm_init( PWMRetreat , 17000, 0);
}

void Set_MoterSpeed(int32 MotorSpeed)
{
    if(MotorSpeed > PWMMax) MotorSpeed = PWMMax;
    else if(MotorSpeed < PWMMin) MotorSpeed = PWMMin;

    if(MotorSpeed>=0)
    {
        pwm_set_duty(PWMAdvance,MotorSpeed);
        pwm_set_duty(PWMRetreat,0);
    }
    else
    {
        pwm_set_duty(PWMAdvance,0);
        pwm_set_duty(PWMRetreat,-MotorSpeed);
    }

}
/***************************电机****************************/

/***************************编码器****************************/
int16 EncoderValue=0;

void Encoder_Init()
{
    encoder_dir_init(TIM5_ENCODER, TIM5_ENCODER_CH1_P10_3, TIM5_ENCODER_CH2_P10_1);
}

void EncoderValue_Get()
{
    EncoderValue = encoder_get_count(TIM5_ENCODER);//左
    encoder_clear_count(TIM5_ENCODER);
}
/***************************编码器****************************/

/***************************蜂鸣器****************************/
void Buzz_Init(void)
{
      gpio_init(BUZZ,GPO,0,GPO_PUSH_PULL);
}

void Buzz_Ctrl(BUZZn_e BUZZno, BUZZs_e sta)
{
    switch(BUZZno)
    {
        case BUZZ0:
          if(sta==BUZZ_ON)       gpio_set_level(BUZZ,1);
          else if(sta==BUZZ_OFF) gpio_set_level(BUZZ,0);
          else if(sta==BUZZ_RVS) gpio_toggle_level(BUZZ);
        break;

        default:
        break;
    }
}
/***************************蜂鸣器****************************/

/***************************LED****************************/
void Led_Init(void)
{
    gpio_init(LED0p, GPO, 1, GPO_PUSH_PULL);
    gpio_init(LED1p, GPO, 1, GPO_PUSH_PULL);
    gpio_init(LED2p, GPO, 1, GPO_PUSH_PULL);
    gpio_init(LED3p, GPO, 1, GPO_PUSH_PULL);
}

void Led_Ctrl(LEDn_e LEDno, LEDs_e sta)
{
    switch(LEDno)
    {
       case LED0:
            if(sta==ON)       gpio_set_level(LED0p, 0);
            else if(sta==OFF) gpio_set_level(LED0p, 1);
            else if(sta==RVS) gpio_toggle_level(LED0p);
       break;
       case LED1:
            if(sta==ON)       gpio_set_level(LED1p,0);
            else if(sta==OFF) gpio_set_level(LED1p,1);
            else if(sta==RVS) gpio_toggle_level(LED1p);
       break;
       case LED2:
            if(sta==ON)       gpio_set_level(LED2p,0);
            else if(sta==OFF) gpio_set_level(LED2p,1);
            else if(sta==RVS) gpio_toggle_level(LED2p);
       break;
       case LED3:
            if(sta==ON)       gpio_set_level(LED3p,0);
            else if(sta==OFF) gpio_set_level(LED3p,1);
            else if(sta==RVS) gpio_toggle_level(LED3p);
       break;

       case LEDALL:
            if(sta==ON)
            {
                 gpio_set_level(LED0p,0);
                 gpio_set_level(LED1p,0);
                 gpio_set_level(LED2p,0);
                 gpio_set_level(LED3p,0);
            }
            else if(sta==OFF)
            {
                 gpio_set_level(LED0p,1);
                 gpio_set_level(LED1p,1);
                 gpio_set_level(LED2p,1);
                 gpio_set_level(LED3p,1);
            }
            else if(sta==RVS)
            {
                 gpio_toggle_level(LED0p);
                 gpio_toggle_level(LED1p);
                 gpio_toggle_level(LED2p);
                 gpio_toggle_level(LED3p);
            }
       break;
       default:
       break;
    }
}
/***************************LED****************************/
