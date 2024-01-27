#include<code/ExternalDevice.h>

/***************************µç³Ø****************************/
#define FullBatteryVoltage 12.6
float BatteryVoltage=0.0;

void Get_Battery()
{
    BatteryVoltage = adc_mean_filter_convert(ADC0_CH0_A0,5)*0.0121+1.1341;
}
/***************************µç³Ø****************************/

/***************************¶æ»ú****************************/
uint16 ServoMid=738;
uint16 ServoMax=950;
uint16 ServoMin=550;

void Servo_Init()
{
    pwm_init(ServoMotorPWM,ServoMotorFREQ,ServoMid);
}

void Servo_Constrain(float* angle)
{
    if(*angle > ServoMax) *angle=ServoMax;
    if(*angle < ServoMin) *angle=ServoMin;
}

void Set_Angel(uint16 angle)
{
    pwm_set_duty(ServoMotorPWM,angle);
}
/***************************¶æ»ú****************************/

/***************************µç»ú****************************/
uint8 MotorFlag=0;
int32 PWMMax=8000;
int32 PWMMin=-8000;
uint32 PWMOut= 0;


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
/***************************µç»ú****************************/

/***************************±àÂëÆ÷****************************/
int16 EncoderValue=0;
float CarSpeed=0;
void Encoder_Init()
{
    encoder_dir_init(TIM6_ENCODER, TIM6_ENCODER_CH1_P20_3, TIM6_ENCODER_CH2_P20_0);
}

void EncoderValue_Get()
{
    EncoderValue = encoder_get_count(TIM6_ENCODER);
    CarSpeed = EncoderValue * EncoderValue_to_RealSpeed;
    encoder_clear_count(TIM6_ENCODER);
}
/***************************±àÂëÆ÷****************************/

/***************************ÍÓÂÝÒÇ****************************/
void Get_GyroValue()
{
    icm20602_get_acc();
    icm20602_get_gyro();
}


/***************************ÍÓÂÝÒÇ****************************/

/***************************·äÃùÆ÷****************************/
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
/***************************·äÃùÆ÷****************************/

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
