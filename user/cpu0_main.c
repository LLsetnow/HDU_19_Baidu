#include "zf_common_headfile.h"
#pragma section all "cpu0_dsram"

int core0_main(void)
{
    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口
    interrupt_global_disable();
    system_delay_init();

    Motor_Init();
    Servo_Init();
    Encoder_Init();
    //imu963ra_init();
    key_init(10);
    Led_Init();
    Buzz_Init();
    oled_init();
    disable_Watchdog();

    Pid_Init(&StraightDirectionPID);
    Pid_Init(&CurveDirectionPID);
    Pid_Init(&SpeedPID);
    FF_Init(&SpeedFF,10,2,0.3);
    PidValue();
    Menu_Init();

    interrupt_global_enable(0);
    pit_ms_init(CCU60_CH0, 5);
    pit_start(CCU60_CH0);
//    pit_ms_init(CCU61_CH0, 5);
//    pit_start(CCU60_CH1);
    adc_init (ADC0_CH0_A0, ADC_10BIT);

    cpu_wait_event_ready();         // 等待所有核心初始化完毕
    Buzz_Ctrl(BUZZ0, ON);
    oled_set_font(1);
    oled_show_string(0,3,"Sir,I'm ready");
    system_delay_ms(1500);
    Buzz_Ctrl(BUZZ0, OFF);
    oled_clear();
    oled_set_font(0);

    while(TRUE)
    {
        MainFunc();
    }
}

#pragma section all restore
