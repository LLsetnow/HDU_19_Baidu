#include<code/Menu.h>
#include<stdlib.h>

MT Root;//根节点
MT FirstLevelMenu[8];//一级菜单
MT Iterator;

uint8 RowCursor=0;
uint8 Level=0;

uint16 ServoDutyfactor=750;
uint16 MotorPWM_1=0;
uint16 MotorPWM_2=0;

void MainFunc()
{
    Get_Battery();
    oled_show_string(0,RowCursor,">>");
    if(key_get_state(KEY_2)==KEY_SHORT_PRESS || key_get_state(KEY_2)==KEY_LONG_PRESS){
        oled_show_string(0,RowCursor,"  ");
        RowCursor=(RowCursor+1)%8;
        key_clear_state(KEY_2);
    }
    if(key_get_state(KEY_1)==KEY_SHORT_PRESS || key_get_state(KEY_1)==KEY_LONG_PRESS){
        oled_show_string(0,RowCursor,"  ");
        RowCursor=(RowCursor+7)%8;
        key_clear_state(KEY_1);
    }

    if( key_get_state(KEY_5)==KEY_LONG_PRESS && Iterator->Level==1 )
    {
        oled_clear();
        Iterator=Root;
        key_clear_state(KEY_5);
    }

    if( key_get_state(KEY_5)==KEY_SHORT_PRESS && Iterator->Level==0 )
    {
        oled_clear();
        switch(RowCursor)
        {
            case 0: Iterator=FirstLevelMenu[0];break;
            case 1: Iterator=FirstLevelMenu[1];break;
            case 2: Iterator=FirstLevelMenu[2];break;
            case 3: Iterator=FirstLevelMenu[3];break;
            case 4: Iterator=FirstLevelMenu[4];break;
            case 5: Iterator=FirstLevelMenu[5];break;
            default:break;
        }
        key_clear_state(KEY_5);
    }

    if(key_get_state(KEY_6)==KEY_LONG_PRESS){
        Buzz_Ctrl(BUZZ0, ON);
        system_delay_ms(2000);
        Buzz_Ctrl(BUZZ0, OFF);
        PWMOut=0;
        MotorFlag=1;
    }
    else if(key_get_state(KEY_7)==KEY_SHORT_PRESS){
        MotorFlag=0;
        SpeedPID.last_error=0;
        PWMOut=0;
    }

    Iterator->PValue();

    key_scanner();
    system_delay_ms(20);
}

void Menu_Init()
{
    uint8 i;
    Root=(MT)malloc(sizeof(struct MenuTree));
    Iterator=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[0]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[1]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[2]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[3]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[4]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[5]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[6]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[7]=(MT)malloc(sizeof(struct MenuTree));


    Root->Level=0;
    Root->PValue=&MainMenu;
    Root->Father=NULL;
    Root->FirstChild=FirstLevelMenu[1];
    Root->NextSibling=NULL;
    Iterator=Root;
    for( i=0;i<=7;i++) {
        FirstLevelMenu[i]->Level=1;
        if(i!=7){
            FirstLevelMenu[i]->NextSibling=FirstLevelMenu[i+1];
        }
        if(i==0) {
            FirstLevelMenu[1]->Father=Root;
        }
        else {
            FirstLevelMenu[i]->Father=FirstLevelMenu[i-1];
        }
    }
    FirstLevelMenu[0]->PValue=&PID;
    FirstLevelMenu[1]->PValue=&InitParameter;
    FirstLevelMenu[2]->PValue=&SpeedStrategy;
    FirstLevelMenu[3]->PValue=&Test_Hardware;
    FirstLevelMenu[4]->PValue=&Test_Key;
    FirstLevelMenu[5]->PValue=&Mode;
}

void MainMenu()
{
    oled_show_string(30,0,"PID");
    oled_show_string(30,1,"InitParameter");
    oled_show_string(30,2,"SpeedStrategy");
    oled_show_string(30,3,"Test_Hardware");
    oled_show_string(30,4,"Test_Key");
    oled_show_string(30,5,"Mode");
    oled_show_uint(70,0,MotorFlag,1);
    oled_show_float(90,0,BatteryVoltage,3,2);
    oled_show_string(85,7,"Err:");
    oled_show_int(108,7,TrueDirError,3);

    oled_show_float(20,6,imu963ra_gyro_transition(imu963ra_gyro_x),3,2);
    oled_show_float(70,6,imu963ra_gyro_transition(imu963ra_gyro_y),3,2);
    oled_show_float(20,7,imu963ra_gyro_transition(imu963ra_gyro_z),3,2);
    ;

}

void PID()
{
    oled_show_string(20,0,"StraDirP:");
    oled_show_float(90,0,StraightDirectionPID.kp,3,2);
    oled_show_string(20,1,"StraDirD:");
    oled_show_float(90,1,StraightDirectionPID.kd,3,2);

    oled_show_string(20,2,"CurveDirP:");
    oled_show_float(90,2,CurveDirectionPID.kp,3,2);
    oled_show_string(20,3,"CurveDirD:");
    oled_show_float(90,3,CurveDirectionPID.kd,3,2);

    oled_show_string(20,4,"SpeedP:");
    oled_show_float(90,4,SpeedPID.kp,3,2);
    oled_show_string(20,5,"SpeedI:");
    oled_show_float(90,5,SpeedPID.ki,3,2);
    oled_show_string(20,6,"SpeedImax:");
    oled_show_float(90,6,SpeedPID.imax,3,2);

    if(key_get_state(KEY_3) == KEY_SHORT_PRESS){
        switch(RowCursor)
        {
            case 0: StraightDirectionPID.kp+=1; break;
            case 1: StraightDirectionPID.kd+=1; break;
            case 2: CurveDirectionPID.kp+=0.2; break;
            case 3: CurveDirectionPID.kd+=0.1; break;
            case 4: SpeedPID.kp+=1; break;
            case 5: SpeedPID.ki+=0.01; break;
            case 6: SpeedPID.imax+=10; break;
            default: break;
        }
        key_clear_state(KEY_3);
    }
    if(key_get_state(KEY_4) == KEY_SHORT_PRESS){
        switch(RowCursor)
        {
            case 0: StraightDirectionPID.kp-=1; break;
            case 1: StraightDirectionPID.kd-=1; break;
            case 2: CurveDirectionPID.kp-=0.2; break;
            case 3: CurveDirectionPID.kd-=0.1; break;
            case 4: SpeedPID.kp-=1; break;
            case 5: SpeedPID.ki-=0.01; break;
            case 6: SpeedPID.imax-=10; break;
            default: break;
        }
        key_clear_state(KEY_4);
    }
}

void InitParameter()
{
    oled_show_string(20,0,"PWMOut:");
    oled_show_int(90,0,PWMOut,4);

    oled_show_string(20,1,"ServoMid:");
    oled_show_int(90,1,ServoMid,3);
    if(key_get_state(KEY_3) == KEY_SHORT_PRESS){
        switch(RowCursor)
        {
            case 0: PWMOut+=100; break;
            case 1: ServoMid+=5; break;
            default: break;
        }
        key_clear_state(KEY_3);
    }
    if(key_get_state(KEY_4) == KEY_SHORT_PRESS){
        switch(RowCursor)
        {
            case 0: PWMOut-=100; break;
            case 1: ServoMid-=5; break;
            default: break;
        }
        key_clear_state(KEY_4);
    }
}

void SpeedStrategy()
{
    oled_show_string(20,0,"CarSpeed:");
    oled_show_float(90,0,CarSpeed,3,2);

    oled_show_string(20,1,"SetRunTime:");
    oled_show_int(90,1,ToRunTime,2);
    oled_show_string(20,2,"RunTimeFlag");
    oled_show_uint(90,2,RunTimeFlag,1);

    oled_show_string(20,3,"_Speed:");
    oled_show_int(90,3,_Speed,3);

    oled_show_string(20,4,"SFF_KP:");
    oled_show_float(90,4,SpeedFF.KP,2,1);
    oled_show_string(20,5,"SFF_KD:");
    oled_show_float(90,5,SpeedFF.KD,2,1);
    oled_show_string(20,6,"Filter_Coe:");
    oled_show_float(90,6,SpeedFF.Filter_Coe,2,1);

    oled_show_string(20,7,"Wait to upgrade");

    if(key_get_state(KEY_3) == KEY_SHORT_PRESS){
        switch(RowCursor)
        {
            case 0: MotorFlag=1; break;
            case 1: ToRunTime+=1; break;
            case 2: RunTimeFlag=1; break;
            case 3: _Speed+=5; break;
            case 4: SpeedFF.KP+=1; break;
            case 5: SpeedFF.KD+=1; break;
            case 6: SpeedFF.Filter_Coe+=0.1; break;
            default: break;
        }
        key_clear_state(KEY_3);
    }
    if(key_get_state(KEY_4) == KEY_SHORT_PRESS){
        switch(RowCursor)
        {
            case 0: MotorFlag=0; break;
            case 1: ToRunTime-=1; break;
            case 2: RunTimeFlag=0; break;
            case 3: _Speed-=5; break;
            case 4: SpeedFF.KP-=1; break;
            case 5: SpeedFF.KD-=1; break;
            case 6: SpeedFF.Filter_Coe-=0.1; break;
            default: break;
        }
        key_clear_state(KEY_4);
    }
}

void Mode()
{
    oled_show_string(20,0,"OpenOrClosed:");
    oled_show_uint(100,0,OpenOrClosedFlag,1);
    if(key_get_state(KEY_3) == KEY_SHORT_PRESS) {
        switch(RowCursor)
        {
            case 0:OpenOrClosedFlag=1;break;
        }
        key_clear_state(KEY_3);
    }
    if(key_get_state(KEY_4) == KEY_SHORT_PRESS) {
        switch(RowCursor)
        {
            case 0:OpenOrClosedFlag=0;break;
        }
        key_clear_state(KEY_4);
    }
}

void Test_Hardware()
{
    oled_show_string(20,0,"ServoPWM:");
    oled_show_int(90,0,ServoDutyfactor,3);
    Set_Angel(ServoDutyfactor);

    oled_show_string(30,1,"P21_3:");
    oled_show_int(80,1,MotorPWM_1,4);
    oled_show_string(30,2,"P21_4:");
    oled_show_int(80,2,MotorPWM_2,4);
    pwm_set_duty(PWMAdvance,MotorPWM_1);
    pwm_set_duty(PWMRetreat,MotorPWM_2);

    oled_show_string(20,3,"Buzz:");
    oled_show_uint(90,3,gpio_get_level(BUZZ),1);

    oled_show_string(20,4,"LED0:");
    oled_show_uint(90,4,gpio_get_level(LED0p),1);
    oled_show_string(20,5,"LED1:");
    oled_show_uint(90,5,gpio_get_level(LED1p),1);
    oled_show_string(20,6,"LED2:");
    oled_show_uint(90,6,gpio_get_level(LED2p),1);
    oled_show_string(20,7,"LED3:");
    oled_show_uint(90,7,gpio_get_level(LED3p),1);

    if(key_get_state(KEY_3) == KEY_SHORT_PRESS) {
        switch(RowCursor)
        {
            case 0:ServoDutyfactor+=5;break;
            case 1:MotorPWM_1+=500;break;
            case 2:MotorPWM_2+=500;break;
            case 3:Buzz_Ctrl(BUZZ0, ON);break;
            case 4:Led_Ctrl(LED0, ON);break;
            case 5:Led_Ctrl(LED1, ON);break;
            case 6:Led_Ctrl(LED2, ON);break;
            case 7:Led_Ctrl(LED3, ON);break;
        }
        key_clear_state(KEY_3);
    }
    if(key_get_state(KEY_4) == KEY_SHORT_PRESS) {
        switch(RowCursor)
        {
            case 0:ServoDutyfactor-=5;break;
            case 1:MotorPWM_1-=500;break;
            case 2:MotorPWM_2-=500;break;
            case 3:Buzz_Ctrl(BUZZ0, OFF);break;
            case 4:Led_Ctrl(LED0, OFF);break;
            case 5:Led_Ctrl(LED1, OFF);break;
            case 6:Led_Ctrl(LED2, OFF);break;
            case 7:Led_Ctrl(LED3, OFF);break;
        }
        key_clear_state(KEY_4);
    }
}

void Test_Key()
{
    uint8 key1=9,key2=9,key3=9,key4=9,key5=9,key6=9,key7=9;
    key1=gpio_get_level(P33_4);
    key2=gpio_get_level(P33_5);
    key3=gpio_get_level(P33_6);
    key4=gpio_get_level(P33_7);
    key5=gpio_get_level(P33_8);
    key6=gpio_get_level(P20_9);
    key7=gpio_get_level(P20_8);
    oled_show_uint(0,0,key1,1);
    oled_show_uint(0,1,key2,1);
    oled_show_uint(0,2,key3,1);
    oled_show_uint(0,3,key4,1);
    oled_show_uint(0,4,key5,1);
    oled_show_uint(0,5,key6,1);
    oled_show_uint(0,6,key7,1);
    oled_show_string(60,0,"P33_4");
    oled_show_string(60,1,"P33_5");
    oled_show_string(60,2,"P33_6");
    oled_show_string(60,3,"P33_7");
    oled_show_string(60,4,"P33_8");
    oled_show_string(60,5,"P20_9");
    oled_show_string(60,6,"P20_8");
}
