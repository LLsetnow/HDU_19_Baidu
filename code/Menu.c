#include<code/Menu.h>
#include<stdlib.h>

MT Root;//¸ù½Úµã
MT FirstLevelMenu[9];
MT Iterator;

uint8 RowCursor=0;
uint8 Level=0;

uint16 Dutyfactor=750;
void MainFunc()
{
    oled_show_string(0,RowCursor,">>");
    if(key_get_state(KEY_2)==KEY_SHORT_PRESS){
        oled_show_string(0,RowCursor,"  ");
        RowCursor=(RowCursor+1)%8;
        key_clear_state(KEY_2);
    }
    if(key_get_state(KEY_1)==KEY_SHORT_PRESS){
        oled_show_string(0,RowCursor,"  ");
        RowCursor=(RowCursor+7)%8;
        key_clear_state(KEY_1);
    }

    Iterator->PValue();

    if( key_get_state(KEY_3)==KEY_SHORT_PRESS && Iterator->Level==0 )
    {
        oled_clear();
        switch(RowCursor)
        {
            case 0: Iterator=FirstLevelMenu[1];break;
            case 1: Iterator=FirstLevelMenu[2];break;
            case 2: Iterator=FirstLevelMenu[3];break;
            case 3: Iterator=FirstLevelMenu[4];break;
            default:break;
        }
    }
    if( key_get_state(KEY_2)==KEY_LONG_PRESS && Iterator->Level==1 )
    {
        oled_clear();
        Iterator=Root;
    }

    key_scanner();
    system_delay_ms(30);
}

void Menu_Init()
{
    uint8 i;
    Root=(MT)malloc(sizeof(struct MenuTree));
    Iterator=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[1]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[2]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[3]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[4]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[5]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[6]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[7]=(MT)malloc(sizeof(struct MenuTree));
    FirstLevelMenu[8]=(MT)malloc(sizeof(struct MenuTree));


    Root->Level=0;
    Root->PValue=&MainMenu;
    Root->Father=NULL;
    Root->FirstChild=FirstLevelMenu[1];
    Root->NextSibling=NULL;
    Iterator=Root;
    for( i=1;i<=8;i++) {
        FirstLevelMenu[i]->Level=1;
        if(i!=8){
            FirstLevelMenu[i]->NextSibling=FirstLevelMenu[i+1];
        }
        if(i==1) {
            FirstLevelMenu[1]->Father=Root;
        }
        else {
            FirstLevelMenu[i]->Father=FirstLevelMenu[i-1];
        }
    }
    FirstLevelMenu[1]->PValue=&PID;
    FirstLevelMenu[2]->PValue=&InitParameter;
    FirstLevelMenu[3]->PValue=&SpeedStrategy;
    FirstLevelMenu[4]->PValue=&Test_Hardware;
}

void MainMenu()
{
    oled_show_string(30,0,"PID");
    oled_show_string(30,1,"InitParameter");
    oled_show_string(30,2,"SpeedStrategy");
    oled_show_string(30,3,"Test_Hardware");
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

    if(key_get_state(KEY_3) == KEY_SHORT_PRESS){
        switch(RowCursor)
        {
            case 0: StraightDirectionPID.kp+=1; break;
            case 1: StraightDirectionPID.kd+=1; break;
            case 2: CurveDirectionPID.kp+=1; break;
            case 3: CurveDirectionPID.kd+=1; break;
            case 4: SpeedPID.kp+=1; break;
            case 5: SpeedPID.ki+=0.2; break;
            default: break;
        }
        key_clear_state(KEY_3);
    }
    if(key_get_state(KEY_4) == KEY_SHORT_PRESS){
        switch(RowCursor)
        {
            case 0: StraightDirectionPID.kp-=1; break;
            case 1: StraightDirectionPID.kd-=1; break;
            case 2: CurveDirectionPID.kp-=1; break;
            case 3: CurveDirectionPID.kd-=1; break;
            case 4: SpeedPID.kp-=1; break;
            case 5: SpeedPID.ki-=0.2; break;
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
    oled_show_string(20,0,"Wait to upgrade");
}

void Test_Hardware()
{
    oled_show_string(20,0,"ServoPWM:");
    oled_show_float(90,0,Dutyfactor,2,2);
    if(key_get_state(KEY_3) == KEY_SHORT_PRESS) {Dutyfactor+=1;key_clear_state(KEY_3);}
    if(key_get_state(KEY_4) == KEY_SHORT_PRESS) {Dutyfactor-=1;key_clear_state(KEY_4);}
    Set_Angel(Dutyfactor);
}
