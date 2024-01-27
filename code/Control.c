#include <code/Control.h>
/***************************PID*****************************/
PID_struct SpeedPID;
PID_struct StraightDirectionPID;
PID_struct CurveDirectionPID;

float ConstrainFloat(float amt, float low, float high)
{
    return ((amt)<(low)?(low):((amt)>(high)?(high):(amt)));
}

void PidValue(void)
{
    StraightDirectionPID.kp = 10;
    StraightDirectionPID.ki = 0;
    StraightDirectionPID.kd = 0;
    StraightDirectionPID.imax = 100;

    CurveDirectionPID.kp = 2.4;
    CurveDirectionPID.ki = 0;
    CurveDirectionPID.kd = 12.0;
    CurveDirectionPID.imax = 90;

    SpeedPID.kp = 40;
    SpeedPID.ki = 0.05;
    SpeedPID.kd = 0;
    SpeedPID.imax = 100;
}

void Pid_Init(PID_struct * pid)
{
    pid->kp        = 0;
    pid->ki        = 0;
    pid->kd        = 0;
    pid->imax      = 0;
    pid->out_p     = 0;
    pid->out_i     = 0;
    pid->out_d     = 0;
    pid->out       = 0;
    pid->integrator= 0;
    pid->last_error= 0;
    pid->last_derivative   = 0;
    pid->last_t    = 0;
}


float Pid_LocCtrl(PID_struct * pid, float error)//位置式
{
    pid->integrator += error;
    ConstrainFloat(pid->integrator, -pid->imax, pid->imax);
    pid->out_p = pid->kp * error;
    pid->out_i = pid->ki * pid->integrator;
    pid->out_d = pid->kd * (error - pid->last_error);
    pid->last_error = error;
    pid ->out = pid->out_p + pid->out_i + pid->out_d;
    return pid->out;
}


float Pid_IncCtrl(PID_struct * pid, float error)//增量式
{
    pid->out_p = pid->kp * (error - pid->last_error);
    pid->out_i = pid->ki * error;
    pid->out_d = pid->kd * ((error - pid->last_error) - pid->last_derivative);
    pid->last_derivative = error - pid->last_error;
    pid->last_error = error;
    pid->out += pid->out_p + pid->out_i + pid->out_d;
    return pid->out;
}
/***************************PID*****************************/


/***************************前馈*****************************/
FF_struct SpeedFF;

void FF_Init(FF_struct *FF,float KP,float KD,float Filter_Coe)
{
    FF->KP=KP;
    FF->KD=KD;
    FF->Filter_Coe=Filter_Coe;
    FF->In=0;
    FF->Last_In=0;
    FF->Filter_In=0;
    FF->Out=0;
}

void FF_Calculate(FF_struct *FF,float Input)
{
    FF->In=Input;
    FF->Filter_In=FF->Filter_Coe*FF->Filter_In+(1-FF->Filter_Coe)*FF->Last_In;
    FF->Out=FF->In*FF->KP+(FF->In-FF->Filter_In)*FF->KD;
    FF->Last_In=FF->In;
}
/***************************前馈*****************************/


/***************************控制跑车时间*****************************/
uint8 RunTimeFlag=0;
int64 RunedTime=0;//200:1s
uint8 ToRunTime=15;//单位S
/***************************控制跑车时间*****************************/


/***************************动态前瞻*****************************/
void DynamicAnchor()
{
    return;
}
/***************************动态前瞻*****************************/


/***************************速度策略*****************************/
volatile int16 Set_Ts1=400;
volatile int16 Set_Ts2=320;
volatile int16 Set_Ts3=256;
volatile int16 Set_Ts4=205;
volatile int16 _Speed=80;
void DynamicSpeed()
{
    return;
}
/***************************速度策略*****************************/


/***************************开闭环切换*****************************/
uint8 OpenOrClosedFlag=1;
/***************************开闭环切换*****************************/
