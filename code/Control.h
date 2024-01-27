#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_

#include "zf_common_headfile.h"
/**************************************传统PID控制*****************************************/
typedef struct
{
    float    kp;
    float    ki;
    float    kd;
    float    imax;

    float    out_p;
    float    out_i;
    float    out_d;
    float    out;

    float    integrator;
    float    last_error;
    float    last_derivative;
    unsigned long      last_t;
}PID_struct;

extern PID_struct StraightDirectionPID;
extern PID_struct CurveDirectionPID;
extern PID_struct SpeedPID;

void Pid_Init(PID_struct * pid);
void PidValue(void);
float ConstrainFloat(float amt, float low, float high);
float Pid_LocCtrl(PID_struct * pid, float error);
float Pid_IncCtrl(PID_struct * pid, float error);
/**************************************传统PID控制*****************************************/



/**************************************前馈控制*****************************************/
typedef struct
{
    float KP;
    float KD;
    float Filter_Coe;
    float In;
    float Last_In;
    float Filter_In;
    float Out;
} FF_struct;

extern FF_struct SpeedFF;

void FF_Init(FF_struct *FF,float KP,float KD,float Filter_Coe);
void FF_Calculate(FF_struct *FF,float Input);
/**************************************前馈控制*****************************************/



/***************************控制跑车时间*****************************/
extern uint8 RunTimeFlag;
extern int64 RunedTime;//200:1s
extern uint8 ToRunTime;
/***************************控制跑车时间*****************************/



/***************************动态前瞻*****************************/
void DynamicAnchor(void);
/***************************动态前瞻*****************************/



/***************************速度策略*****************************/
extern volatile int16 Set_Ts1;
extern volatile int16 Set_Ts2;
extern volatile int16 Set_Ts3;
extern volatile int16 Set_Ts4;
extern volatile int16 _Speed;
void DynamicSpeed(void);
/***************************速度策略*****************************/



/***************************开闭环切换*****************************/
extern uint8 OpenOrClosedFlag;
/***************************开闭环切换*****************************/
#endif
