//
// Created by MikaSuomi on 2024/7/21.
//

#include "stdint.h"
#include "main.h"
#include "sindata.h"

#ifndef STEPFOCCTR_STEPSVPWM_H
#define STEPFOCCTR_STEPSVPWM_H
#define  TS   8000
#define  UDC  24

#define  UMAX 20  //输出限幅Q


#define  UFFMAXQ 10  //前馈限幅
#define  UFFMAXD 10  //前馈限幅

#define IMAX  3  //(A)


#define  CURLKPQ  6.0f
#define  CURLKIQ  0.2f

#define  CURLKPD  6.0f
#define  CURLKID  0.2f


#define Ls  0.0015f
#define Rs  0.6f
#define Flux  0.002f
#define FFK  0.2f


typedef  struct   {

    float Ud;//输入电压
    float Uq;
    float Udff;//输入电压前馈
    float Uqff;
    float FfK;

    float Ualpha;//park变换
    float Ubeta;

    float Udc;//电源电源
    uint16_t Ta;//a轴时间
    uint16_t Tb;//b轴时间
    uint16_t Ts;//计数器计数时间
    uint8_t  Sector;
    float SinTheta;
    float CosTheta;
    float outMax;

     /* cur */
    float Ialpha;
    float Ibeta;

    float id_tar;//dq 目标轴电流
    float iq_tar;
    float outIMax; //最大电流输出

    float id;//dq 轴电流
    float iq;
    float idiir;
    float iqiir;

    /* pid */
    float kpq;
    float kiq;

    float kpd;
    float kid;

    float qbias;
    float qlastBias;
    float qInter;

    float dbias;
    float dInter;
    float dlastBias;

    float wspeed;

} StepSvpwm;

extern StepSvpwm MyStepSvpwm;
void ParkTransform(StepSvpwm *StepSvpwm);
void GetIAIB(StepSvpwm *StepSvpwm);
void  SetFocAngle(StepSvpwm *StepSvpwm,int32_t angle);
void SVPWMInit(void);
void FocOpenLoopCtr(StepSvpwm *StepSvpwm,int32_t angle);
void SetFocUdUq(StepSvpwm *StepSvpwm,float Ud,float Uq);
void FocCurrentCtr(StepSvpwm *StepSvpwm,int32_t angle,float wspeed);
void SetFocTarIdIq(StepSvpwm *StepSvpwm,float id_tar,float iq_tar);
#endif //STEPFOCCTR_STEPSVPWM_H
