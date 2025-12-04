//
// Created by MikaSuomi on 2024/7/21.
//

#include "StepSvpwm.h"
#include "tim.h"
#define  abs(x) ((x)>0? (x):(-(x)))

#define  TIMINS  htim2
#define  MOTORAP  TIM_CHANNEL_1
#define  MOTORAN  TIM_CHANNEL_2
#define  MOTORBP  TIM_CHANNEL_3
#define  MOTORBN  TIM_CHANNEL_4

StepSvpwm MyStepSvpwm;
/**
  * @brief  svpwm初始化
  * @param  NULL
  * @retval NULL
**/
void SVPWMInit(void)
{
    MyStepSvpwm.Udc = UDC;
    MyStepSvpwm.Ts = TS;
    MyStepSvpwm.outMax = UMAX;
    MyStepSvpwm.outIMax = IMAX;

    MyStepSvpwm.kpq = CURLKPQ;
    MyStepSvpwm.kiq = CURLKIQ;

    MyStepSvpwm.kpd = CURLKPD;
    MyStepSvpwm.kid = CURLKID;


    MyStepSvpwm.FfK= FFK;

    HAL_TIM_PWM_Start(&TIMINS,MOTORAP);
    HAL_TIM_PWM_Start(&TIMINS,MOTORAN);
    HAL_TIM_PWM_Start(&TIMINS,MOTORBP);
    HAL_TIM_PWM_Start(&TIMINS,MOTORBN);

    __HAL_TIM_SET_COMPARE(&TIMINS, TIM_CHANNEL_1, TS);
    __HAL_TIM_SET_COMPARE(&TIMINS, TIM_CHANNEL_2, TS);
    __HAL_TIM_SET_COMPARE(&TIMINS, TIM_CHANNEL_3, TS);
    __HAL_TIM_SET_COMPARE(&TIMINS, TIM_CHANNEL_4, TS);
}


/**
  * @brief  设置矢量调试比
  * @param  NULL
  * @retval NULL
**/
void SVPWMSetDuty(uint16_t duty1,uint16_t duty2,uint16_t duty3,uint16_t duty4)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, duty1);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, duty2);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, duty3);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, duty4);
}

void SVPWMSetDutyBySector(StepSvpwm *StepSvpwm) {
    switch (StepSvpwm->Sector) {
        case 1:
            SVPWMSetDuty(TS-StepSvpwm->Ta,TS,TS-StepSvpwm->Tb,TS);
            break;
        case 2:
            SVPWMSetDuty(TS,TS-StepSvpwm->Ta,TS-StepSvpwm->Tb,TS);
            break;
        case 3:
            SVPWMSetDuty(TS,TS-StepSvpwm->Ta,TS,TS-StepSvpwm->Tb);
            break;
        case 4:
            SVPWMSetDuty(TS-StepSvpwm->Ta,TS,TS,TS-StepSvpwm->Tb);
            break;
        default: SVPWMSetDuty(TS,TS,TS,TS);
            break;
    }
}

/**
  * @brief getIAIB
  * @param  NULL
  * @retval NULL
**/
void GetIAIB(StepSvpwm *StepSvpwm)
{
  StepSvpwm->Ialpha  =MyMotorCur.Ialph;
  StepSvpwm->Ibeta   =MyMotorCur.Ibeta;
}


/**
  * @brief park
  * @brief 反park
  * @param  NULL
  * @retval NULL
**/
void InvParkTransform(StepSvpwm *StepSvpwm)
{
    StepSvpwm->Ualpha = (StepSvpwm->CosTheta*StepSvpwm->Ud - StepSvpwm->SinTheta*StepSvpwm->Uq);
    StepSvpwm->Ubeta =  (StepSvpwm->SinTheta*StepSvpwm->Ud + StepSvpwm->CosTheta*StepSvpwm->Uq);
}
/**
  * @brief park
  * @brief park
  * @retval NULL
**/
void ParkTransform(StepSvpwm *StepSvpwm)
{

  StepSvpwm->id = (StepSvpwm->CosTheta*StepSvpwm->Ialpha + StepSvpwm->SinTheta*StepSvpwm->Ibeta);
  StepSvpwm->iq = (-1*StepSvpwm->SinTheta*StepSvpwm->Ialpha +StepSvpwm->CosTheta*StepSvpwm->Ibeta);


}
/**
  * @brief  矢量调制算法
  * @param  NULL
  * @retval NULL
**/
void SVPWMCtr(StepSvpwm *StepSvpwm) {
    float  ualpha =  abs(StepSvpwm->Ualpha);
    float  ubeta  =  abs(StepSvpwm->Ubeta);
    if((StepSvpwm->Ualpha >=0) && (StepSvpwm->Ubeta >=0)) {
        StepSvpwm->Sector = 1;
    } else if ((StepSvpwm->Ualpha <0) &&(StepSvpwm->Ubeta >=0)) {
        StepSvpwm->Sector = 2;
    } else if((StepSvpwm->Ualpha <0) &&(StepSvpwm->Ubeta <0)) {
        StepSvpwm->Sector = 3;
    } else if((StepSvpwm->Ualpha >=0) &&(StepSvpwm->Ubeta <0)) {
        StepSvpwm->Sector = 4;
    }
    StepSvpwm->Ta = (uint16_t)(ualpha/StepSvpwm->Udc*StepSvpwm->Ts);
    StepSvpwm->Tb = (uint16_t)(ubeta/StepSvpwm->Udc*StepSvpwm->Ts);
}

/**
  * @brief  Foc角度
  * @param  NULL
  * @retval NULL
**/
void SetFocAngle(StepSvpwm *StepSvpwm,int32_t angle){
    StepSvpwm->SinTheta = sindata[angle& (0x000003FF)];
    StepSvpwm->CosTheta = sindata[(angle+256) & (0x000003FF)];
}
/**
  * @brief  Foc Ud Uq
  * @param  NULL
  * @retval NULL
**/
void SetFocUdUq(StepSvpwm *StepSvpwm,float Ud,float Uq){
  if(Uq > StepSvpwm->outMax)return;
  if(Uq<-StepSvpwm->outMax)return;
  if(Ud > StepSvpwm->outMax)return;
  if(Ud<-StepSvpwm->outMax)return;
    StepSvpwm->Uq = Uq;
    StepSvpwm->Ud = Ud;
}

/**
  * @brief  Foc Idtar Iqtar
  * @param  NULL
  * @retval NULL
**/
void SetFocTarIdIq(StepSvpwm *StepSvpwm,float id_tar,float iq_tar){
  if(id_tar > StepSvpwm->outIMax)return;
  if(id_tar<-StepSvpwm->outIMax)return;
  if(iq_tar > StepSvpwm->outIMax)return;
  if(iq_tar<-StepSvpwm->outIMax)return;
  StepSvpwm->id_tar = id_tar;
  StepSvpwm->iq_tar= iq_tar;
}

/**
  * @brief  电流环PID
  * @param  NULL
  * @retval NULL
**/

void CurrentPIControlQ(StepSvpwm *StepSvpwm)
{
  StepSvpwm->qbias = StepSvpwm->iq_tar - StepSvpwm->iq;
  //计算PID输出值i,q
  StepSvpwm->Uq = StepSvpwm->kpq*StepSvpwm->qbias  + StepSvpwm->kiq * StepSvpwm->qInter;
  //积分限幅 dq
  StepSvpwm->qInter += StepSvpwm->qbias;
  if (StepSvpwm->qInter >  abs(UMAX)) {
    StepSvpwm->qInter =  abs(UMAX);
  }
  if (StepSvpwm->qInter < -abs(UMAX)) {
    StepSvpwm->qInter = -abs(UMAX);
  }
  StepSvpwm->qlastBias = StepSvpwm->qbias;
  if (StepSvpwm->Uq > abs(UMAX)) {
    StepSvpwm->Uq = abs(UMAX);
  }
  if (StepSvpwm->Uq < -abs(UMAX)) {
    StepSvpwm->Uq = -abs(UMAX);
  }
}


void CurrentPIControlD(StepSvpwm *StepSvpwm){

  //计算偏差id
  StepSvpwm->dbias = StepSvpwm->id_tar - StepSvpwm->id;
//  StepSvpwm->Ud =0;
  StepSvpwm->Ud = StepSvpwm->kpd*StepSvpwm->dbias + StepSvpwm->kid * StepSvpwm->dInter;
  StepSvpwm->dInter += StepSvpwm->dbias;
  if (StepSvpwm->dInter > abs(UMAX)) {
    StepSvpwm->dInter = abs(UMAX);
  }
  if (StepSvpwm->dInter < -abs(UMAX)) {
    StepSvpwm->dInter = -abs(UMAX);
  }
  StepSvpwm->dlastBias = StepSvpwm->dbias;
  if (StepSvpwm->Ud > abs(UMAX)) {
    StepSvpwm->Ud = abs(UMAX);
  }
  if (StepSvpwm->Ud < -abs(UMAX)) {
    StepSvpwm->Ud = -abs(UMAX);
  }
}


void SetFocwSpeed(StepSvpwm *StepSvpwm,float  wspeed){
  StepSvpwm->wspeed = wspeed;
}

/**
  * @brief  电流环前馈
  * @param  NULL
  * @retval NULL
**/
void FocCurrentFeedForward(StepSvpwm *StepSvpwm)
{

    StepSvpwm->Udff = -StepSvpwm->wspeed*(Ls*StepSvpwm->iq)*StepSvpwm->FfK;
    StepSvpwm->Uqff =  StepSvpwm->wspeed*(Ls*StepSvpwm->id+Flux)*StepSvpwm->FfK;

    if (StepSvpwm->Udff > abs(UFFMAXD)) {
        StepSvpwm->Udff = abs(UFFMAXD);
    }
    if (StepSvpwm->Udff < -abs(UFFMAXD)) {
        StepSvpwm->Udff = -abs(UFFMAXD);
    }
    if (StepSvpwm->Uqff > abs(UFFMAXQ)) {
        StepSvpwm->Uqff = abs(UFFMAXQ);
    }
    if (StepSvpwm->Uqff < -abs(UFFMAXQ)) {
        StepSvpwm->Uqff = -abs(UFFMAXQ);
    }

    StepSvpwm->Ud += StepSvpwm->Udff ;
    StepSvpwm->Uq += StepSvpwm->Uqff ;
    if (StepSvpwm->Ud > abs(UMAX)) {
      StepSvpwm->Ud = abs(UMAX);
    }
    if (StepSvpwm->Ud < -abs(UMAX)) {
      StepSvpwm->Ud = -abs(UMAX);
    }
    if (StepSvpwm->Uq > abs(UMAX)) {
      StepSvpwm->Uq = abs(UMAX);
    }
    if (StepSvpwm->Uq < -abs(UMAX)) {
      StepSvpwm->Uq = -abs(UMAX);
    }
}


/**
  * @brief  Foc开环
  * @param  NULL
  * @retval NULL
**/
void FocOpenLoopCtr(StepSvpwm *StepSvpwm,int32_t angle)
{
    SetFocAngle(StepSvpwm,angle);
    GetIAIB(&MyStepSvpwm);
    ParkTransform(&MyStepSvpwm);
    InvParkTransform(StepSvpwm);
    SVPWMCtr(StepSvpwm);
    SVPWMSetDutyBySector(StepSvpwm);
}


/**
  * @brief  Foc电流环
  * @param  NULL
  * @retval NULL
**/
void FocCurrentCtr(StepSvpwm *StepSvpwm,int32_t angle,float wspeed)
{
  SetFocAngle(StepSvpwm,angle);
  SetFocwSpeed(StepSvpwm,wspeed);
  GetIAIB(StepSvpwm);
  ParkTransform(StepSvpwm);
  CurrentPIControlQ(StepSvpwm);
  CurrentPIControlD(StepSvpwm);
  FocCurrentFeedForward(StepSvpwm);
  InvParkTransform(StepSvpwm);
  SVPWMCtr(StepSvpwm);
  SVPWMSetDutyBySector(StepSvpwm);
}

