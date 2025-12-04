//
// Created by MikaSuomi on 2025/4/2.
//

#include "ElcAngCail.h"

#define  abs(x) ((x)>0? (x):(-(x)))
ElcAngCail MyElcAngCail;

/**
  * @brief  电机开环旋转
  * @param  NULL
  * @retval NULL
**/

void MotorOpen(int32_t Step,uint16_t Cur){
  MyStepSvpwm.Uq = Cur/1000.0;//A
  MyStepSvpwm.Ud = 0;
  FocOpenLoopCtr(&MyStepSvpwm,Step);
}


/**
  * @brief  电机校准
  * @param  NULL
  * @retval NULL
**/

void MotorCail(){
  #define CailSpeed     	1		//校准速度(用于精确的数据采集)
  #define CailCur			2000		//校准电流（mA）
  if(MyElcAngCail.CailEnable==false)return;
  switch (MyElcAngCail.CailStatue) {
    case 0:
          //初始化电机  先将电机输出到一圈位置
          MyElcAngCail.CailStepOut  =   STEP*STEP_NUM;
          MotorOpen(MyElcAngCail.CailStepOut,CailCur);
          MyElcAngCail.CailStatue = 1;
          break;
      case 1:
          //先正转一圈
          MyElcAngCail.CailStepOut += CailSpeed;
          MotorOpen(MyElcAngCail.CailStepOut,CailCur);
          if(MyElcAngCail.CailStepOut==STEP*STEP_NUM*2)
          {
              MyElcAngCail.CailStepOut = STEP*STEP_NUM;
              MyElcAngCail.CailStatue = 2;
          }
          break;
      case 2:
          //正转一圈，每隔Step采集一次数据
        if(MyElcAngCail.CailStepOut%STEP==0){
          MyElcAngCail.CailData[(MyElcAngCail.CailStepOut-STEP*STEP_NUM)/STEP] =  MyMt6816.initial_data;
        }
        MyElcAngCail.CailStepOut+= CailSpeed;
        MotorOpen(MyElcAngCail.CailStepOut,CailCur);

        if(MyElcAngCail.CailStepOut>STEP*STEP_NUM*2){
          MyElcAngCail.CailStatue = 3;
        }
          break;
      case 3:
          //多前进20步，消除死区
        MyElcAngCail.CailStepOut+= CailSpeed;
        MotorOpen(MyElcAngCail.CailStepOut,CailCur);
        if(MyElcAngCail.CailStepOut== (STEP*STEP_NUM*2+20*STEP)){
          MyElcAngCail.CailStatue = 4;
        }
          break;
    case 4:
      //回退到两圈位置
      MyElcAngCail.CailStepOut-= CailSpeed;
      MotorOpen(MyElcAngCail.CailStepOut,CailCur);
      if(MyElcAngCail.CailStepOut== STEP*STEP_NUM*2){
        MyElcAngCail.CailStatue = 5;
      }
      break;
    case 5:
      //反向测量
      if(MyElcAngCail.CailStepOut%STEP==0){
        MyElcAngCail.CailDataR[(MyElcAngCail.CailStepOut-STEP*STEP_NUM)/STEP] =  MyMt6816.initial_data;
      }
      MyElcAngCail.CailStepOut-= CailSpeed;
      MotorOpen(MyElcAngCail.CailStepOut,CailCur);

      if(MyElcAngCail.CailStepOut<STEP*STEP_NUM){
        MyElcAngCail.CailStatue = 6;
      }
      break;
    case 6:
          //计算
        MotorOpen(0,0);
          break;
  }
}

/**
  * @brief  电机校准打印
  * @param  NULL
  * @retval NULL
**/

void MotorCailDataPrint(){
  if((MyElcAngCail.CailStatue!=6))return;
  //先把数组通过usb打印出来看看

  for(int i=0;i<STEP_NUM;i++){
    usb_printf("data=%d\r\n",MyElcAngCail.CailData[i]);
    HAL_Delay(50);
  }
  MyElcAngCail.CailEnable=false;
  MyElcAngCail.CailStatue=0;
}

/**
  * 取循环差
  * @param  NULL
  * @retval NULL
**/
int32_t CycleSub(int32_t a, int32_t b, int32_t cyc)
{
  int32_t sub_data;

  sub_data = a - b;
  if(sub_data > (cyc >> 1))		sub_data -= cyc;
  if(sub_data < (-cyc >> 1))	sub_data += cyc;
  return sub_data;
}
/**
  * 取余数
  * @param  NULL
  * @retval NULL
**/
uint32_t CycleRem(uint32_t a,uint32_t b)
{
  return (a+b)%b;
}

/**
  * 取循环平均值
  * @param  NULL
  * @retval NULL
**/
int32_t CycleAverage(int32_t a, int32_t b, int32_t cyc)
{
  int32_t sub_data;
  int32_t ave_data;

  sub_data = a - b;
  ave_data = (a + b) >> 1;

  if(abs(sub_data) > (cyc >> 1))
  {
    if(ave_data >= (cyc >> 1))	ave_data -= (cyc >> 1);
    else												ave_data += (cyc >> 1);
  }
  return ave_data;
}


/**
  * @brief  非线性校准解算
  * @param  NULL
  * @retval NULL
**/
void MotorCailCalc(){
  uint16_t i=0;
  int32_t		sub_data;		//用于各个算差
  if((MyElcAngCail.CailStatue!=6))return;

  //获取正向和方向对应点位平均值
  for(i=0; i<STEP_NUM+1; i++){
    MyElcAngCail.CailData[i] = (uint16_t)CycleAverage((int32_t)MyElcAngCail.CailData[i], (int32_t)MyElcAngCail.CailDataR[i], MEG);
  }


  for(i=0; i<STEP_NUM; i++){
    sub_data = (int32_t)MyElcAngCail.CailData[i+1] - (int32_t)MyElcAngCail.CailData[i];
    if(sub_data < 0){//跨零点
      MyElcAngCail.Zerox = i;//使用零点前的数据
      MyElcAngCail.Zeroy = (MEG-1) -MyElcAngCail.CailData[MyElcAngCail.Zerox];
    }
  }
  //非线性校准
  int32_t subdata = 0;
  int32_t step_x, step_y;
  uint16_t data_u16 = 0;
  MyElcAngCail.Count = 0;
  FlashEraseData();		//擦除数据区
  FlashWriteDataBegin();		//开始写数据区
    for(step_x = MyElcAngCail.Zerox; step_x < MyElcAngCail.Zerox + STEP_NUM + 1; step_x++){
      subdata = CycleSub(	MyElcAngCail.CailData[CycleRem(step_x+1, STEP_NUM)],
                            MyElcAngCail.CailData[CycleRem(step_x,   STEP_NUM)],
                            MEG);
      if(step_x == MyElcAngCail.Zerox){//零点边缘校准
        for(step_y = MyElcAngCail.Zeroy; step_y < subdata; step_y++){
          data_u16 = CycleRem(	STEP * step_x + STEP * step_y / subdata,
                                STEP_NUM*STEP);
          FlashWriteData16( data_u16);
          MyElcAngCail.Count++;
        }
      }
      else if(step_x == MyElcAngCail.Zerox + STEP_NUM){//结束边缘
        for(step_y = 0; step_y < MyElcAngCail.Zeroy; step_y++){
          data_u16 = CycleRem(	STEP * step_x + STEP * step_y / subdata,
                                STEP_NUM*STEP);
          FlashWriteData16( data_u16);
          MyElcAngCail.Count++;
        }
      }
      else{//中间
        for(step_y = 0; step_y < subdata; step_y++){
          data_u16 = CycleRem(	STEP * step_x + STEP * step_y / subdata,
                                STEP_NUM*STEP);
          FlashWriteData16( data_u16);
          MyElcAngCail.Count++;
        }
      }
    }
    FlashWriteDataEnd();		//结束写数据区

    if(MyElcAngCail.Count!= MEG){
      usb_printf("Error Cail%d\r\n",MyElcAngCail.CailStatue);
      return;
    }
    usb_printf("Successful Cail\r\n");
//    for (size_t i = 0; i < (1u << 14); ++i) {
//    usb_printf("cali%d=%d\r\n",i,*(__IO uint16_t *)(FLASH_USER_START_ADDR + i * 2));
//    HAL_Delay(1);
//    }

  //清理校准信号
  MyElcAngCail.CailStatue = 0;
  MyElcAngCail.CailEnable = false;			//清除校准触发
}
