//
// Created by MikaSuomi on 2024/7/20.
//

#include "CurSimple.h"
#include "adc.h"



MotorCur MyMotorCur = {0};
/**
  * @brief 开始一次DMA转换
  * @param  NULL
  * @return NULL
**/
void CurSimpleStartOnce(void)
{
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)MyMotorCur.adDmaValue, 2);
}

/**
  * @brief 存储DMA获取到的数据
  * @param  NULL
  * @return NULL
**/
void CurSimpleStorage(void)
{
    MyMotorCur.adValue[0] = MyMotorCur.adDmaValue[0]-1979;
    MyMotorCur.adValue[1] = MyMotorCur.adDmaValue[1]-1980;
}

void GetCurPhaseAB(){
  MyMotorCur.Ialph =  (float)(MyMotorCur.adValue[0]*AD_TO_CURRENT);
  MyMotorCur.Ibeta =  (float)(MyMotorCur.adValue[1]*AD_TO_CURRENT);

}

/**
  * @brief IIR
  * @param  NULL
  * @return NULL
**/
float IIRLowPassFilter0(float input) {
  static float output = 0;
  output = 0.99f*output + 0.01f*input;
  return output;
}
float IIRLowPassFilter1(float input) {
  static float output = 0;
  output = 0.99f*output + 0.01f*input;
  return output;
}

