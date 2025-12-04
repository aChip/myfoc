//
// Created by MikaSuomi on 2024/7/20.
//
#include"main.h"
#include"stdio.h"
#include "stdbool.h"
#ifndef STEPFOCCTR_CURSIMPLE_H
#define STEPFOCCTR_CURSIMPLE_H

#define AD_TO_CURRENT   0.00402832  //3.3/4096/AMP/RS`  3.3/4096/20/0.01`

typedef  struct {
    uint32_t adDmaValue[4];			//DMA原始数据
    int adValue[4];					//电流实际AD值

    float Ialph;  //A相电流
    float Ibeta;//B相电流
    float IABS;//电流模值
    uint16_t IalphOffset;  //A相电流偏移
    uint16_t IbetaOffset;//B相电流偏移
    bool CurCailtrigger;  //A相电流偏移标志
} MotorCur;

extern  MotorCur MyMotorCur ;
void CurSimpleStartOnce(void);
void CurSimpleStorage(void);
void GetCurPhaseAB(void);
float IIRLowPassFilter0(float input);
float IIRLowPassFilter1(float input);

#endif //STEPFOCCTR_CURSIMPLE_H


