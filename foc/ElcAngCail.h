//
// Created by RiceTeam on 2025/4/2.
//

#ifndef STEPFOCCTR_ELCANGCAIL_H
#define STEPFOCCTR_ELCANGCAIL_H

#include "main.h"

#define STEP  256
#define STEP_NUM  200
#define MEG 16384

typedef  struct {
    bool CailEnable;
    uint8_t CailStatue;
    uint16_t CailData[STEP_NUM+1];
    uint16_t CailDataR[STEP_NUM+1];
    uint32_t CailStepOut;
    uint16_t Zerox;
    uint16_t Zeroy;
    int32_t Count;

} ElcAngCail;

extern ElcAngCail MyElcAngCail;

void MotorOpen(int32_t Step,uint16_t Cur);
void MotorCail(void);
void MotorCailDataPrint(void);
void MotorCailCalc(void);

#endif //STEPFOCCTR_ELCANGCAIL_H
