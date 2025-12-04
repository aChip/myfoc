//
// Created by MikaSuomi on 2024/7/20.
//
#include "stdint.h"
#include "main.h"
#include "stdbool.h"
#ifndef STEPFOCCTR_MT6816_H
#define STEPFOCCTR_MT6816_H


typedef struct{
    //采集数据
    uint16_t	initial_data; //初始值
    bool        real_flag; //校验
    bool        mag_flag;  //磁编码有效
    //输出数据
    uint16_t initial_angle;
    uint16_t	elc_angle;//校准角度

}MT6816;
void MT6816_Get_MagData(void);
extern MT6816 MyMt6816;
void Mt6818_initial(void);
void GetFocMegAngle(void);


#endif //STEPFOCCTR_MT6816_H
