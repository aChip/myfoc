//
// Created by MikaSuomi on 2024/7/20.
//
#include "MT6816.h"
#include "spi.h"

#define  DIR 1
//GPIO输出
#define MT6816_CS_H()       HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
#define MT6816_CS_L()       HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);

MT6816 MyMt6816 = {0};
/**
  * @brief  MT6816_SPI采集获取角度数据
  * @param  NULL
  * @return NULL
**/
void MT6816_Get_MagData(void) {
    uint16_t temp = 0;
    uint16_t data_t[2];
    uint16_t data_r[2];
    uint8_t h_count;
    data_t[0] = (0x80 | 0x03) << 8;
    data_t[1] = (0x80 | 0x04) << 8;
    for (uint8_t i = 0; i < 3; i++) {
        //读取SPI数据
        MT6816_CS_L();
        HAL_SPI_TransmitReceive(&hspi1, (uint8_t *) &data_t[0], (uint8_t *) &data_r[0], 1, HAL_MAX_DELAY);
        MT6816_CS_H();
        MT6816_CS_L();
        HAL_SPI_TransmitReceive(&hspi1, (uint8_t *) &data_t[1], (uint8_t *) &data_r[1], 1, HAL_MAX_DELAY);
        MT6816_CS_H();
        temp= ((data_r[0] & 0x00FF) << 8) | (data_r[1] & 0x00FF);
        //奇偶校验
        h_count = 0;
        for (uint8_t j = 0; j < 16; j++) {
            if (temp& (0x0001 << j))
                h_count++;
        }
        if (h_count & 0x01) {
            MyMt6816.real_flag = false;
        } else {
            MyMt6816.real_flag = true;
            break;
        }
    }
    if (MyMt6816.real_flag) {
        MyMt6816.initial_data = temp>> 2;
        MyMt6816.mag_flag = (bool) (temp& (0x0001 << 1));
    }
}

/**
  * @brief  MT6816获取初始角度值
  * @param  NULL
  * @retval NULL
**/
void Mt6818_initial(){
  //设置电机输出到0角度
  SetFocUdUq(&MyStepSvpwm,0,2);
  FocOpenLoopCtr(&MyStepSvpwm,0);
  HAL_Delay(500);
  MT6816_Get_MagData();
  MyMt6816.initial_angle = MyMt6816.initial_data;
  SetFocUdUq(&MyStepSvpwm,0,0);
}



/**
  * @brief  MT6816获取角度数据
  * @param  NULL
  * @retval NULL
**/
uint16_t *ReadCailData = (uint16_t*)FLASH_USER_START_ADDR;
void GetFocMegAngle(void){

  MT6816_Get_MagData();
  MyMt6816.elc_angle = ReadCailData[MyMt6816.initial_data];
//    static uint16_t x;
//    if(x==1023)x=0;
//    else x++;
//    MyMt6816.elc_angle = x;
//  MyMt6816.elc_angle = (uint16_t)(((MyMt6816.initial_data-MyMt6816.initial_angle)>>4)*DIR);
//  MyMt6816.elc_angle  = (MyMt6816.elc_angle*50)&0x3ff;

}

