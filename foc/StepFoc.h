//
// Created by RiceTeam on 2024/7/22.
//
#include "main.h"
#include "stdio.h"
#ifndef STEPFOCCTR_STEPFOC_H
#define STEPFOCCTR_STEPFOC_H


#define  EST_SPEED_FACTOR 20000
#define  SPEED_SHIFT 5
#define  EST_SPEED_MAX 51200*20


typedef struct {
    int32_t current_angle;         // 当前角度（编码器值）

    int32_t reference_position;    // 参考位置（用于速度计算）
    int32_t previous_angle;        // 上一次采样的角度
    int32_t previous_position;     // 上一次参考位置
    int32_t speed_integral;        // 速度积分项（定点数运算）
    int32_t estimated_speed;       // 估算的实际速度（移位后的值）
    float electrical_speed;        // 电角速度（rad/s）
    int32_t estimated_position;    // 估计的位置（跟踪参考位置）

    int32_t tar_speed;         // 目标速度
    int32_t target_position;       // 目标位置（跟踪目标）

} StepFoc;

extern StepFoc foc;


typedef struct {
    float Kp;            // 比例系数
    float Ki;            // 积分系数
    float Kd;            // 微分系数
    float integral;      // 积分项
    float Sbias;    // 上次误差
    float out;
    float SMax;    // 输出限幅
    float SintegralMax;  // 积分项限幅

} SpeedPID;
extern  SpeedPID MySpeedPid;

//位置环结构体
typedef struct {
    float Kp;            // 比例系数
    float Ki;            // 积分系数
    float Kd;            // 微分系数
    float integral;      // 积分项
    float Lbias;    // 上次误差
    float LbiasLast;    // 上次误差
    float out;
    float LMax;    // 输出限幅
    float LintegralMax;  // 积分项限幅

} LocationPID;
extern  LocationPID MyLocationPid;



void  FOC_Init(void);
void  FOC_GetAngleSpeed(void);
void FOCCurLoopCtr(void);
void SetTarSpeed(int32_t speed);
void FOCSpeedLoopCtr(void);
void SetTarLocation(int32_t location);
void FocLocLoopCtr(void);



#endif //STEPFOCCTR_STEPFOC_H
