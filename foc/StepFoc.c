//
// Created by RiceTeam on 2024/7/22.
//

#include "StepFoc.h"
#define  abs(x) ((x)>0? (x):(-(x)))
StepFoc foc;
SpeedPID MySpeedPid;
LocationPID MyLocationPid;

void FOC_Init(void)
{
  MySpeedPid.Kp = 0.15;
  MySpeedPid.Ki = 0.002;
  MySpeedPid.SMax = IMAX;
  //位置环PID参数
  MyLocationPid.Kp = 0.00008;
  MyLocationPid.Ki = 0.00000001;
  MyLocationPid.Kd = 0.00000003;
  MyLocationPid.LMax = IMAX;
}

void FOC_GetAngleSpeed(void)
{
  // 定义局部变量
  static uint8_t is_first_initialization = 1;  // 首次初始化标志
  int32_t angle_diff = 0;                      // 角度差值
  const int32_t angle_range = 51200;           // 编码器角度范围
  const int32_t angle_half_range = angle_range >> 1;  // 半量程值

  // 获取当前编码器角度
  GetFocMegAngle();

  // 首次初始化位置参数
  if(is_first_initialization) {
    foc.current_angle = MyMt6816.elc_angle;
    foc.target_position = foc.current_angle;
    foc.reference_position = foc.current_angle;
    is_first_initialization = 0;
  }

  // 更新历史角度记录
  foc.previous_angle = foc.current_angle;
  foc.current_angle = MyMt6816.elc_angle;

  // 角度回环检测处理
  angle_diff = foc.current_angle - foc.previous_angle;
  if(angle_diff > angle_half_range) {
    angle_diff -= angle_range;
  } else if(angle_diff < -angle_half_range) {
    angle_diff += angle_range;
  }

  // 位置更新计算
  foc.previous_position = foc.reference_position;
  foc.reference_position += angle_diff;

  // 速度估算计算 + 滤波器
  // 使用定点数算法进行速度积分运算
  foc.speed_integral += ((
                                 (int32_t)angle_diff * EST_SPEED_FACTOR) +
                         ((int32_t)(foc.estimated_speed << SPEED_SHIFT) - (int32_t)foc.estimated_speed)
  );

  // 速度值提取（向零取整）
  foc.estimated_speed = foc.speed_integral >> SPEED_SHIFT;
  // 余数保留（向零取整）
  foc.speed_integral -= (foc.estimated_speed << SPEED_SHIFT);

  // 电角速度计算（单位：rad/s）
  foc.electrical_speed = (foc.estimated_speed * 6.28f) / 1024;
  foc.estimated_position = foc.reference_position;  // 更新估计位置
}



void FOCCurLoopCtr(void){
  FOC_GetAngleSpeed();
  FocCurrentCtr(&MyStepSvpwm,foc.estimated_position+256,foc.electrical_speed);
}

void  SpeedPIDControl(SpeedPID *speedPid ,int32_t TarSpeed,int32_t Speed){
  speedPid->Sbias = (TarSpeed-Speed)/20000.0f;
  if(speedPid->Sbias>200.0f)speedPid->Sbias = 200.0f;
  if(speedPid->Sbias<-200.0f)speedPid->Sbias = -200.0f;

  speedPid->out  =   speedPid->Kp*speedPid->Sbias+speedPid->Ki*speedPid->integral;
  speedPid->integral+=speedPid->Sbias;
  if(speedPid->integral>1000.0f)speedPid->integral = 1000.0f;
  if(speedPid->integral<-1000.0f)speedPid->integral = -1000.0f;

  if(speedPid->out>speedPid->SMax)speedPid->out=speedPid->SMax;
  if(speedPid->out<-speedPid->SMax)speedPid->out=-speedPid->SMax;
}


void SetTarSpeed(int32_t speed){
  //限制幅度
  if(speed>EST_SPEED_MAX)speed = EST_SPEED_MAX;
  if(speed<-EST_SPEED_MAX)speed = -EST_SPEED_MAX;
  foc.tar_speed = speed;
}

void FOCSpeedLoopCtr(void){
  static uint8_t cnt = 0;
  static float Iq = 0;
  FOC_GetAngleSpeed();
  if(cnt++ > 4){
    cnt = 0;
    SpeedPIDControl(&MySpeedPid,foc.tar_speed, foc.estimated_speed);
    Iq =MySpeedPid.out;
    SetFocTarIdIq(&MyStepSvpwm,0,Iq);
  }
  FocCurrentCtr(&MyStepSvpwm,foc.estimated_position+256,foc.electrical_speed);
};


//位置环
void SetTarLocation(int32_t location){
  //限制幅度
  foc.target_position += location;
}


void LocationPIDControl(LocationPID *locationPid ,int32_t TarLocation,int32_t Location) {
  locationPid->Lbias = TarLocation - Location;
  if (locationPid->Lbias > 3200)locationPid->Lbias = 3200;
  if (locationPid->Lbias < -3200)locationPid->Lbias = -3200;

  locationPid->out = locationPid->Kp * locationPid->Lbias + locationPid->Ki * locationPid->integral +
                     locationPid->Kd * (locationPid->Lbias - locationPid->LbiasLast);
  locationPid->integral += locationPid->Lbias;
  if (locationPid->integral > 51200 * 200)locationPid->integral = 51200 * 200;
  if (locationPid->integral < -51200 * 200)locationPid->integral = -51200 * 200;
  locationPid->LbiasLast = locationPid->Lbias;
  if (locationPid->out > locationPid->LMax)locationPid->out = locationPid->LMax;
  if (locationPid->out < -locationPid->LMax)locationPid->out = -locationPid->LMax;
}




void FocLocLoopCtr(void){
  static uint8_t cnt = 0;
  static float Iq = 0;
  FOC_GetAngleSpeed();
  if(cnt++ > 4){
    cnt = 0;
    LocationPIDControl(&MyLocationPid,foc.target_position, foc.estimated_position);
    Iq =MyLocationPid.out;
    SetFocTarIdIq(&MyStepSvpwm,0,Iq);
  }
  FocCurrentCtr(&MyStepSvpwm,foc.estimated_position+256,foc.electrical_speed);
}
