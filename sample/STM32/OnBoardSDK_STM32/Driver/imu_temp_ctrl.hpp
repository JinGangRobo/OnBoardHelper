#ifndef IMU_TEMP_CTRL_HPP
#define IMU_TEMP_CTRL_HPP

#include "BMI088Middleware.h"
#include "pid.h"

static Pid_parameter bmi088_temp_pid = { 1600.0f, 0.2f,    0.0f,
                                         4400.0f, 4000.0f, 4500.0f };
static Pid_error     bmi088_temp_err;

static bool first_temperate = 0;

inline void
imu_temp_control(fp32 temp)
{
  uint16_t       tempPWM;
  fp32           pid_out;
  static uint8_t temp_constant_time = 0;
  if (first_temperate)
  {
    pid_out =
      Position_Type_PID(&bmi088_temp_err, &bmi088_temp_pid, temp, 45.0f);
    if (pid_out < 0.0f)
    {
      pid_out = 0.0f;
    }
    tempPWM = (uint16_t)pid_out;
    heater_pwm_set(tempPWM);
  }
  else
  {
    // 在没有达到设置的温度，一直最大功率加热
    // in beginning, max power
    if (temp > 39.9f)
    {
      temp_constant_time++;
      if (temp_constant_time > 200)
      {
        // 达到设置温度，将积分项设置为一半最大功率，加速收敛
        //
        first_temperate = 1;
        // imu_temp_pid.Iout = MPU6500_TEMP_PWM_MAX / 2.0f;
      }
    }

    heater_pwm_set(MPU6500_TEMP_PWM_MAX - 1);
  }
}

#endif