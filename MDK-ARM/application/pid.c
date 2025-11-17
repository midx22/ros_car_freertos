#include "pid.h"
#include "main.h"

#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }
		
/******************************PID初始化*********************************/
void PID_init(pid_type_def *pid, uint8_t mode, const float PID[3], float max_out, float max_iout)
{
    if (pid == NULL || PID == NULL)	return;
    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->error[0] = pid->error[1] = pid->error[2] = pid->Pout = pid->Iout = pid->Dout = pid->out = 0.0f;
    pid->delta_u = 0.0f;  // 增量式PID变量初始化
}

/******************************PID计算*********************************/
float PID_calc(pid_type_def *pid, float ref, float set)
{
    if (pid == NULL)	return 0.0f;
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;
    if (pid->mode == PID_POSITION){
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    else if (pid->mode == PID_DELTA){
        // 增量式PID计算
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);                              // 比例项
        pid->Iout = pid->Ki * pid->error[0];                                                // 积分项
        pid->Dout = pid->Kd * (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);      // 微分项
        
        // 计算输出增量
        pid->delta_u = pid->Pout + pid->Iout + pid->Dout;
        
        // 限制增量输出
        LimitMax(pid->delta_u, pid->max_iout);
        
        // 累加到总输出
        pid->out += pid->delta_u;
        
        // 限制总输出
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}

/******************************PID清除*********************************/
void PID_clear(pid_type_def *pid)
{
    if (pid == NULL)	return;
    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    pid->fdb = pid->set = 0.0f;
    pid->delta_u = 0.0f;  // 清除增量式PID变量
}
