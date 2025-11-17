#ifndef PID_H
#define PID_H
#include <stdint.h>
enum PID_MODE
{
    PID_POSITION = 0,
    PID_DELTA = 1,      // 增量式PID
};

typedef struct
{
    uint8_t mode;
    
    float Kp;
    float Ki;
    float Kd;

    float max_out;  
    float max_iout; 

    float set;
    float fdb;

    float out;
    float Pout;
    float Iout;
    float Dout;
    float Dbuf[3];  
    float error[3];
    
    // 增量式PID所需变量
    float delta_u;      // 输出增量
} pid_type_def;

extern void PID_init(pid_type_def *pid, uint8_t mode, const float PID[3], float max_out, float max_iout);
extern float PID_calc(pid_type_def *pid, float ref, float set);
extern void PID_clear(pid_type_def *pid);

#endif
