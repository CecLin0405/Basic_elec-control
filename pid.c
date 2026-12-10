#include "pid.h"
#include <math.h>

// PID核心算法

// 位置环（外环）
void PID_Calc_Out(PID_TypeDef *pid)
{// 计算误差
    pid->e = pid->target - pid->current;
    // 比例P
    pid->p_out = pid->Kp * pid->e;
    // 积分I
    // 积分分离（包含限幅）
    if (fabs(pid->e) < pid->I_Band)
    {pid->i_out += pid->Ki * pid->e; 
        // 限幅
        if (pid->i_out > pid->IntegralLimit)
        {pid->i_out = pid->IntegralLimit;
        }
        else if (pid->i_out < -pid->IntegralLimit)
        {pid->i_out = -pid->IntegralLimit;
        }
    }
    else
    {pid->i_out = 0; // 不启用
    }
    // 微分D
    // 微分先行
    pid->d_out = pid->Kd * (pid->last_current - pid->current);
    // 总输出
    pid->total_out = pid->p_out + pid->i_out + pid->d_out;
    // 输出限幅
    if (pid->total_out > pid->MaxOutput)
    {pid->total_out = pid->MaxOutput;
    }
    else if (pid->total_out < -pid->MaxOutput)
    {pid->total_out = -pid->MaxOutput;
    }
    // 更新
    pid->last_e = pid->e;
    pid->last_current = pid->current;
}
// 速度环（内环）
void PID_Calc_In(PID_TypeDef *pid)
{// 计算误差
    pid->e = pid->target - pid->current;
    // 比例P
    pid->p_out = pid->Kp * pid->e;
    // 积分I
    // 积分分离（包含限幅）
    if (fabs(pid->e) < pid->I_Band)
    {pid->i_out += pid->Ki * pid->e; 
        // 限幅
        if (pid->i_out > pid->IntegralLimit)
        {pid->i_out = pid->IntegralLimit;
        }
        else if (pid->i_out < -pid->IntegralLimit)
        {pid->i_out = -pid->IntegralLimit;
        }
    }
    else
    {pid->i_out = 0; // 不启用
    }
    // 微分D
    pid->d_out = pid->Kd * (pid->e - pid->last_e);
    // 总输出
    pid->total_out = pid->p_out + pid->i_out + pid->d_out;
    // 输出限幅
    if (pid->total_out > pid->MaxOutput)
    {pid->total_out = pid->MaxOutput;
    }
    else if (pid->total_out < -pid->MaxOutput)
    {pid->total_out = -pid->MaxOutput;
    }
    // 更新
    pid->last_e = pid->e;
    pid->last_current = pid->current;
}
