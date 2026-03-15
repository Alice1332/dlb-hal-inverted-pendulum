#include "pid.h"

void PID_Update(PID_t *p)
{
    /* 保存上一拍误差，供微分项使用。 */
    p->Error1 = p->Error0;
    p->Error0 = p->Target - p->Actual;

    if (p->Ki != 0.0f)
    {
        /* 仅在 Ki 非零时积分。 */
        p->ErrorInt += p->Error0;
    }
    else
    {
        p->ErrorInt = 0.0f;
    }

    /* 位置式 PID 输出。 */
    p->Out = p->Kp * p->Error0
           + p->Ki * p->ErrorInt
           + p->Kd * (p->Error0 - p->Error1);

    /* 输出限幅，避免执行器指令越界。 */
    if (p->Out > p->OutMax) { p->Out = p->OutMax; }
    if (p->Out < p->OutMin) { p->Out = p->OutMin; }
}
