/* 电脑端教学实验。只运行控制函数，不访问串口、定时器或电机。 */
#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "control.h"
#include "car_config.h"
#include "deadzone.h"
#include "wheel_sync.h"
#include "yaw_hold.h"

int main(void)
{
    puts("case,ms,fresh,action,ref,speed,integral,goal,angle,rate,diff,left,right,finalL,finalR");
    for (int id=0; id<6; ++id)
    {
        Controller c={.mode=MODE_SPEED};
        WheelSync sync={0};
        Attitude a={0};
        WheelSpeed v={0};
        for (int i=1; i<=30; ++i)
        {
            const char key=i==1 ? "WSR000"[id] : 0;
            const bool fresh=(i%SPEED_DIVIDER)==0;
            /* 0/1/2 分别发 W、S、R。3 向前漂，4 和 5 前倾相同但角速度相反。 */
            if (id==3 && fresh) { v=wheel_speed_from_counts(-39,39); }
            if (id>=4) { a.angle_deg=3; a.accel_deg=3; a.rate_dps=id==4? 20.0f:-20.0f; }
            control_command(&c,key=='0'?0:key,&a);
            MotorOutput m=control_step(&c,&a,v,fresh);
            MotorOutput b=deadzone_wheels(m);
            MotorOutput s=wheel_sync_step(&sync,&c,&a,v,fresh,b);
            MotorOutput z=yaw_hold(&c,&a,b,s);
            printf("%d,%u,%d,%c,%.8f,%.6f,%.8f,%.8f,%.3f,%.2f,%.6f,%d,%d,%d,%d\n",
                   id,(unsigned)i*CONTROL_MS,(int)fresh,c.tap?c.tap:'-',
                   c.target_rps,(v.left_rps+v.right_rps)*0.5f,c.speed_integral,
                   c.target_deg,a.angle_deg,a.rate_dps,c.diff_pwm,m.left,m.right,z.left,z.right);
            if (i==5 && id==3) { assert(fabsf(c.target_deg+2.95f)<0.001f && m.left==162); }
            if (i==5 && id==4) { assert(m.left==215); }
            if (i==5 && id==5) { assert(m.left==115); }
        }
    }
    return 0;
}