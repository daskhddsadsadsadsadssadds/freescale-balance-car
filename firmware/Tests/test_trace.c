#include "../User/Board/imu_trace.c"
#include "loops.h"
#include "deadzone.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    Controller c={.mode=MODE_SPEED};
    Attitude p={.yaw_dps=-12.34f};
    MotorOutput out={0};
    WheelSpeed w={0};
    for(int i=0;i<510;i++) speed_trace_sample(0,&c,&p,w,out,false,0,0);
    assert(speed_count==10);
    c.mode=MODE_IDLE;
    speed_trace_sample(0,&c,&p,w,out,false,0,0);
    assert(speed_count==0);
    c.mode=MODE_SPEED;
    for(int i=0;i<500;i++) speed_trace_sample(0,&c,&p,w,out,false,0,0);
    assert(speed_count==0);
    for(int i=0;i<200;i++){
        bool fresh=(i%5==0);
        if(fresh){
            int n=(i%10==0)?8:-8;
            w=wheel_speed_from_counts(-n,n);
        }
        out=deadzone_wheels(control_step(&c,&p,w,fresh));
        speed_trace_sample(62000U+(unsigned)i*10U,&c,&p,w,out,fresh,-3,2);
    }
    assert(speed_count==200);
    c.mode=MODE_IDLE;
    speed_trace_sample(0,&c,&p,w,out,false,0,0);
    assert(speed_count==200 && speed_frames[199].ms==63990);
    FILE *f=fopen("synthetic.bin","wb");
    assert(f && fwrite((const void*)speed_frames,sizeof(TraceFrame),200,f)==200);
    fclose(f);
    puts("PASS trace warmup, reset, freeze");
    return 0;
}
