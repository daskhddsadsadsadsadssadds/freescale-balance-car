#include "control.h"
#include "car_config.h"
#include "deadzone.h"
#include "pid.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void replay(const char *file, float recorded_kp)
{
    FILE *f=fopen(file,"r");
    char line[512];
    assert(f && fgets(line,sizeof line,f));
    Controller c[2]={{.mode=MODE_SPEED},{.mode=MODE_SPEED}};
    int last[2]={0}, turns[2]={0}, n=0, updates=0;
    double sum[2]={0}, sq[2]={0};
    while(fgets(line,sizeof line,f)){
        int fresh;
        Attitude p={0};
        WheelSpeed w={0};
        float t,i;
        assert(sscanf(line,"%*d,%d,%f,%f,%f,%f,%f,%f",&fresh,&p.angle_deg,&p.rate_dps,
                      &t,&i,&w.left_rps,&w.right_rps)==7);
        if(!n){assert(!fresh);for(int j=0;j<2;j++){c[j].target_deg=t;c[j].speed_integral=i;}}
        if(fresh){
            updates++;
            c[0].target_deg=pi_step(-(w.left_rps+w.right_rps)*0.5f,5.5f,3,SPEED_DT,MAX_LEAN_DEG,&c[0].speed_integral);
            assert(fabsf(c[0].target_deg-(recorded_kp-5.5f)*(w.left_rps+w.right_rps)*0.5f-t)<0.01f);
        }
        for(int j=0;j<2;j++){
            MotorOutput m=deadzone_wheels(control_step(&c[j],&p,w,j && fresh));
            int v=m.left+m.right;
            if(last[j]*v<0)turns[j]++;
            if(v)last[j]=v;
            if(fresh){double a=c[j].target_deg;sum[j]+=a;sq[j]+=a*a;}
        }
        n++;
    }
    fclose(f);
    assert(n==200 && updates==40 && SPEED_KP==5.75f && SPEED_KI==3.0f);
    for(int j=0;j<2;j++)printf("%s Kp %.2f SD %.4f reversals %d\n",file,j?SPEED_KP:5.5,sqrt(sq[j]/40-pow(sum[j]/40,2)),turns[j]);
}
int main(void){
    replay("../../Tests/Data/sway01.csv",6.0f);
    replay("../../Tests/Data/yaw03.csv",6.0f);
    replay("../../Tests/Data/lite01.csv",6.0f);
    replay("../../Tests/Data/lite55.csv",5.5f);
    return 0;
}
