#include "loops.h"
#include "pid.h"
#include "car_config.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>

int main(void)
{
    FILE *f=fopen("../../Tests/Data/sync-baseline.csv","r");
    char line[256];
    assert(f && fgets(line,sizeof line,f));
    float old_i=0, new_i=0;
    double sum[2]={0}, squares[2]={0};
    int n=0,frames=0;
    while(fgets(line,sizeof line,f)){
        int fresh;
        float target, integral;
        WheelSpeed w={0};
        assert(sscanf(line,"%*d,%d,%*f,%*f,%f,%f,%f,%f",&fresh,&target,&integral,
                      &w.left_rps,&w.right_rps)==5);
        if(frames++==0){assert(!fresh);old_i=new_i=integral;}
        if(!fresh)continue;
        float e=-(w.left_rps+w.right_rps)*0.5f;
        float ref=pi_step(e,6.0f,4.0f,SPEED_DT,MAX_LEAN_DEG,&old_i);
        assert(fabsf(ref-target)<0.01f);
        float trial=speed_loop(0,w,&new_i);
        assert(fabsf(trial)<=MAX_LEAN_DEG);
        const double v[2]={ref,trial};
        for(int j=0;j<2;j++){sum[j]+=v[j];squares[j]+=v[j]*v[j];}
        n++;
    }
    fclose(f);
    assert(n==40 && frames==200 && SPEED_KI==3.0f);
    for(int j=0;j<2;j++)printf("Kp=%.2f Ki=%d target SD %.5f deg\n",j?SPEED_KP:6.0,4-j,sqrt(squares[j]/n-pow(sum[j]/n,2)));
    printf("end integral %.4f -> %.4f\n",old_i,new_i);
    return 0;
}
