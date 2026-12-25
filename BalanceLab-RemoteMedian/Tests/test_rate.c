#include "control.h"
#include "deadzone.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>

static int step(Controller *c, float angle, float rate)
{
    Attitude p={.angle_deg=angle,.rate_dps=rate};
    return control_step(c,&p,(WheelSpeed){0},false).left;
}

int main(void)
{
    Controller c={.mode=MODE_SPEED};
    assert(step(&c,0,10)==25);
    assert(step(&c,0,-10)==-17);
    assert(fabsf(c.damping_dps+7)<0.001f);
    assert(step(&c,0,30)==75 && !c.damping_valid);
    assert(step(&c,0,-10)==-25);
    assert(step(&c,5,90)==550);
    assert(step(&c,-5,-90)==-550);
    assert(step(&c,0,10)==25);
    assert(step(&c,30,10)==0 && !c.damping_valid);
    c.mode=MODE_SPEED;
    assert(step(&c,0,-10)==-25);
    c.target_rps=0.4f;
    assert(step(&c,0,10)==25 && !c.damping_valid);
    const char *paths[]={"../../Tests/Data/push-baseline.csv","../../Tests/Data/rate065.csv"};
    for(int file=0;file<2;file++){
    puts(paths[file]);
    FILE *f=fopen(paths[file],"r");
    char line[256];
    assert(f && fgets(line,sizeof line,f));
    Controller cars[2]={{.mode=MODE_SPEED},{.mode=MODE_SPEED}};
    int last[2]={0}, turns[2]={0}, total[2]={0}, max[2]={0}, n=0;
    MotorOutput prev[2]={{0}};
    while(fgets(line,sizeof line,f)){
        float angle,rate,target;
        assert(sscanf(line,"%*d,%*d,%f,%f,%f",&angle,&rate,&target)==3);
        Attitude p={.angle_deg=angle,.rate_dps=rate};
        cars[0].damping_valid=false;
        for(int j=0;j<2;j++){
            cars[j].target_deg=target;
            MotorOutput m=deadzone_wheels(control_step(&cars[j],&p,(WheelSpeed){0},false));
            int sum=m.left+m.right;
            if(last[j]*sum<0)turns[j]++;
            if(sum)last[j]=sum;
            if(n){
                int delta=abs(m.left-prev[j].left)+abs(m.right-prev[j].right);
                total[j]+=delta;
                if(delta>max[j])max[j]=delta;
            }
            prev[j]=m;
        }
        n++;
    }
    fclose(f);
    assert(n==200);
    for(int j=0;j<2;j++)printf("%s mean=%.3f peak=%.1f reversals=%d\n",j?"filter":"base",total[j]/398.0,max[j]/2.0,turns[j]);
    printf("change=%.2f percent\n",100.0*(total[1]-total[0])/total[0]);
    }
    return 0;
}
