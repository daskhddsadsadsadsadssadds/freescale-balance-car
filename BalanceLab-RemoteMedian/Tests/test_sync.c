#include "wheel_sync.h"
#include "car_config.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

static int run(WheelSync *s, Controller c, Attitude p, WheelSpeed w,
               bool fresh, MotorOutput in)
{
    MotorOutput out=wheel_sync_step(s,&c,&p,w,fresh,in);
    int cut=in.left-out.left;
    assert(cut==out.right-in.right && abs(cut)<=SYNC_LIMIT);
    assert(abs(out.left)<=PWM_LIMIT && abs(out.right)<=PWM_LIMIT);
    if(cut){
        assert(out.left*in.left>0 && out.right*in.right>0);
        assert(cut*(w.left_rps-w.right_rps)>0);
        assert(w.left_rps*in.left>0 && w.right_rps*in.right>0);
    }
    return cut;
}

static void replay(const char *name)
{
    FILE *f=fopen(name,"r");
    char line[256];
    assert(f && fgets(line,sizeof line,f));
    Controller c={.mode=MODE_SPEED};
    WheelSync s={0};
    int n=0, hits=0, peak=0, starts=0;
    while(fgets(line,sizeof line,f)){
        int ms,fresh,l,r;
        Attitude p={0};
        WheelSpeed w={0};
        assert(sscanf(line,"%d,%d,%f,%f,%*f,%*f,%f,%f,%d,%d",&ms,&fresh,
             &p.angle_deg,&p.rate_dps,&w.left_rps,&w.right_rps,&l,&r)==8);
        int cut=run(&s,c,p,w,fresh!=0,(MotorOutput){(int16_t)l,(int16_t)r});
        if(cut){
            ++hits;
            starts+=fresh;
            if(abs(cut)>peak)peak=abs(cut);
            if(ms==1090||ms==1440)printf("  %dms %d/%d -> %d/%d\n",ms,l,r,l-cut,r+cut);
        }
        ++n;
    }
    fclose(f);
    assert(n==200);
    printf("%s corrected=%d updates=%d peak=%d\n",name,hits,starts,peak);
}
int main(void)
{
    Controller c={.mode=MODE_SPEED};
    Attitude p={0};
    WheelSpeed w={0.2f,0.1f};
    MotorOutput in={80,80};
    WheelSync s={0};
    for(int i=0;i<5;i++)assert(run(&s,c,p,w,i==0,in)==4);
    assert(!run(&s,c,p,w,false,in));
    assert(run(&s,c,p,w,true,in)==4);
    assert(!run(&s,c,p,w,false,(MotorOutput){-80,-80}));
    assert(!run(&s,c,p,w,false,in));
    assert(!run(&s,c,p,(WheelSpeed){0.2f,0},true,in));
    assert(!run(&s,c,p,(WheelSpeed){0.2f,0.19f},true,in));
    assert(!run(&s,c,p,(WheelSpeed){NAN,0.1f},true,in));
    assert(!run(&s,c,p,w,true,(MotorOutput){0,0}));
    p.rate_dps=-30;
    assert(!run(&s,c,p,w,true,in));
    p.rate_dps=0;
    p.angle_deg=2;
    assert(!run(&s,c,p,w,true,in));
    p.angle_deg=0;
    c.mode=MODE_TURN;
    assert(!run(&s,c,p,w,true,in));
    c.mode=MODE_SPEED;
    c.target_rps=0.4f;
    assert(!run(&s,c,p,w,true,in));
    c.target_rps=0;
    for(int i=1;i<=PWM_LIMIT;i++){
        int16_t v=(int16_t)i;
        MotorOutput a={v,v},b={(int16_t)-v,(int16_t)-v};
        int expected=(i<=4||i>PWM_LIMIT-4)?0:4;
        assert(run(&s,c,p,w,true,a)==expected);
        assert(run(&s,c,p,(WheelSpeed){0.1f,0.2f},true,a)==-expected);
        assert(run(&s,c,p,(WheelSpeed){-0.2f,-0.1f},true,b)==-expected);
        assert(run(&s,c,p,(WheelSpeed){-0.1f,-0.2f},true,b)==expected);
    }
    puts("PASS 2600 forward/reverse cases and bypass checks");
    replay("../../Tests/Data/push-baseline.csv");
    replay("../../Tests/Data/rate065.csv");
    replay("../../Tests/Data/rate085.csv");
    return 0;
}
