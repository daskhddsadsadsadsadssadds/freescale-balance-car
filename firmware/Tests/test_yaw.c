#include "yaw_hold.h"
#include "car_config.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    Attitude p={0};
    ImuSample sample={.ax=16384,.gx=55};
    assert(attitude_calibrate(&p,&sample,1));
    sample.gx=1365;
    assert(attitude_update(&p,sample));
    assert(p.yaw_dps==10.0f);
    sample.gx=-1255;
    assert(attitude_update(&p,sample));
    assert(p.yaw_dps==-10.0f);
    Controller c={.mode=MODE_SPEED};
    int n=0;
    for(int v=-650; v<=650; v++)
    for(int k=-1;k<=1;k+=2)
    {
        
        p=(Attitude){.yaw_dps=(float)k*10};
        MotorOutput b={(int16_t)v,(int16_t)v};
        MotorOutput m=yaw_hold(&c,&p,b,b);
        assert(m.left+m.right==2*v);
        assert(abs(m.left)<=650 && abs(m.right)<=650);
        assert(!v ? (!m.left && !m.right) : (m.left*v>0 && m.right*v>0));
        if(abs(v)>2 && abs(v)<=648)assert(m.left==v+2*k);
        n++;
    }
    MotorOutput b={80,80},s={85,75};
    
    for(int i=0;i<500;i++)assert(yaw_hold(&c,&p,b,s).left==86);
    p.yaw_dps=0;
    assert(yaw_hold(&c,&p,b,s).left==85);
    p.yaw_dps=-10;
    assert(yaw_hold(&c,&p,b,b).left==78);
    p.yaw_dps=3;
    assert(yaw_hold(&c,&p,b,b).left==81);
    p.yaw_dps=10;
    p.rate_dps=30;
    assert(yaw_hold(&c,&p,b,s).left==85);
    p.rate_dps=0;
    c.mode=MODE_TURN;
    assert(yaw_hold(&c,&p,b,b).left==80);
    puts("PASS bias, direction, bounds, bypass");
    printf("%d signed PWM checks\n",n);
}
