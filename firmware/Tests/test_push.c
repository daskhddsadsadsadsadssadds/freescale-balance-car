#include "control.h"
#include "loops.h"
#include "car_config.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static int check(ControlMode mode, float angle, float rate, float target, float rps)
{
    Controller car = {.mode=mode, .target_deg=target, .target_rps=rps};
    Attitude pose = {.angle_deg=angle, .rate_dps=rate};
    MotorOutput m = control_step(&car, &pose, (WheelSpeed){0}, false);
    assert(m.left == m.right && abs(m.left) <= PWM_LIMIT);
    return m.left;
}

int main(void)
{
    int n = 0;
    for (int a=-29; a<=29; ++a)
    for (int v=-200; v<=200; v+=5)
    for (int g=-8; g<=8; ++g)
    {
        float angle=(float)a, rate=(float)v, goal=(float)g;
        Attitude p = {.angle_deg=angle, .rate_dps=rate};
        int base=mix_wheels(angle_loop(goal,&p),0).left;
        int out=check(MODE_SPEED,angle,rate,goal,0);
        assert(out==-check(MODE_SPEED,-angle,-rate,-goal,0));
        assert(abs(out-base)<=50 && abs(out)>=abs(base));
        if (abs(a)<=2 || abs(v)<=30 || a*v<=0 || (a-g)*v<=0)
            assert(out==base);
        assert(check(MODE_TURN,angle,rate,goal,0)==base);
        assert(check(MODE_SPEED,angle,rate,goal,0.4f)==base);
        ++n;
    }
    assert(check(MODE_SPEED,5,90,0,0)==550);
    assert(check(MODE_SPEED,5,-90,0,0)==50);
    assert(check(MODE_SPEED,30,90,0,0)==0);
    assert(check(MODE_SPEED,-30,-90,0,0)==0);
    assert(check(MODE_IDLE,5,90,0,0)==0);
    assert(check(MODE_ANGLE,5,90,0,0)==500);
    printf("PASS %d states and boundary checks\n",n);
    return 0;
}
