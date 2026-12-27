#include "deadzone.h"
#include "wheel_sync.h"
#include "yaw_hold.h"

/* 使用两次 END 的末帧读数。相邻帧为合成输入，不是完整实车回放。 */
static void test_drive_filter(void)
{
    const Attitude level={0};
    for(int dir=-1;dir<=1;dir+=2)
    {
        const char key=dir>0?'W':'S';
        const Attitude spike={.angle_deg=5.7f*dir,.rate_dps=4.4f*dir,.accel_deg=15.1f*dir};
        Controller car={.mode=MODE_SPEED};
        for(unsigned t=0;t<550;t+=CONTROL_MS){control_command(&car,t?0:key,&level);}
        const float ref=car.target_rps;
        control_command(&car,0,&spike);
        assert(car.tap==key && car.target_rps==ref && car.transient_ms==10);
        control_command(&car,0,&level);
        assert(car.tap==key && !car.transient_ms);
        control_command(&car,0,&spike);
        assert(!car.tap && !car.target_rps && !car.accel_hits);
        control_command(&car,key,&level);
        control_command(&car,0,&spike);
        control_command(&car,0,&spike);
        assert(!car.tap);
        control_command(&car,key,&level);
        control_command(&car,0,&spike);
        control_command(&car,0,&level);
        control_command(&car,0,&level);
        control_command(&car,0,&spike);
        assert(car.tap==key);
        while(car.tap && car.tap_ms<TAP_DRIVE_MS){control_command(&car,0,&level);}
        assert(car.tap_ms==3000);
        control_command(&car,0,&level);
        assert(!car.tap && !car.accel_hits);
        const Attitude reject[]={
            {.angle_deg=3.0f,.rate_dps=28.9f,.accel_deg=20.6f},
            {.accel_deg=18.0f*dir}, {.accel_deg=15.0f*dir,.rate_dps=15.0f*dir},
            {.accel_deg=15.0f*dir,.angle_deg=6.0f*dir},
            {.accel_deg=NAN}
        };
        for(unsigned k=0;k<sizeof(reject)/sizeof(reject[0]);k++)
        {
            control_command(&car,key,&level);
            assert(car.tap==key);
            control_command(&car,0,&reject[k]);
            assert(!car.tap && !car.target_rps);
        }
        control_command(&car,key,&spike);
        assert(!car.tap);
        control_command(&car,key,&level);
        control_command(&car,0,&spike);
        control_command(&car,'X',&level);
        assert(car.mode==MODE_IDLE && !car.accel_hits);
    }
    puts("PASS W/S isolated 15.1, repeat, expiry, 3s, 18/20.6, combined, invalid, start, stop");
}

#include "drive700.h"
#include "drive390.h"
#include "drive740.h"
#include "drive450.h"
#include "drive650.h"
#include "drive1110.h"
static void test_start_lead(void)
{
    const Attitude level = {0};
    for (int dir = -1; dir <= 1; dir += 2)
    {
        const char key = dir > 0 ? 'W' : 'S';
        Controller car = {.mode=MODE_SPEED, .speed_valid=true};
        for (unsigned ms=0; ms<500; ms+=CONTROL_MS)
        {
            control_command(&car, ms ? 0 : key, &level);
            assert(dir * car.target_rps <= 0.30001f);
        }
        assert(fabsf(dir * car.target_rps - 0.30f) < 0.0001f);
        for (int i=0; i<=25; ++i)
        {
            car.last_speed = dir * i * 0.01f;
            control_command(&car, 0, &level);
            assert(fabsf(dir * car.target_rps - (0.30f + i * 0.014f)) < 0.0001f);
        }
        car.last_speed = dir * 0.20f;
        control_command(&car, 0, &level);
        assert(fabsf(dir * car.target_rps - 0.625f) < 0.0001f);
        control_command(&car, '0', &level);
        assert(!car.tap && !car.target_rps && car.mode == MODE_SPEED);
    }
    puts("PASS W/S stationary, 26 speed points, feedback drop and cancel");
}
static void test_remote(void)
{
    test_start_lead(); test_drive_filter();
    test_drive700();
    test_catch_start();
    test_drive740();
    test_follow();
    test_track();
    test_track_ease();
    char line[LINE_SIZE];
    cmd("LAST","NO DRIVE RECORD");
    feed("LAST\r\n");
    assert(!console_motion() && console_read(line) && !strcmp(line,"LAST"));
    tune_record_drive("END W 410 ms PERSIST flags=-GC out=60\r\n");
    cmd("last","410 ms PERSIST");
    cmd("LAST","flags=-GC");
    tune_record_drive("END S 350 ms RATE\r\n");
    cmd("LAST","END S 350");
    tune_init();
    cmd("LAST","NO DRIVE RECORD");
    puts("PASS LAST isolation, replay, replace, reset");
    feed("SET SPEED KP 8\r\nSAVE\r\n");
    assert(!console_motion());
    assert(console_read(line) && !strcmp(line,"SET SPEED KP 8"));
    assert(console_read(line) && !strcmp(line,"SAVE"));
    feed("W\nR\n0\nL\n");
    assert(console_motion()=='0' && !console_motion());
    feed("S\nX");
    assert(console_stop() && !console_motion());
    feed("w");
    assert(!console_motion());
    feed("\r\n");
    assert(console_motion()=='W' && !console_motion());
    Attitude p={0};
    Controller car={0};
    control_command(&car,'W',&p);
    assert(car.mode==MODE_IDLE && !car.tap);
    control_command(&car,'B',&p);
    assert(car.mode==MODE_SPEED);
    for(unsigned n=0;n<4;n++)
    {
        const char key="WSLR"[n];
        car=(Controller){.mode=MODE_SPEED};
        WheelSync sync={0};
        int peak=0;
        float turns=0, peak_ref=0;
        const unsigned duration = n<2 ? 3000U : 2000U;
        for(unsigned t=0;t<duration;t+=CONTROL_MS)
        {
            if (!t || t==200) { char packet[]={key,'\n',0}; feed(packet); }
            control_command(&car,console_motion(),&p);
            assert(car.tap==key);
            if(n<2 && t==200U)
            {
                assert(fabsf(fabsf(car.target_rps)-0.1623125f)<0.0001f);
                printf("%c at 210 ms: %.3f rps\n",key,(double)car.target_rps);
            }
            peak_ref=fmaxf(peak_ref,fabsf(car.target_rps + car.target_diff_rps));
            turns += (car.target_rps + car.target_diff_rps) * CONTROL_DT;

            assert(fabsf(car.target_rps)<=TAP_SPEED_RPS);
            assert(fabsf(car.target_diff_rps)<=TAP_DIFF_RPS);
            const bool fresh=t%50==40;
            const WheelSpeed zero={car.target_rps,car.target_rps}; /* 理想跟随 */
            MotorOutput pwm=deadzone_wheels(control_step(&car,&p,zero,fresh));
            MotorOutput synced=wheel_sync_step(&sync,&car,&p,zero,fresh,pwm);
            MotorOutput result=yaw_hold(&car,&p,pwm,synced);
            assert(fabsf(car.target_deg)<=MAX_LEAN_DEG);
            assert(fabsf((float)result.left)<=PWM_LIMIT && fabsf((float)result.right)<=PWM_LIMIT);
            if(n<2)
            {
                assert(car.target_diff_rps==0 && (n==0?car.target_rps>0:car.target_rps<0));
                if(fresh){assert(fabsf(car.target_deg)<0.001f);}
            }
            else
            {
                assert(car.target_rps==0 && (n==2?car.target_diff_rps<0:car.target_diff_rps>0));
                if(fresh){assert(n==2?result.left<result.right:result.left>result.right);}
                int a=result.left<0?-result.left:result.left;
                if(a>peak){peak=a;}
                assert(fabsf(car.diff_pwm)<=MAX_DIFFERENCE);
            }
        }
        if(n>=2){assert(peak>=70 && peak<=75);}
        const float expected[] = {3.620f, -3.620f, -2.340f, 2.340f};
        assert(fabsf(turns-expected[n])<0.0001f);
        assert(fabsf(peak_ref-(n<2 ? 2.0f : 1.3f))<0.0001f);
        printf("%c peak %.2f rps, ",key,(double)peak_ref);
        printf("%c target integral %.3f rev, %u ms\n",key,(double)turns,car.tap_ms);
        control_command(&car,0,&p);
        assert(!car.tap && !car.diff_pwm && !car.turn_integral && !car.target_rps &&
               !car.target_diff_rps && car.mode==MODE_SPEED);
    }
    control_command(&car,'W',&p);
    p.rate_dps=25;
    for(unsigned t=0;t<5;t++){control_command(&car,0,&p);assert(car.tap);}
    p.rate_dps=0;
    control_command(&car,0,&p);
    assert(!car.transient_ms);
    p.accel_deg=12;
    for(unsigned t=0;t<5;t++){control_command(&car,0,&p);assert(car.tap);}
    control_command(&car,0,&p);
    assert(!car.tap && !car.target_rps);
    control_command(&car,'S',&p);
    assert(!car.tap);
    p.accel_deg=0;
    control_command(&car,'S',&p);
    p.rate_dps=-41;
    control_command(&car,0,&p);
    assert(!car.tap);
    p.rate_dps=0;
    control_command(&car,'W',&p);
    p.angle_deg=11;
    control_command(&car,0,&p);
    assert(!car.tap);
    p.angle_deg=0;
    control_command(&car,'W',&p);
    for(unsigned t=CONTROL_MS;t<2700;t+=CONTROL_MS){control_command(&car,0,&p);}
    puts("PASS transient, recovery, persistent accel, start guard, fast rate, fused tilt");
    assert(car.target_rps>0 && car.tap);
    control_command(&car,'0',&p);
    assert(!car.tap && !car.target_rps && car.mode==MODE_SPEED);
    control_command(&car,'R',&p);
    p.angle_deg=12;
    control_command(&car,0,&p);
    assert(!car.tap && !car.target_diff_rps);
    p.angle_deg=0;
    control_command(&car,'L',&p);
    p.angle_deg=31;
    MotorOutput fallen=control_step(&car,&p,(WheelSpeed){0},true);
    assert(!fallen.left && !fallen.right && car.mode==MODE_IDLE && !car.tap);
    p.angle_deg=0;
    control_command(&car,'B',&p);
    control_command(&car,'S',&p);
    control_command(&car,'X',&p);
    assert(car.mode==MODE_IDLE && !car.tap && !car.target_rps);
    const float kp_saved=gains.v[S_KP];
    gains.v[S_KP]=8.0f;
    for(unsigned side=0;side<2;side++)
    {
        car=(Controller){.mode=MODE_SPEED};
        const char key=side?'S':'W';
        const float sign=side?-1.0f:1.0f;
        for(unsigned t=0;t<1000;t+=CONTROL_MS)
        {
            control_command(&car,t?0:key,&p);
            (void)control_step(&car,&p,(WheelSpeed){0},t%50==40);
            assert(sign*car.target_rps>0 && sign*car.target_rps<=0.401f);
            assert(fabsf(car.target_deg)<5.0f);
        }
        assert(sign*car.target_deg>0);
        const float held=car.target_rps;
        car.last_speed=sign*1.0f;
        p.rate_dps=16;
        for(int j=0;j<10;j++){control_command(&car,0,&p);assert(car.target_rps==held);}
        p.rate_dps=0;
        control_command(&car,0,&p);
        assert(sign*car.target_rps>sign*held && fabsf(car.target_rps-held)<0.026f);
        control_command(&car,'0',&p);
        assert(!car.tap && !car.target_rps);
    }
    for(int dir=-1;dir<=1;dir+=2)
    {
        car=(Controller){.mode=MODE_SPEED,.tap=dir>0?'W':'S',.target_rps=dir*0.58f};
        const WheelSpeed slow={dir*0.15f,dir*0.15f};
        (void)control_step(&car,&p,slow,true);
        assert(fabsf(dir*car.target_deg-0.50f)<0.001f && car.speed_integral==0);
        (void)control_step(&car,&p,slow,false);
        assert(fabsf(dir*car.target_deg-0.50f)<0.001f);
        (void)control_step(&car,&p,slow,true);
        assert(fabsf(dir*car.target_deg-1.0f)<0.001f);
        const WheelSpeed fast={dir*1.1f,dir*1.1f};
        (void)control_step(&car,&p,fast,true);
        assert(dir*car.target_deg < -4.0f);
    }
    drive_history('W',0,&car,&p,(WheelSpeed){0},(MotorOutput){0});
    for(unsigned t=10;t<=570;t+=10)
        drive_history('W',t,&car,&p,(WheelSpeed){0},(MotorOutput){20,-20});
    cmd("HIST 0","W 570ms");
    cmd("hist 15","W 420ms");
    cmd("HIST 16","ERR");
    cmd("HIST -1","ERR");
    drive_history('S',0,&car,&p,(WheelSpeed){0},(MotorOutput){0});
    cmd("HIST 0","NO FRAME");
    puts("PASS W/S lean rise, integral freeze, brake response, history wrap and reset");
    gains.v[S_KP]=kp_saved;
    puts("PASS delayed wheels, Kp=8, hold, resume, zero, both directions");
}

