#define HOST_STORE
#include "../User/Board/pid_store.c"
#include "../User/Board/console.c"
#include "tune.h"
#include "recal.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

static Controller c;
static char reply[REPLY_SIZE];
static void cmd(const char *text, const char *want)
{
    char line[LINE_SIZE];
    strcpy(line,text);
    const char event = tune_line(line,reply,&c,true,false);
    assert(event == ((!strcmp(text,"SAVE") && !strcmp(want,"FLASH")) ? TUNE_SAVED : 0));
    assert(strstr(reply,want));
}
static void feed(const char *s)
{
    while(*s){rx=(uint8_t)*s++;HAL_UART_RxCpltCallback(&huart3);}
}
#include "test_remote.h"
#include "test_batch.h"
/* 用第 82 次退出前的 16 帧角速度、重力角近似重建传感器输入。
 * 缺少原始轴数据，固定 ax，仅核对算法响应，不能推算实际行驶距离。 */
static void test_motion_filter(void)
{
    const int rates[]={-85,-59,0,-30,-54,-28,-10,-41,-118,-60,-44,-39,-13,-38,-66,-74};
    const int accel[]={3,125,43,12,-32,150,134,-50,6,18,125,-21,12,87,-82,-185};
    for(int sign=-1;sign<=1;sign+=2)
    {
        Attitude a={.angle_deg=4.0f*sign}, b=a;
        Controller car={.mode=MODE_SPEED,.tap=sign>0?'W':'S'};
        float prior=0, after=0;
        for(int i=0;i<16;i++)
        {
            const float rad=(sign*accel[i]*0.1f+PITCH_TRIM_DEG)*0.017453293f;
            ImuSample s={.ax=16384,.ay=(int16_t)(-16384*tanf(rad)),
                         .gz=(int16_t)(sign*rates[i]*13.1f/PITCH_GYRO_SIGN)};
            float x=a.angle_deg, y=b.angle_deg;
            assert(attitude_update(&a,s) && attitude_update_motion(&b,s,true));
            assert(a.accel_deg==b.accel_deg && a.rate_dps==b.rate_dps);
            prior=fmaxf(prior,fabsf(a.angle_deg-(x+a.rate_dps*CONTROL_DT)));
            after=fmaxf(after,fabsf(b.angle_deg-(y+b.rate_dps*CONTROL_DT)));
            control_command(&car,0,&b);
            assert((car.tap!=0)==(i<15));
        }
        printf("Replay 82 sign %d peak correction %.4f -> %.4f deg, cutoff retained\n",sign,prior,after);
        assert(prior>0.4f && after<=0.12001f);
    }
    for(int i=0;i<3;i++)
    {
        Attitude a={.angle_deg=i==0?7.0f:0}, b=a;
        ImuSample s={.ax=16384,.ay=i==2?-1100:9000,.gz=i==1?3000:0};
        assert(attitude_update(&a,s) && attitude_update_motion(&b,s,true));
        assert(a.angle_deg==b.angle_deg);
    }
    Attitude a={0};
    assert(!attitude_update_motion(&a,(ImuSample){.ax=16384,.gz=-32768},true));
}
static void test_median(void)
{
    const ImuSample level={.ax=16384,.ay=-1146};
    for(int sign=-1;sign<=1;sign+=2)
    {
        Attitude p={0};
        ImuSample spike={.ax=16384,.ay=(int16_t)(sign*10000)};
        assert(attitude_update_motion(&p,level,true));
        assert(attitude_update_motion(&p,level,true));
        assert(attitude_update_motion(&p,spike,true));
        assert(fabsf(p.angle_deg)<0.01f && fabsf(p.accel_deg)>18);
        Controller c1={.mode=MODE_SPEED,.tap=sign>0?'W':'S'};
        control_command(&c1,0,&p);
        assert(!c1.tap && !c1.target_rps);
        assert(attitude_update_motion(&p,spike,true));
        assert(fabsf(p.angle_deg)>0.11f);
        assert(attitude_update_motion(&p,level,false) && !p.recent_count);
        assert(attitude_update_motion(&p,level,true) && p.recent_count==1);
        assert(attitude_update_motion(&p,level,true));
        spike.gz=3000;
        Attitude base=p;
        assert(attitude_update_motion(&p,spike,true) && attitude_update(&base,spike));
        assert(!p.recent_count && p.angle_deg==base.angle_deg);
    }
    puts("PASS median, raw cutoff, reset, fast bypass");
}
int main(void)
{
    test_median(); test_motion_filter(); test_batch();
    char line[LINE_SIZE];
    {
        Attitude p={0};
        ImuSample s={.ax=16384,.ay=-1100,.gz=15};
        WheelSpeed w={0};
        uint32_t now=0;
        recal_begin(now);
        for(unsigned k=1;k<=19;k++)
            assert(recal_step(&p,s,w,now+=10)==CAL_PENDING);
        p.rate_dps=4;
        assert(recal_step(&p,s,w,now+=10)==CAL_PENDING);
        p.rate_dps=0;
        for(unsigned k=1;k<CALIBRATION_SAMPLES;k++)
            assert(recal_step(&p,s,w,now+=10)==CAL_PENDING);
        assert(recal_step(&p,s,w,now+=10)==CAL_PASS && p.bias_raw==15);
        assert(!recal_active());
        recal_begin(0);
        assert(recal_step(&p,s,w,10)==CAL_PENDING);
        s.ay+=800;
        assert(recal_step(&p,s,w,20)==CAL_PENDING);
        s.ay-=800;
        assert(recal_step(&p,s,w,6000)==CAL_FAIL && !strcmp(recal_error(),"TIMEOUT ACCEL"));
        recal_begin(UINT32_MAX-200);
        p.yaw_dps=5;
        for(uint32_t t=10;t<6000;t+=10)
            assert(recal_step(&p,s,w,UINT32_MAX-200+t)==CAL_PENDING);
        assert(recal_step(&p,s,w,5799)==CAL_FAIL && !strcmp(recal_error(),"TIMEOUT GYRO"));
        p.yaw_dps=0;
        assert(recal_step(&p,s,w,5809)==CAL_OFF);
        recal_begin(0);
        for(unsigned k=1;k<CALIBRATION_SAMPLES;k++)
            assert(recal_step(&p,s,w,k*10)==CAL_PENDING);
        recal_cancel();
        assert(recal_step(&p,s,w,1500)==CAL_OFF);
        recal_begin(0);
        w.left_rps=1;
        assert(recal_step(&p,s,w,10)==CAL_FAIL && !strcmp(recal_error(),"WHEEL"));
        w.left_rps=0;
        recal_begin(0);
        p.accel_deg=28;
        assert(recal_step(&p,s,w,10)==CAL_FAIL && !strcmp(recal_error(),"TILT"));
        p.accel_deg=0;
        recal_begin(0);
        p.roll_rate=-11;
        assert(recal_step(&p,s,w,10)==CAL_FAIL && !strcmp(recal_error(),"FAST"));
        p.roll_rate=0;
        recal_begin(0);
        s.ax=8000;
        for(unsigned k=1;k<CALIBRATION_SAMPLES;k++)
            assert(recal_step(&p,s,w,k*10)==CAL_PENDING);
        assert(recal_step(&p,s,w,1500)==CAL_FAIL && !strcmp(recal_error(),"IMU"));
        assert(p.bias_raw==15 && !recal_active());
        puts("PASS 19-frame restart, 150 fresh samples, timeout, rollover, cancel, wheel, tilt, fast, IMU");
    }
    tune_init();
    test_remote();
    cmd("GET","DEFAULT");
    puts(reply);
    feed("set speed kp 5.6\r\nGET\n");
    assert(console_read(line) && !strcmp(line,"set speed kp 5.6"));
    assert(console_read(line) && !strcmp(line,"GET") && !console_read(line));
    feed("B\nX");
    assert(console_stop() && !console_read(line));
    feed("SAVE\r\n");
    assert(console_read(line) && !strcmp(line,"SAVE"));
    feed("SET ANGLE KP 55555555555555555555555555555555555555555555\n");
    assert(console_read(line) && !strcmp(line,"?"));
    feed("B\nB\nB\nB\nB\n");
    assert(console_stop() && !console_read(line));
    c.mode=MODE_SPEED;
    cmd("SAVE","ERR STOP");
    cmd("SET ANGLE KP 50","RAM");
    cmd("SET ANGLE KI 2","RAM");
    cmd("SET ANGLE KD 2.75","RAM");
    cmd("SET SPEED KP 5.5","RAM");
    cmd("set speed ki 2.5","RAM");
    cmd(" SET   SPEED KD 0.125 ","0.125");
    Gains wanted={{50,2,2.75f,5.5f,2.5f,0.125f}};
    assert(!memcmp(&gains,&wanted,sizeof(gains)));
    cmd("SET ANGLE KP nan","ERR");
    cmd("SET SPEED KP -1","ERR");
    cmd("SET SPEED KD 1.001","ERR");
    cmd("SET SPEED KD 0.1234","ERR");
    cmd("SET SPEED KI 1 extra","ERR");
    assert(!memcmp(&gains,&wanted,sizeof(gains)));
    Attitude p={.angle_deg=1,.rate_dps=4};
    MotorOutput m=control_step(&c,&p,(WheelSpeed){0},true);
    assert(m.left==61 && fabsf(c.angle_i-0.02f)<0.0001f);
    (void)control_step(&c,&p,(WheelSpeed){0.2f,0.2f},true);
    assert(fabsf(c.speed_integral+0.025f)<0.0001f);
    assert(fabsf(c.target_deg+1.625f)<0.0001f);
    cmd("SET ANGLE KI 0","OK");
    assert(c.angle_i==0 && c.speed_integral!=0);
    cmd("SET ANGLE KI 2","OK");
    c=(Controller){0};
    cmd("SAVE","FLASH");
    cmd("DEFAULT","DEFAULT");
    cmd("LOAD","FLASH");
    assert(!memcmp(&gains,&wanted,sizeof(gains)));
    for(int i=0;i<40;i+=2)
    {
        fail_after=i;
        assert(!pid_save(&factory));
        tune_init();
        assert(!memcmp(&gains,&wanted,sizeof(gains)));
    }
    fail_after=-1;
    cmd("DEFAULT","DEFAULT");
    cmd("SAVE","FLASH");
    tune_init();
    assert(!memcmp(&gains,&factory,sizeof(gains)));
    mock[1].crc^=1;
    tune_init();
    assert(!memcmp(&gains,&wanted,sizeof(gains)));
    mock[0].crc^=1;
    tune_init();
    assert(!memcmp(&gains,&factory,sizeof(gains)));
    puts("PASS UART, six gains, limits, PID, save/load, 20 interrupted writes, CRC fallback");
    return 0;
}


