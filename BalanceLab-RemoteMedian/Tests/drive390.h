/* 实测角度、轮速等为截断值。PWM 列是前一帧输出，不能用作本帧对照。
 * 以记录的平均轮速近似两侧轮速，用同一帧输入比较开启和关闭追赶时的输出。 */
static const int drive390[][9] = {
    {240, 9, 79, 21, 14, -18, 160, -21, -21},
    {250, 9, 27, 28, 16, -10, 160, -18, -18},
    {260, 8, 9, -67, 19, -10, 178, -52, -49},
    {270, 10, 99, 72, 21, -10, 178, -74, -69},
    {280, 10, 83, -20, 24, -10, 178, -14, -14},
    {290, 11, 132, -19, 26, -10, 178, -17, -17},
    {300, 12, 120, -15, 29, -5, 178, -1, -1},
    {310, 13, 146, 7, 31, -5, 228, -32, -32},
    {320, 15, 173, 6, 34, -5, 228, -14, -14},
    {330, 16, 167, 6, 34, -5, 228, 0, 0},
    {340, 18, 151, 45, 34, -5, 228, 7, 7},
    {350, 18, 128, -45, 34, 0, 228, 14, 14},
    {360, 20, 170, 15, 36, 0, 241, 1, 1},
    {370, 22, 197, 24, 36, 0, 241, 20, 20},
    {380, 23, 212, -9, 36, 0, 241, 52, 51},
    {390, 28, 223, 155, 36, 0, 241, 72, 70},
};
static void test_catch_start(void)
{
    for(int dir=-1;dir<=1;dir+=2)
    {
        int old_ms=0, new_ms=0;
        for(unsigned i=0;i<15;i++)
        {
            const int *r=drive390[i];
            Controller trial={.mode=MODE_SPEED,.tap=dir>0?'W':'S',.tap_ms=(unsigned)r[0],
                .target_deg=dir*r[6]/100.0f,.target_rps=dir*r[4]/100.0f};
            Attitude p={.angle_deg=dir*r[1]/10.0f,.rate_dps=dir*r[2]/10.0f,
                        .accel_deg=dir*r[3]/10.0f};
            const float avg=dir*r[5]/100.0f;
            WheelSpeed w={avg,avg};
            Controller base=trial;
            base.tap_ms=CATCH_END_MS;
            MotorOutput a=control_step(&base,&p,w,false);
            MotorOutput b=control_step(&trial,&p,w,false);
            assert(dir*(b.left-a.left)>=0 && dir*(b.left-a.left)<=25);
            if(!old_ms && dir*a.left>=50){old_ms=r[0];}
            if(!new_ms && dir*b.left>=50){new_ms=r[0];}
            if(r[0]==370)
            {
                MotorOutput before=deadzone_wheels(a), after=deadzone_wheels(b);
                printf("370 ms mapped PWM %d/%d -> %d/%d\n",before.left,before.right,after.left,after.right);
                assert(dir*after.left>=70 && dir*after.right>=70);
                assert(dir*before.left<70 && dir*before.right<70);
            }
            if(r[0]>=350){printf("%d %dms pre-DZ %d -> %d\n",dir,r[0],a.left,b.left);}
        }
        assert(old_ms==0 && new_ms==370);
        Controller trial={.mode=MODE_SPEED,.tap=dir>0?'W':'S',.tap_ms=390,
                      .target_deg=dir*2.41f,.target_rps=dir*0.36f};
        Attitude p={.angle_deg=dir*2.8f,.rate_dps=dir*22.3f,.accel_deg=dir*15.5f};
        control_command(&trial,0,&p);
        assert(!trial.tap && !trial.target_rps);
        trial=(Controller){.mode=MODE_SPEED,.tap=dir>0?'W':'S',.tap_ms=400,
                       .target_deg=dir*2.0f,.target_rps=dir*0.35f};
        p=(Attitude){.angle_deg=dir*2.0f,.rate_dps=dir*20.0f};
        WheelSpeed fast={dir*0.3f,dir*0.3f};
        assert(control_step(&trial,&p,fast,false).left==dir*50);
        p.rate_dps=-dir*20.0f;
        assert(control_step(&trial,&p,(WheelSpeed){0},false).left==-dir*50);
        p.rate_dps=dir*20.0f;
        trial.tap='L';
        assert(control_step(&trial,&p,(WheelSpeed){0},false).left==dir*50);
    }
    puts("PASS 390 ms history, mirrored angles, cutoff, wheel speed, recovery, turning");
}
