/* 原始 W 记录。最后两列是上一周期 PWM，不作为同帧基准。
 * 镜像 S 仅用于检查对称性。平均轮速代替两侧，初始积分为估计值。 */
static const int drive1110[][9] = {
    {960, 43, -56, 11, 53, 28, 311, 89, 88},
    {970, 44, 6, 84, 55, 28, 334, 60, 58},
    {980, 43, -32, 0, 55, 28, 334, 82, 80},
    {990, 46, 39, 159, 56, 28, 334, 67, 65},
    {1000, 46, -3, 71, 56, 28, 334, 93, 92},
    {1010, 47, 7, 86, 57, 26, 334, 88, 87},
    {1020, 47, -19, 66, 57, 26, 359, 84, 83},
    {1030, 47, 16, 31, 58, 26, 359, 80, 78},
    {1040, 46, -15, 18, 60, 26, 359, 86, 84},
    {1050, 48, 17, 110, 61, 26, 359, 77, 75},
    {1060, 46, -9, -29, 61, 29, 359, 88, 87},
    {1070, 47, 42, 64, 62, 29, 384, 60, 58},
    {1080, 47, 45, 25, 63, 29, 384, 80, 78},
    {1090, 50, 71, 153, 65, 29, 384, 81, 79},
    {1100, 49, 43, -7, 65, 29, 384, 94, 93},
    {1110, 52, 104, 173, 66, 29, 384, 88, 87},
};

static void test_track_ease(void)
{
    const Gains saved=gains;
    gains=factory;
    gains.v[S_KP]=8.0f;
    gains.v[S_KI]=3.0f;
    for(int dir=-1;dir<=1;dir+=2)
    {
        const char key=dir>0?'W':'S';
        Controller car={.mode=MODE_SPEED,.tap=key,.tap_ms=960,.speed_valid=true,
                        .target_deg=dir*3.34f,.speed_integral=dir*1.3f};
        Controller old=car;
        for(unsigned i=0;i<16;i++)
        {
            const int *r=drive1110[i];
            const Attitude a={.angle_deg=dir*r[1]/10.0f,.rate_dps=dir*r[2]/10.0f,
                              .accel_deg=dir*r[3]/10.0f};
            const float v=dir*r[5]/100.0f;
            const WheelSpeed w={v,v};
            car.last_speed=old.last_speed=v;
            car.target_rps=old.target_rps=dir*r[4]/100.0f;
            assert(car.tap_ms==(unsigned)r[0]);
            control_command(&car,0,&a);
            control_command(&old,0,&a);
            if(i==15)
            {
                assert(!car.tap && !old.tap && !car.target_rps && !car.ease_ms);
                break;
            }
            assert(car.tap==key && old.tap==key);
            if(i==0){continue;} /* 从 970 ms 已知的外环目标角开始 */
            const bool fresh=r[0]==1010 || r[0]==1060;
            /* 仅在对照组外环计算期间屏蔽新规则，保留原来的速度缓升。 */
            const unsigned timer=old.ease_ms;
            old.ease_ms=0;
            MotorOutput x=deadzone_wheels(control_step(&old,&a,w,fresh));
            old.ease_ms=timer;
            MotorOutput y=deadzone_wheels(control_step(&car,&a,w,fresh));
            if(fresh)
            {
                printf("%c %d ms lean %.3f -> %.3f, PWM %d/%d -> %d/%d\n",
                       key,r[0],old.target_deg,car.target_deg,x.left,x.right,y.left,y.right);
                assert(dir*y.left>dir*x.left && dir*y.right>dir*x.right);
                assert(fabsf(dir*car.speed_integral-1.3f)<0.001f);
            }
            assert(fabsf(dir*old.target_deg-drive1110[i+1][6]/100.0f)<0.001f);
            float expected=r[0]<1010 ? 3.34f : r[0]<1060 ? 3.465f : 3.59f;
            assert(fabsf(dir*car.target_deg-expected)<0.001f);
        }
        /* 静稳、车身未跟上、轮速追上、制动四种情况。 */
        for(int j=0;j<4;j++)
        {
            Controller trial={.mode=MODE_SPEED,.tap=key,.tap_ms=1100,.target_deg=dir*3.0f,
                              .target_rps=dir*0.65f,.speed_integral=dir*2.0f,
                              .ease_ms=j==0?0U:30U};
            Attitude a={.angle_deg=dir*(j==1?2.8f:4.5f)};
            float v=dir*(j==2?0.45f:0.28f);
            if(j==3){trial.target_rps=0;trial.speed_integral=0;}
            (void)control_step(&trial,&a,(WheelSpeed){v,v},true);
            if(j==3){assert(dir*trial.target_deg<0);}
            else{assert(fabsf(dir*trial.target_deg-(j==2?3.5f:3.25f))<0.001f);}
        }
    }
    gains=saved;
    puts("PASS 1110ms repeat cutoff, mirrored drive, integral, recovery and braking");
}
