/* 实测 W 最后 16 帧，镜像 S 为合成输入。记录中的 PWM 属于上一帧。
 * 回放使用相同姿态、平均轮速和历史目标，比较 600 ms 这一次外环更新。 */
static const int drive650[][9] = {
    {500, 35, -9, 49, 45, 12, 274, 72, 70},
    {510, 33, -2, -28, 45, 12, 254, 73, 71},
    {520, 34, 13, 57, 46, 12, 254, 67, 65},
    {530, 33, -17, 12, 47, 12, 254, 75, 73},
    {540, 32, -3, -38, 48, 12, 254, 60, 58},
    {550, 33, 23, 65, 50, 19, 254, 50, 49},
    {560, 33, 38, 9, 52, 19, 262, 64, 62},
    {570, 33, 71, 17, 55, 19, 262, 68, 66},
    {580, 34, 37, 46, 57, 19, 262, 79, 77},
    {590, 33, 11, -21, 59, 19, 262, 74, 72},
    {600, 33, 62, 17, 59, 20, 262, 58, 57},
    {610, 33, 38, -2, 59, 20, 312, 32, 32},
    {620, 32, 43, -12, 60, 20, 312, 20, 20},
    {630, 32, 124, -47, 60, 20, 312, 18, 18},
    {640, 33, 230, -39, 60, 20, 312, 52, 51},
    {650, 40, 277, 287, 60, 16, 312, 88, 87},
};

static void test_track(void)
{
    const Gains saved=gains;
    gains=factory;
    gains.v[S_KP]=8.0f;
    gains.v[S_KI]=3.0f;
    for(int dir=-1;dir<=1;dir+=2)
    {
        const char key=dir>0?'W':'S';
        Controller car={.mode=MODE_SPEED,.tap=key,.tap_ms=500,.speed_valid=true};
        for(unsigned i=0;i<16;i++)
        {
            const int *r=drive650[i];
            const Attitude a={.angle_deg=dir*r[1]/10.0f,.rate_dps=dir*r[2]/10.0f,
                              .accel_deg=dir*r[3]/10.0f};
            const float v=dir*r[5]/100.0f;
            const WheelSpeed w={v,v};
            car.last_speed=v;
            car.target_rps=dir*r[4]/100.0f;
            if(i<=10){car.target_deg=dir*r[6]/100.0f;}
            assert(car.tap_ms==(unsigned)r[0]);
            control_command(&car,0,&a);
            if(i==15)
            {
                assert(!car.tap && !car.target_rps);
                break;
            }
            assert(car.tap==key);
            if(i<10){continue;}
            /* 真实积分未录制。取 0.30 度，使原请求超过两版限幅。 */
            if(i==10){car.speed_integral=dir*0.30f;}
            Controller base=car;
            base.target_deg=dir*drive650[i+1][6]/100.0f;
            MotorOutput x=deadzone_wheels(control_step(&base,&a,w,false));
            MotorOutput y=deadzone_wheels(control_step(&car,&a,w,i==10));
            assert(fabsf(dir*car.target_deg-2.87f)<0.001f);
            assert(fabsf(dir*car.speed_integral-0.30f)<0.001f);
            assert(dir*y.left>dir*x.left && dir*y.right>dir*x.right);
            printf("%c %dms PWM %d/%d -> %d/%d\n",key,r[0],x.left,x.right,y.left,y.right);
        }
        /* 追上目标后恢复原步长。用积分建立足够的未限幅请求。 */
        Controller trial={.mode=MODE_SPEED,.tap=key,.target_deg=dir*2.5f,
                          .speed_integral=dir*2.0f,.target_rps=dir*0.60f};
        const Attitude pose_track={.angle_deg=dir*3.1f};
        WheelSpeed rolling={dir*0.40f,dir*0.40f};
        (void)control_step(&trial,&pose_track,rolling,true);
        assert(fabsf(dir*trial.target_deg-3.0f)<0.001f);
        trial.target_rps=dir*0.10f;
        (void)control_step(&trial,&pose_track,rolling,true);
        assert(dir*trial.target_deg<0.0f);
    }
    gains=saved;
    puts("PASS 650ms cutoff, W/S lean step, integral, recovery and braking");
}
