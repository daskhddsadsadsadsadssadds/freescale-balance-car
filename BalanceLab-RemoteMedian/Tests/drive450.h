/* HIST 记录在控制计算前。用平均轮速代替两侧，积分初值是估计值。
 * 基准用记录的下一帧目标角重建，不把历史 PWM 当成本帧输出。 */
static const int drive450[][9] = {
    {300, 18, 107, 1, 31, 0, 297, -48, -45},
    {310, 19, 112, 11, 33, 0, 297, -32, -32},
    {320, 20, 129, 29, 35, 0, 297, -21, -21},
    {330, 22, 132, 16, 37, 0, 297, -5, -5},
    {340, 23, 132, 2, 39, 0, 347, -22, -22},
    {350, 24, 153, 13, 40, 0, 347, -17, -17},
    {360, 25, 157, 23, 40, 0, 347, 0, 0},
    {370, 27, 168, 23, 40, 0, 347, 9, 9},
    {380, 29, 172, 23, 40, 0, 347, 24, 24},
    {390, 30, 177, 4, 40, 0, 397, 6, 6},
    {400, 32, 206, 24, 40, 0, 397, 15, 15},
    {410, 34, 215, 33, 40, 0, 397, 40, 39},
    {420, 36, 220, 42, 40, 0, 397, 67, 65},
    {430, 38, 204, 26, 40, 3, 397, 81, 79},
    {440, 40, 216, 20, 40, 3, 395, 84, 83},
    {450, 42, 215, 56, 40, 3, 395, 92, 91},
};
static void test_follow(void)
{
    const Gains saved=gains;
    gains=factory;
    gains.v[S_KP]=8.0f;
    gains.v[S_KI]=3.0f;
    for(int dir=-1;dir<=1;dir+=2)
    {
        const char key=dir>0?'W':'S';
        Controller car={.mode=MODE_SPEED,.tap=key,.tap_ms=300,.target_deg=dir*2.97f,
            .speed_integral=dir*0.9f,.speed_valid=true,.target_rps=dir*0.31f};
        int before=0,after=0;
        for(unsigned i=0;i<16;i++)
        {
            const int *r=drive450[i];
            Attitude a={.angle_deg=dir*r[1]/10.0f,.rate_dps=dir*r[2]/10.0f,
                        .accel_deg=dir*r[3]/10.0f};
            WheelSpeed w={dir*r[5]/100.0f,dir*r[5]/100.0f};
            car.target_rps=dir*r[4]/100.0f;
            control_command(&car,0,&a);
            if(i==15){assert(!car.tap && !car.target_rps);break;}
            assert(car.tap==key);
            Controller base=car;
            base.target_deg=dir*drive450[i+1][6]/100.0f;
            MotorOutput x=deadzone_wheels(control_step(&base,&a,w,false));
            MotorOutput y=deadzone_wheels(control_step(&car,&a,w,r[0]%50==30));
            assert(fabsf(dir*car.target_deg-2.97f)<0.001f);
            assert(fabsf(dir*car.speed_integral-0.9f)<0.001f);
            if(!before && dir*x.left>=70 && dir*x.right>=70){before=r[0];}
            if(!after && dir*y.left>=70 && dir*y.right>=70){after=r[0];}
        }
        printf("%c both PWM >=70 per mille: %d -> %d ms\n",key,before,after);
        assert(after && after<before);
        Controller start={.mode=MODE_SPEED,.tap=key,.tap_ms=370,.target_deg=dir*2.5f,
                         .target_rps=dir*0.4f};
        for(int i=0;i<6;i++)
        {
            Controller trial=start;
            Attitude a={.angle_deg=dir*2.4f,.rate_dps=dir*14.0f};
            WheelSpeed w={0};
            if(i==1){a.rate_dps=-dir*14.0f;}
            if(i==2){w.left_rps=dir*0.12f;trial.target_rps=dir*0.5f;}
            if(i==3){trial.tap_ms=CATCH_END_MS;}
            if(i==4){trial.target_rps=dir*0.02f;w.left_rps=w.right_rps=dir*0.09f;}
            if(i==5){a.angle_deg=-dir*2.4f;}
            (void)control_step(&trial,&a,w,true);
            if(i==0){assert(dir*trial.target_deg==2.5f && trial.speed_integral==0);}
            else if(i==4){assert(dir*trial.target_deg<0);}
            else{assert(dir*trial.target_deg==3.0f);}
        }
    }
    gains=saved;
    puts("PASS 450ms PERSIST, mirrored start, release, brake and integral");
}
