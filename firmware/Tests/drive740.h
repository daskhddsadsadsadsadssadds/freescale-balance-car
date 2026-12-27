/* 真实记录为前进，后退使用对称输入。只比较目标速度，不预测车辆运动。 */
static const int drive740[][9] = {
    {590, 40, -17, -19, 46, 9, 283, 94, 93},
    {600, 41, 31, 69, 49, 23, 283, 81, 79},
    {610, 42, 7, 95, 49, 23, 220, 113, 113},
    {620, 42, -7, 79, 49, 23, 220, 113, 113},
    {630, 41, -42, -16, 52, 23, 220, 113, 113},
    {640, 42, -37, 97, 54, 23, 220, 101, 100},
    {650, 42, -22, 67, 54, 32, 220, 104, 104},
    {660, 39, -39, -66, 57, 32, 212, 111, 111},
    {670, 39, -18, 13, 59, 32, 212, 99, 98},
    {680, 40, 8, 130, 62, 32, 212, 100, 100},
    {690, 38, -11, -56, 62, 32, 212, 111, 111},
    {700, 39, 23, 80, 64, 36, 212, 100, 100},
    {710, 40, 48, 49, 64, 36, 240, 100, 100},
    {720, 38, 16, -94, 67, 36, 240, 106, 105},
    {730, 38, 58, 43, 67, 36, 240, 93, 92},
    {740, 42, 110, 197, 69, 36, 240, 101, 101},
};
static void test_drive740(void)
{
    for (int dir=-1; dir<=1; dir+=2)
    {
        char key=dir>0?'W':'S';
        Controller car={.mode=MODE_SPEED,.tap=key,.tap_ms=590,
                        .speed_valid=true,.target_rps=dir*0.46f};
        Controller base=car;
        for (unsigned i=0;i<16;i++)
        {
            const int *r=drive740[i];
            Attitude a={.angle_deg=dir*r[1]/10.0f,.rate_dps=dir*r[2]/10.0f,
                        .accel_deg=dir*r[3]/10.0f};
            base.last_speed=car.last_speed=dir*r[5]/100.0f;
            base.ease_ms=0; /* 无延时恢复，模拟上一版 */
            if (i==15)
            {
                printf("%c before cutoff %.4f -> %.4f rps\n",key,base.target_rps,car.target_rps);
                assert(dir*car.target_rps>0 && dir*(base.target_rps-car.target_rps)>0.05f);
            }
            control_command(&car,0,&a);
            control_command(&base,0,&a);
            if(i<15){assert(car.tap==key && base.tap==key);}
        }
        assert(!car.tap && !base.tap && !car.target_rps && !car.ease_ms);
        Attitude level={0}, bump={.accel_deg=dir*8.0f};
        car=(Controller){.mode=MODE_SPEED,.tap=key,.tap_ms=700,.target_rps=dir*0.1f};
        control_command(&car,0,&bump);
        assert(car.ease_ms==50 && car.target_rps==dir*0.1f);
        for(unsigned j=0;j<6;j++)
        {
            float prev=car.target_rps;
            control_command(&car,0,&level);
            assert(fabsf(dir*(car.target_rps-prev)-(j<5?0.0125f:0.025f))<0.00001f);
        }
        control_command(&car,0,&bump);
        control_command(&car,'0',&level);
        assert(!car.ease_ms && !car.target_rps);
    }
    puts("PASS 740ms replay, reverse mirror, hard cutoff, recovery and cancel");
}
