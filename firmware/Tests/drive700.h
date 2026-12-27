/* 实车最后 16 帧。单位同 HIST，列为 ms、a10、g10、acc10、ref100、v100、lean100、左右 PWM。
 * 仅回放控制指令的姿态判断。700 ms 之后的帧均为合成输入。 */
static const int drive700[][9] = {
    {550, 39, -67, -6, 49, 25, 218, 109, 109},
    {560, 41, -17, 162, 51, 25, 218, 94, 93},
    {570, 41, -55, 32, 51, 25, 218, 108, 108},
    {580, 39, -63, 10, 54, 25, 218, 100, 99},
    {590, 38, -43, -5, 56, 32, 218, 95, 94},
    {600, 36, -70, -51, 59, 32, 245, 85, 83},
    {610, 39, 13, 173, 61, 32, 245, 67, 65},
    {620, 37, 12, -56, 61, 32, 245, 94, 93},
    {630, 37, 12, 26, 64, 32, 245, 89, 87},
    {640, 37, 68, 32, 66, 33, 245, 89, 87},
    {650, 35, 12, -99, 69, 33, 295, 82, 80},
    {660, 35, 106, -20, 69, 33, 295, 42, 41},
    {670, 36, 123, 32, 71, 33, 295, 78, 76},
    {680, 39, 196, 111, 73, 33, 295, 86, 84},
    {690, 38, 135, -102, 73, 28, 295, 107, 107},
    {700, 42, 190, 152, 73, 28, 345, 75, 73},
};
static void test_drive700(void)
{
    for(int dir=-1;dir<=1;dir+=2)
    {
        const char key=dir>0?'W':'S';
        Controller car={.mode=MODE_SPEED,.tap=key,.tap_ms=550};
        for(unsigned i=0;i<16;i++)
        {
            const int *row=drive700[i];
            assert(car.tap_ms==(unsigned)row[0]);
            Attitude a={.angle_deg=dir*row[1]/10.0f,.rate_dps=dir*row[2]/10.0f,
                        .accel_deg=dir*row[3]/10.0f};
            car.target_rps=dir*row[4]/100.0f;
            car.speed_valid=true;
            car.last_speed=dir*row[5]/100.0f;
            control_command(&car,0,&a);
            assert(car.tap==key);
        }
        assert(car.confirm_shock && car.transient_ms==30 && car.tap_ms==710);
        assert(fabsf(car.target_rps)<=0.731f);
        const Attitude cases[]={{.accel_deg=10.1f},{.accel_deg=-12.0f},
            {.angle_deg=6.0f},{.rate_dps=20.0f},{.accel_deg=18.0f}};
        for(unsigned j=0;j<sizeof(cases)/sizeof(cases[0]);j++)
        {
            Controller trial=car;
            control_command(&trial,0,&cases[j]);
            assert(!trial.tap && !trial.confirm_shock && !trial.target_rps);
        }
        Attitude level={0};
        Controller cancelled=car;
        control_command(&cancelled,'0',&level);
        assert(!cancelled.tap && !cancelled.confirm_shock);
        control_command(&car,0,&level);
        assert(!car.confirm_shock && car.tap==key && !car.transient_ms);
        for(unsigned t=720;t<3000;t+=10){control_command(&car,0,&level);}
        assert(car.tap_ms==3000);
        control_command(&car,0,&level);
        assert(!car.tap && !car.target_rps);
    }
    puts("PASS 16 pose frames and mirrored inputs, 710ms recovery/abort, cancel, 3000ms deadline");
}
