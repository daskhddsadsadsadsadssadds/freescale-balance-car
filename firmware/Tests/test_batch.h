#include "../User/App/drive_log.c"
static void test_batch(void)
{
    drive_log_fault("IMU_INIT",100);
    assert(drive_batch.phase==2 && !drive_batch.total);
    drive_batch=(Batch){0};
    drive_log_begin('W',0);
    drive_log_fault("IMU_DATA",200);
    drive_log_fault("OVERRUN",300);
    assert(drive_batch.phase==1 && drive_batch.total==1 && drive_batch.fault_tick==200);
    assert(drive_batch.rows[0].end_tick==200 && !drive_batch.active);
    drive_batch=(Batch){0};
    drive_log_begin('L',0);
    assert(!drive_batch.total && !drive_batch.active);
    for(unsigned n=1;n<=12;n++)
    {
        drive_log_begin(n==8?'S':'W',-1.0f);
        drive_log_begin('S',9);
        for (unsigned j=0; j<(n==12?2U:11U); ++j)
        {
            int16_t axes[6]={16384,(int16_t)(-100*(int)n),(int16_t)j,0,0,-32768};
            drive_log_axes(axes);
        }
        drive_log_sample(10,-5.5f,0);
        drive_log_sample(n==12?3000:n*100,2.0f,n==8?-0.5f:0.25f);
        assert(drive_batch.active && drive_batch.total==n-1);
        drive_log_end(n==12?"DONE":n==11?"STOP":n==10?"IMU_DATA":n==9?"ZERO":"REPEAT",n*5000U,-15.5f,22.0f);
        drive_log_end("STOP",0,0,0);
        assert(drive_batch.total==n && !drive_batch.active);
        Trial row=drive_batch.rows[(n-1)%10];
        assert(row.initial==-10 && row.peak==55 && row.key==(n==8?'S':'W'));
    }
    drive_log_fault("IMU_DATA",60340U);
    assert(drive_batch.phase==2 && drive_batch.total==12);
    Batch snapshot=drive_batch;
    FILE *fp=NULL;
    assert(fopen_s(&fp,"batch_fixture.bin","wb")==0);
    assert(fwrite(&snapshot,sizeof(snapshot),1,fp)==1);
    fclose(fp);
    puts("PASS batch wrap, peak, mixed directions, stop and duplicate end");
}

