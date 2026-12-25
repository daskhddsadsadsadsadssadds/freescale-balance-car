/**
 * @file    tune.c
 * @brief   蓝牙调参命令解析（GET/SET/SAVE/LOAD/DEFAULT/HIST/LAST/STREAM/HELP）。
 *
 * 这是主循环空闲时调用的「命令解释器」。它把 console 收到的一行文本切成
 * 空格分隔的词（SET / SPEED / KP / 8），按命令名分发到对应处理：
 *
 *   GET            打印当前六项增益（DEFAULT/RAM/FLASH 表示来源）
 *   SET ANGLE/SPEED KP/KI/KD n   在线改某一项增益（只改 RAM，立即生效）
 *   SAVE           把当前增益写入 Flash，然后触发重新标定
 *   LOAD           从 Flash 读回已保存参数
 *   DEFAULT        恢复编译默认值到 RAM
 *   HIST n         查最近 16 帧行进记录中的某一帧
 *   LAST           重发最近一次 W/S 的 END 回执
 *   STREAM ON/OFF  开关 100ms 实时遥测
 *
 * 一个重要的工程取舍（文件头原注释）：所有小数用整数格式化输出，避免引入
 * printf 的浮点库，否则 Flash 占用会超出这颗 C8T6 的 64 KiB。
 */
/* 使用整数格式化小数，避免嵌入式 printf 浮点库占用 Flash。 */
#include "tune.h"
#include "gains.h"
#include "pid_store.h"
#include <stdio.h>
#include <string.h>

static bool stream;
/* 记录判定前的状态，输出为上一周期实际下发的 PWM。保存在 RAM，不写 Flash。 */
typedef struct
{
    int16_t ms, angle, rate, accel, ref, speed, lean, left, right;
} DriveFrame;
#define HISTORY_SIZE 16U
static DriveFrame history[HISTORY_SIZE];
static unsigned head_frame, frames;
static char direction;
static int16_t scaled(float value, float factor)
{
    float n = value * factor;
    return n >= -32767 && n <= 32767 ? (int16_t)n : INT16_MIN;
}

void drive_history(char key, unsigned elapsed, const Controller *car,
                   const Attitude *pose, WheelSpeed wheels, MotorOutput previous)
{
    if (!elapsed)
    {
        direction = key;
        head_frame = frames = 0;
        return;
    }
    history[head_frame] = (DriveFrame){
        (int16_t)elapsed, scaled(pose->angle_deg,10), scaled(pose->rate_dps,10),
        scaled(pose->accel_deg,10), scaled(car->target_rps,100),
        scaled(wheels.left_rps + wheels.right_rps,50), scaled(car->target_deg,100),
        previous.left, previous.right
    };
    head_frame = (head_frame+1U)%HISTORY_SIZE;
    if (frames < HISTORY_SIZE) { ++frames; }
}

static void history_reply(char *out, const char *s)
{
    unsigned offset = 0;
    for (; *s; ++s)
    {
        if (*s<'0' || *s>'9' || (offset=10U*offset+(unsigned)(*s-'0'))>=HISTORY_SIZE)
        {
            strcpy(out,"ERR HIST 0..15\r\n");
            return;
        }
    }
    if (offset >= frames) { strcpy(out,"NO FRAME\r\n"); return; }
    DriveFrame f = history[(head_frame+HISTORY_SIZE-1U-offset)%HISTORY_SIZE];
    snprintf(out,REPLY_SIZE,"H %c %dms a10=%d g10=%d acc10=%d ref100=%d v100=%d lean100=%d pwm=%d,%d\r\n",
             direction,f.ms,f.angle,f.rate,f.accel,f.ref,f.speed,f.lean,f.left,f.right);
}
/* 只在 RAM 中保存最后一次完成或中断的行进，不占用参数页。 */
static char last_drive[REPLY_SIZE];
void tune_record_drive(const char *report)
{
    snprintf(last_drive, sizeof(last_drive), "%s", report);
}
static const char *source="DEFAULT";
bool tune_stream(void) { return stream; }
void tune_init(void)
{
    frames = head_frame = 0;
    last_drive[0] = 0;
    Gains stored;
    if (pid_load(&stored)) { gains=stored; source="FLASH"; }
    else { gains=factory; source="DEFAULT"; }
    stream=false;
}

/* 只接受非负十进制，最多三位小数。拒绝符号、指数、NaN 和尾随字符。 */
static bool decimal(const char *s, float *value)
{
    if (*s<'0' || *s>'9') { return false; }
    unsigned n=0, scale=1;
    while (*s>='0' && *s<='9')
    {
        n=n*10U+(unsigned)(*s++-'0');
        if (n>100U) { return false; }
    }
    if (*s=='.')
    {
        ++s;
        if (!*s) { return false; }
        while (*s>='0' && *s<='9' && scale<1000U)
        {
            n=n*10U+(unsigned)(*s++-'0');
            scale*=10U;
        }
    }
    *value=(float)n/(float)scale;
    return !*s;
}

static void report(char *out)
{
    unsigned v[6];
    for (unsigned i=0;i<6;i++) { v[i]=(unsigned)(gains.v[i]*1000.0f+0.5f); }
#define PART(i) v[i]/1000U,v[i]%1000U
    snprintf(out,REPLY_SIZE,"OK %s KP KI KD\r\nANGLE %u.%03u %u.%03u %u.%03u\r\nSPEED %u.%03u %u.%03u %u.%03u\r\n",
             source,PART(0),PART(1),PART(2),PART(3),PART(4),PART(5));
#undef PART
}

char tune_line(char *line, char *out, Controller *car, bool idle, bool busy)
{
    char *arg[5]={0};
    unsigned n=0;
    for (char *p=line;*p;++p)
    {
        if (*p==' ') { *p=0; continue; }
        if (p==line || !p[-1]) { if (n==5) { break; } arg[n++]=p; }
        if (*p>='a' && *p<='z') { *p=(char)(*p-'a'+'A'); }
    }
    strcpy(out,"ERR SYNTAX type HELP\r\n");
    if (!n) { return 0; }
    if (n==1 && !arg[0][1] && strchr("ABCH",arg[0][0]))
    {
        *out=0;
        return arg[0][0];
    }
    if (n==1 && !strcmp(arg[0],"HELP"))
    {
        strcpy(out,"W/S/L/R tap | 0 brake | X stop | B | HIST n | LAST | GET | SET ANGLE/SPEED KP/KI/KD n | SAVE=CAL+RUN | LOAD | DEFAULT | STREAM ON/OFF\r\n");
    }
    else if (n==1 && !strcmp(arg[0],"GET")) { report(out); }
    else if (n==2 && !strcmp(arg[0],"HIST")) { history_reply(out,arg[1]); }
    else if (n==1 && !strcmp(arg[0],"LAST"))
    {
        strcpy(out, last_drive[0] ? last_drive : "NO DRIVE RECORD\r\n");
    }
    else if (n==2 && !strcmp(arg[0],"STREAM") &&
             (!strcmp(arg[1],"ON") || !strcmp(arg[1],"OFF")))
    {
        stream=!strcmp(arg[1],"ON");
        strcpy(out,stream?"OK STREAM ON\r\n":"OK STREAM OFF\r\n");
    }
    else if (busy) { strcpy(out,"ERR BUSY\r\n"); }
    else if (n==4 && !strcmp(arg[0],"SET"))
    {
        int base=!strcmp(arg[1],"ANGLE") ? 0 : !strcmp(arg[1],"SPEED") ? 3 : -1;
        int term=!strcmp(arg[2],"KP") ? 0 : !strcmp(arg[2],"KI") ? 1 :
                 !strcmp(arg[2],"KD") ? 2 : -1;
        if (base<0 || term<0) { return 0; }
        Gains next=gains;
        if (!decimal(arg[3],&next.v[base+term]) || !gains_valid(&next))
        {
            strcpy(out,"ERR VALUE angle 20..90 0..20 0..8 speed 0..12 0..10 0..1\r\n");
            return 0;
        }
        gains_apply(car,next);
        source="RAM";
        report(out);
    }
    else if (n==1 && (!strcmp(arg[0],"SAVE") || !strcmp(arg[0],"LOAD") ||
                     !strcmp(arg[0],"DEFAULT")))
    {
        if (!idle || car->mode!=MODE_IDLE) { strcpy(out,"ERR STOP WITH X FIRST\r\n"); return 0; }
        Gains next=factory;
        if (!strcmp(arg[0],"SAVE"))
        {
            if (!pid_save(&gains)) { strcpy(out,"ERR FLASH VERIFY\r\n"); return 0; }
            source="FLASH";
            report(out);
            strcat(out,"CAL HOLD STILL 1.5S AUTO RUN WITHIN 6S X STOP\r\n");
            return TUNE_SAVED;
        }
        else
        {
            bool load=!strcmp(arg[0],"LOAD");
            if (load && !pid_load(&next)) { strcpy(out,"ERR NO VALID SAVE\r\n"); return 0; }
            gains_apply(car,next);
            source=load?"FLASH":"DEFAULT";
        }
        report(out);
    }
    return 0;
}
