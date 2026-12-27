/**
 * @file    main.c
 * @brief   普中51-单核-A2 开发板 综合自检程序（STC89C52RC / SDCC）
 *
 * 用法：烧录一次即可，用板上按键切换测试项，不需要反复烧录。
 *        K3（P3.2）= 上一项        K4（P3.3）= 下一项
 *        切换时数码管显示当前测试编号（01~12），约 1 秒后进入该测试。
 *        某一项测试内部若要退出，按 K3/K4 即可跳转。
 *
 * 测试项：
 *   01 LED 流水灯           07 DS1302 时钟
 *   02 数码管               08 24C02 读写
 *   03 蜂鸣器音乐           09 红外遥控解码
 *   04 独立按键 K1/K2       10 LCD1602
 *   05 4x4 矩阵键盘         11 步进电机
 *   06 DS18B20 温度         12 电位器 AD
 *                            13 8x8 LED 点阵
 *                            14 点阵诊断(单点扫描, 12 组合)
 *                            15 点阵慢速单点扫描
 *
 * ============ 引脚分配（普中51-单核-A2，已对照原理图与配套例程） ============
 *  动态数码管  段选 P0.0~P0.7(a~dp)，经 74HC245；位选 74HC138：A=P2.2 B=P2.3 C=P2.4
 *              共阴，段码高电平点亮，138 输出低电平选中该位
 *  8 路 LED    P2.0~P2.7（D1~D8），共阳接法，低电平点亮
 *  蜂鸣器      P2.5（本板实测；资料里写的 P1.5 在这块板子上不响）
 *  独立按键    K1=P3.1  K2=P3.0  K3=P3.2  K4=P3.3，按下为低电平
 *  矩阵键盘    全部用 P1：行 P1.7~P1.4，列 P1.3~P1.0
 *  DS18B20     P3.7         DS1302  CE=P3.5 SCLK=P3.6 IO=P3.4
 *  24C02       SCL=P2.1  SDA=P2.0
 *  红外接收头  P3.2（INT0，与 K3 共用）
 *  步进电机    ULN2003：A=P1.3 B=P1.2 C=P1.1 D=P1.0
 *  LCD1602     数据 P0，RS=P2.6  RW=P2.5  EN=P2.7
 *  AD(XPT2046) CS=P3.5  DCLK=P3.6  DIN=P3.4  DOUT=P3.7，板上电位器走 0x94 通道
 *  晶振        11.0592MHz
 *
 * ============ 注意（A2 板引脚复用，属正常现象） ============
 *  1. 数码管位选 P2.2~P2.4 与 LED D3~D5 共用，显示数码管时这三只灯会微亮。
 *  2. 矩阵键盘与步进电机共用 P1 口；P1.5 同时是蜂鸣器。
 *  3. P3.2 同时接红外头和 K3，用遥控器时偶尔会顺带切换测试项。
 *  4. P3.0/P3.1 是下载串口，本程序的切换键已避开它们。
 *  5. P3.4~P3.7 被 DS1302、XPT2046、DS18B20 共用，故这三项分开测。
 */
#include <reg52.h>

/* 空操作（本机 SDCC 没有 intrins.h，直接用内联汇编） */
#define NOP()   do { __asm nop __endasm; } while (0)

/* ==================== 引脚别名 ==================== */
#define SMG_A       P22
#define SMG_B       P23
#define SMG_C       P24
#define BEEP        P25     /* 实测蜂鸣器接在 P2.5（不是资料里的 P1.5） */
#define I2C_SCL     P21
#define I2C_SDA     P20
#define DS1302_CE   P35
#define DS1302_SCLK P36
#define DS1302_IO   P34
#define DS18B20_DQ  P37
#define LCD_RS      P26
#define LCD_RW      P25
#define LCD_EN      P27
#define XPT_CS      P35
#define XPT_DCLK    P36
#define XPT_DIN     P34
#define XPT_DOUT    P37
#define KEY_NEXT    P33     /* K4：下一项 */
#define KEY_PREV    P32     /* K3：上一项（与红外头共用） */

/* ==================== 段码表（共阴） ==================== */
static const unsigned char code SEG_DIGIT[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};
static const unsigned char code SEG_HEX[16] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F,
    0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71
};
#define SEG_BLANK   0x00
#define SEG_DASH    0x40
#define SEG_E       0x79
#define SEG_r       0x50
#define SEG_P       0x73
#define SEG_A       0x77
#define SEG_K       0x76
#define SEG_DP      0x80

/* ==================== 通用延时 ==================== */
static void Delay10us(unsigned char n)
{
    while (n--) {
        NOP(); NOP(); NOP(); NOP(); NOP(); NOP();
    }
}

static void DelayUs(unsigned int us)
{
    while (us >= 10) {
        Delay10us(1);
        us -= 10;
    }
}

static void DelayMs(unsigned int ms)
{
    while (ms--) {
        unsigned char i;
        for (i = 0; i < 10; i++)
            Delay10us(10);
    }
}

/* ==================== 数码管 ==================== */
static unsigned char idata smg_buf[8];

static void Smg_Clear(void)
{
    unsigned char i;
    for (i = 0; i < 8; i++)
        smg_buf[i] = SEG_BLANK;
}

static void Smg_SetDigit(unsigned char sel, unsigned char d)
{
    if (sel > 7 || d > 9)
        return;
    smg_buf[sel] = SEG_DIGIT[d];
}

static void Smg_SetHex(unsigned char sel, unsigned char d)
{
    if (sel > 7)
        return;
    smg_buf[sel] = SEG_HEX[d & 0x0F];
}

static void Smg_SetRaw(unsigned char sel, unsigned char seg)
{
    if (sel > 7)
        return;
    smg_buf[sel] = seg;
}

static void Smg_Number(unsigned int val, unsigned char digits)
{
    unsigned char i;
    for (i = 0; i < digits; i++) {
        smg_buf[i] = SEG_DIGIT[val % 10];
        val /= 10;
    }
}

static void Smg_Scan(void)
{
    unsigned char i;
    for (i = 0; i < 8; i++) {
        P0 = SEG_BLANK;
        SMG_A = (i & 0x01) ? 1 : 0;
        SMG_B = (i & 0x02) ? 1 : 0;
        SMG_C = (i & 0x04) ? 1 : 0;
        P0 = smg_buf[i];
        Delay10us(100);
    }
    P0 = SEG_BLANK;
}

/* ==================== 按键（K3 上一项 / K4 下一项） ==================== */
/* 返回 0 无按键，1 上一项，2 下一项 */
static unsigned char Key_Poll(void)
{
    if (KEY_PREV == 0) {
        DelayMs(12);
        if (KEY_PREV == 0)
            return 1;
    }
    if (KEY_NEXT == 0) {
        DelayMs(12);
        if (KEY_NEXT == 0)
            return 2;
    }
    return 0;
}

/* 延时 ms 毫秒，期间轮询按键；有按键立即返回 1/2 */
static unsigned char Key_Wait(unsigned int ms)
{
    unsigned char cmd;
    while (ms >= 10) {
        DelayMs(10);
        ms -= 10;
        if ((cmd = Key_Poll())) {
            while (KEY_PREV == 0 || KEY_NEXT == 0)
                ;
            return cmd;
        }
    }
    return 0;
}

/* 延时期间同时刷新数码管 */
static unsigned char Smg_Wait(unsigned int ms)
{
    unsigned char cmd;
    while (ms >= 8) {
        Smg_Scan();
        ms -= 8;
        if ((cmd = Key_Poll())) {
            while (KEY_PREV == 0 || KEY_NEXT == 0)
                ;
            return cmd;
        }
    }
    return 0;
}

/* ==================== 蜂鸣器（无源，需方波） ==================== */
static void Beep_Tone(unsigned int half_us, unsigned int ms)
{
    unsigned long cycles;
    cycles = (unsigned long)ms * 1000UL / ((unsigned long)half_us * 2UL);
    while (cycles--) {
        BEEP = 0;
        DelayUs(half_us);
        BEEP = 1;
        DelayUs(half_us);
    }
    BEEP = 1;
}

/* 发声同时轮询按键（每约 10ms 一次），返回 0/1/2 */
static unsigned char Beep_Key(unsigned int half_us, unsigned int ms)
{
    unsigned long cycles;
    unsigned char cmd;
    unsigned int chunk;
    cycles = (unsigned long)ms * 1000UL / ((unsigned long)half_us * 2UL);
    while (cycles) {
        chunk = (cycles > 10UL) ? 10 : (unsigned int)cycles;
        cycles -= chunk;
        while (chunk--) {
            BEEP = 0;
            DelayUs(half_us);
            BEEP = 1;
            DelayUs(half_us);
        }
        if ((cmd = Key_Poll())) {
            while (KEY_PREV == 0 || KEY_NEXT == 0)
                ;
            return cmd;
        }
    }
    BEEP = 1;
    return 0;
}

/* ==================== 公共初始化 / 编号显示 ==================== */
static void Board_Init(void)
{
    EA = 0;
    P0 = SEG_BLANK;
    P1 = 0xFF;
    P2 = 0xFF;
    P3 = 0xFF;
    Smg_Clear();
}

static void Show_Index(unsigned char idx)
{
    Smg_Clear();
    Smg_Number((unsigned int)(idx + 1), 2);
    Smg_Wait(1000);
}

/* ==================================================================== */
/* 01 LED 流水灯（P2 低电平点亮）                                       */
/* ==================================================================== */
static unsigned char Run_Led(void)
{
    unsigned char i, cmd;
    while (1) {
        for (i = 0; i < 8; i++) {
            P2 = (unsigned char)~(1 << i);
            if ((cmd = Key_Wait(150))) return cmd;
        }
        P2 = 0xFF;
        if ((cmd = Key_Wait(300))) return cmd;
        P2 = 0x00;
        if ((cmd = Key_Wait(300))) return cmd;
        for (i = 0; i < 4; i++) {
            P2 = (unsigned char)~((1 << i) | (1 << (7 - i)));
            if ((cmd = Key_Wait(150))) return cmd;
        }
    }
}

/* ==================================================================== */
/* 02 数码管                                                            */
/* ==================================================================== */
static unsigned char Run_Smg(void)
{
    unsigned char d, i, cmd;
    while (1) {
        for (d = 0; d < 10; d++) {
            for (i = 0; i < 8; i++)
                Smg_SetDigit(i, d);
            if ((cmd = Smg_Wait(700))) return cmd;
        }
        Smg_Clear();
        for (i = 0; i < 8; i++)
            Smg_SetDigit(i, (unsigned char)(i + 1));
        if ((cmd = Smg_Wait(2000))) return cmd;
        for (i = 0; i < 8; i++) {
            Smg_Clear();
            Smg_SetDigit(i, 8);
            if ((cmd = Smg_Wait(400))) return cmd;
        }
    }
}

/* ==================================================================== */
/* 03 蜂鸣器：实测为无源蜂鸣器，接 P2.5（4kHz 最响）                     */
/*    这里播放《两只老虎》验证发声，数码管显示当前音符，按键可随时切走    */
/* ==================================================================== */
#define SONG_NUM 32

/* 音符 1~7 的半周期(us)，对应 C5~B5 */
static const unsigned int code NOTE_HALF[8] = {0, 956, 852, 759, 716, 638, 568, 506};

static const unsigned char code SONG_NOTE[SONG_NUM] = {
    1, 2, 3, 1,  1, 2, 3, 1,  3, 4, 5,  3, 4, 5,
    5, 6, 5, 4, 3, 1,  5, 6, 5, 4, 3, 1,  2, 5, 1,  2, 5, 1
};

/* 时值单位 150ms：1=八分音符 2=四分音符 4=二分音符 */
static const unsigned char code SONG_LEN[SONG_NUM] = {
    2, 2, 2, 2,  2, 2, 2, 2,  2, 2, 4,  2, 2, 4,
    1, 1, 1, 1, 1, 1,  1, 1, 1, 1, 1, 1,  2, 2, 4,  2, 2, 4
};

/* 输出方波 ms 毫秒，每 50ms 刷新一次数码管并查按键 */
static unsigned char Buzzer_Tone_Key(unsigned int half_us, unsigned int ms)
{
    unsigned long cycles;
    unsigned int seg;
    unsigned char cmd;

    while (ms) {
        seg = (ms > 50) ? 50 : ms;
        ms -= seg;
        cycles = (unsigned long)seg * 1000UL / ((unsigned long)half_us * 2UL);
        while (cycles--) {
            BEEP = 0;
            DelayUs(half_us);
            BEEP = 1;
            DelayUs(half_us);
        }
        Smg_Scan();
        if ((cmd = Key_Poll())) {
            BEEP = 1;
            return cmd;
        }
    }
    BEEP = 1;
    return 0;
}

/* 播放一遍，返回按键命令 */
static unsigned char Music_Play(void)
{
    unsigned char i, cmd;
    unsigned int ms;

    for (i = 0; i < SONG_NUM; i++) {
        ms = (unsigned int)SONG_LEN[i] * 150;
        Smg_Clear();
        Smg_SetDigit(0, SONG_NOTE[i]);
        if ((cmd = Buzzer_Tone_Key(NOTE_HALF[SONG_NOTE[i]], ms - 20))) return cmd;
        if ((cmd = Smg_Wait(20))) return cmd;
    }
    return 0;
}

static unsigned char Run_Beep(void)
{
    unsigned char cmd;
    while (1) {
        if ((cmd = Music_Play())) return cmd;
        if ((cmd = Smg_Wait(800))) return cmd;
    }
}

/* ==================================================================== */
/* 04 独立按键 K1/K2（K3/K4 本程序用于切换，按下即证明可用）            */
/* ==================================================================== */
static unsigned char Run_Key(void)
{
    unsigned char cmd;
    Smg_Clear();
    Smg_SetRaw(0, SEG_DASH);
    while (1) {
        Smg_Scan();
        if (P31 == 0) {                 /* K1 */
            Smg_Clear();
            Smg_SetDigit(0, 1);
            Beep_Tone(250, 60);
            while (P31 == 0) Smg_Scan();
            Smg_Clear();
            Smg_SetRaw(0, SEG_DASH);
        } else if (P30 == 0) {          /* K2 */
            Smg_Clear();
            Smg_SetDigit(0, 2);
            Beep_Tone(250, 60);
            while (P30 == 0) Smg_Scan();
            Smg_Clear();
            Smg_SetRaw(0, SEG_DASH);
        }
        if ((cmd = Key_Poll())) return cmd;
    }
}

/* ==================================================================== */
/* 05 矩阵键盘                                                          */
/* ==================================================================== */
static unsigned char Matrix_Scan(void)
{
    unsigned char col, i, row, key = 0;
    for (col = 0; col < 4; col++) {
        P1 = (unsigned char)(0xF0 | (~(0x08 >> col) & 0x0F));
        Delay10us(2);
        row = P1 & 0xF0;
        if (row != 0xF0) {
            for (i = 0; i < 4; i++) {
                if ((row & (0x80 >> i)) == 0) {
                    key = (unsigned char)(i * 4 + col + 1);
                    break;
                }
            }
        }
        P1 = 0xFF;
        if (key)
            break;
    }
    return key;
}

static unsigned char Run_Matrix(void)
{
    unsigned char key, cmd;
    Smg_Clear();
    Smg_SetRaw(0, SEG_DASH);
    while (1) {
        Smg_Scan();
        key = Matrix_Scan();
        if (key) {
            Smg_Clear();
            Smg_Number(key, 2);
            Beep_Tone(250, 50);
            while (Matrix_Scan())
                Smg_Scan();
        }
        if ((cmd = Key_Poll())) return cmd;
    }
}

/* ==================================================================== */
/* 06 DS18B20                                                           */
/* ==================================================================== */
static bit Ds18b20_Reset(void)
{
    bit presence;
    DS18B20_DQ = 0;
    Delay10us(50);
    DS18B20_DQ = 1;
    Delay10us(6);
    presence = DS18B20_DQ;
    Delay10us(40);
    return presence;
}

static void Ds18b20_WriteBit(bit b)
{
    DS18B20_DQ = 0;
    if (b) {
        Delay10us(1);
        DS18B20_DQ = 1;
        Delay10us(6);
    } else {
        Delay10us(6);
        DS18B20_DQ = 1;
        Delay10us(1);
    }
}

static void Ds18b20_WriteByte(unsigned char dat)
{
    unsigned char i;
    for (i = 0; i < 8; i++) {
        Ds18b20_WriteBit((bit)(dat & 0x01));
        dat >>= 1;
    }
}

static bit Ds18b20_ReadBit(void)
{
    bit b;
    DS18B20_DQ = 0;
    Delay10us(1);
    DS18B20_DQ = 1;
    Delay10us(1);
    b = DS18B20_DQ;
    Delay10us(5);
    return b;
}

static unsigned char Ds18b20_ReadByte(void)
{
    unsigned char i, dat = 0;
    for (i = 0; i < 8; i++) {
        dat >>= 1;
        if (Ds18b20_ReadBit())
            dat |= 0x80;
    }
    return dat;
}

static unsigned char Run_Temp(void)
{
    unsigned char lsb, msb, cmd;
    unsigned int rawu;
    int temp10;
    unsigned char neg;

    while (1) {
        if (Ds18b20_Reset()) {              /* 返回 1 = 无器件 */
            Smg_Clear();
            Smg_SetRaw(1, SEG_E);
            Smg_SetRaw(0, SEG_r);
            if ((cmd = Smg_Wait(1500))) return cmd;
            continue;
        }

        Ds18b20_WriteByte(0xCC);
        Ds18b20_WriteByte(0x44);

        Smg_Clear();
        Smg_SetRaw(7, SEG_DASH);
        Smg_SetRaw(6, SEG_DASH);
        Smg_SetRaw(5, SEG_DASH);
        Smg_SetRaw(4, SEG_DASH);
        if ((cmd = Smg_Wait(800))) return cmd;

        Ds18b20_Reset();
        Ds18b20_WriteByte(0xCC);
        Ds18b20_WriteByte(0xBE);
        lsb = Ds18b20_ReadByte();
        msb = Ds18b20_ReadByte();

        rawu = ((unsigned int)msb << 8) | lsb;
        neg = 0;
        if (rawu & 0x8000) {
            neg = 1;
            rawu = (unsigned int)(~rawu + 1);
        }
        temp10 = (int)(((unsigned long)rawu * 625UL) / 100UL);

        Smg_Clear();
        Smg_SetDigit(0, (unsigned char)(temp10 % 10));
        smg_buf[1] = (unsigned char)(SEG_DIGIT[(temp10 / 10) % 10] | SEG_DP);
        Smg_SetDigit(2, (unsigned char)((temp10 / 100) % 10));
        if (temp10 < 1000 && (temp10 / 100) % 10 == 0)
            smg_buf[2] = SEG_BLANK;
        if (neg)
            Smg_SetRaw(3, SEG_DASH);

        if ((cmd = Smg_Wait(2000))) return cmd;
    }
}

/* ==================================================================== */
/* 07 DS1302                                                            */
/* ==================================================================== */
static void Ds1302_WriteByte(unsigned char dat)
{
    unsigned char i;
    for (i = 0; i < 8; i++) {
        DS1302_IO = (bit)(dat & 0x01);
        dat >>= 1;
        DS1302_SCLK = 1;
        DS1302_SCLK = 0;
    }
}

static unsigned char Ds1302_ReadByte(void)
{
    unsigned char i, dat = 0;
    for (i = 0; i < 8; i++) {
        dat >>= 1;
        if (DS1302_IO)
            dat |= 0x80;
        DS1302_SCLK = 1;
        DS1302_SCLK = 0;
    }
    return dat;
}

static void Ds1302_WriteReg(unsigned char addr, unsigned char dat)
{
    DS1302_CE = 0;
    DS1302_SCLK = 0;
    DS1302_CE = 1;
    Ds1302_WriteByte(addr);
    Ds1302_WriteByte(dat);
    DS1302_CE = 0;
}

static unsigned char Ds1302_ReadReg(unsigned char addr)
{
    unsigned char dat;
    DS1302_CE = 0;
    DS1302_SCLK = 0;
    DS1302_CE = 1;
    Ds1302_WriteByte(addr);
    dat = Ds1302_ReadByte();
    DS1302_CE = 0;
    return dat;
}

static unsigned char Run_Rtc(void)
{
    unsigned char sec, min, hour, cmd;

    DS1302_CE = 0;
    sec = Ds1302_ReadReg(0x81);
    if (sec & 0x80) {                       /* 时钟停走则写入初始时间 */
        Ds1302_WriteReg(0x8E, 0x00);
        Ds1302_WriteReg(0x80, 0x56);
        Ds1302_WriteReg(0x82, 0x34);
        Ds1302_WriteReg(0x84, 0x12);
        Ds1302_WriteReg(0x8E, 0x80);
    }

    while (1) {
        sec  = Ds1302_ReadReg(0x81);
        min  = Ds1302_ReadReg(0x83);
        hour = Ds1302_ReadReg(0x85);

        Smg_Clear();
        Smg_SetDigit(0, sec & 0x0F);
        Smg_SetDigit(1, (sec >> 4) & 0x07);
        Smg_SetDigit(2, (min & 0x0F) | SEG_DP);
        Smg_SetDigit(3, (min >> 4) & 0x07);
        Smg_SetDigit(4, hour & 0x0F);
        Smg_SetDigit(5, (hour >> 4) & 0x03);

        if ((cmd = Smg_Wait(200))) return cmd;
    }
}

/* ==================================================================== */
/* 08 24C02                                                             */
/* ==================================================================== */
#define EEPROM_ADDR 0x00
#define EEPROM_TEST 0x5A

static void I2C_Start(void)
{
    I2C_SDA = 1;
    I2C_SCL = 1;
    Delay10us(1);
    I2C_SDA = 0;
    Delay10us(1);
    I2C_SCL = 0;
}

static void I2C_Stop(void)
{
    I2C_SDA = 0;
    I2C_SCL = 1;
    Delay10us(1);
    I2C_SDA = 1;
    Delay10us(1);
}

static unsigned char I2C_WriteByte(unsigned char dat)
{
    unsigned char i, ack;
    for (i = 0; i < 8; i++) {
        I2C_SDA = (bit)(dat & 0x80);
        dat <<= 1;
        I2C_SCL = 1;
        Delay10us(1);
        I2C_SCL = 0;
    }
    I2C_SDA = 1;
    I2C_SCL = 1;
    Delay10us(1);
    ack = (unsigned char)(I2C_SDA == 0);
    I2C_SCL = 0;
    return ack;
}

static unsigned char I2C_ReadByte(void)
{
    unsigned char i, dat = 0;
    I2C_SDA = 1;
    for (i = 0; i < 8; i++) {
        dat <<= 1;
        I2C_SCL = 1;
        Delay10us(1);
        if (I2C_SDA)
            dat |= 0x01;
        I2C_SCL = 0;
    }
    I2C_SDA = 1;
    I2C_SCL = 1;
    Delay10us(1);
    I2C_SCL = 0;
    return dat;
}

static unsigned char Eeprom_WriteByte(unsigned char addr, unsigned char dat)
{
    I2C_Start();
    if (!I2C_WriteByte(0xA0)) { I2C_Stop(); return 0; }
    if (!I2C_WriteByte(addr)) { I2C_Stop(); return 0; }
    if (!I2C_WriteByte(dat))  { I2C_Stop(); return 0; }
    I2C_Stop();
    DelayMs(6);
    return 1;
}

static unsigned char Eeprom_ReadByte(unsigned char addr, unsigned char *ok)
{
    unsigned char dat;
    *ok = 0;
    I2C_Start();
    if (!I2C_WriteByte(0xA0)) { I2C_Stop(); return 0; }
    if (!I2C_WriteByte(addr)) { I2C_Stop(); return 0; }
    I2C_Start();
    if (!I2C_WriteByte(0xA1)) { I2C_Stop(); return 0; }
    dat = I2C_ReadByte();
    I2C_Stop();
    *ok = 1;
    return dat;
}

static unsigned char Run_Eeprom(void)
{
    unsigned char rd, ok, cmd;

    I2C_SCL = 1;
    I2C_SDA = 1;

    while (1) {
        Smg_Clear();
        Smg_SetRaw(7, SEG_P);
        Smg_SetRaw(6, SEG_A);

        if (!Eeprom_WriteByte(EEPROM_ADDR, EEPROM_TEST)) {
            Smg_SetRaw(0, SEG_E);
            Smg_SetRaw(1, SEG_r);
            Beep_Tone(500, 300);
            if ((cmd = Smg_Wait(1500))) return cmd;
            continue;
        }

        rd = Eeprom_ReadByte(EEPROM_ADDR, &ok);
        if (ok && rd == EEPROM_TEST) {
            Smg_SetRaw(1, SEG_DIGIT[0]);
            Smg_SetRaw(0, SEG_K);           /* 显示 0K */
            Beep_Tone(250, 80);
            Beep_Tone(250, 80);
        } else {
            Smg_SetRaw(0, SEG_E);
            Smg_SetRaw(1, SEG_r);
            Beep_Tone(500, 300);
        }
        if ((cmd = Smg_Wait(1800))) return cmd;
    }
}

/* ==================================================================== */
/* 09 红外遥控（INT0 + Timer0 测脉宽，NEC 协议）                        */
/* ==================================================================== */
static volatile unsigned char ir_data[4];
static volatile unsigned char ir_bitcnt;
static volatile unsigned char ir_receiving;
static volatile unsigned char ir_ready;

void Ir_Isr(void) __interrupt(0)
{
    unsigned int dt;
    unsigned char byteIdx, bitIdx;

    TR0 = 0;
    dt = ((unsigned int)TH0 << 8) | TL0;
    TH0 = 0;
    TL0 = 0;
    TR0 = 1;

    if (dt > 9000) {                        /* 引导码约 13.5ms */
        ir_bitcnt = 0;
        ir_receiving = 1;
        ir_data[0] = 0;
        ir_data[1] = 0;
        ir_data[2] = 0;
        ir_data[3] = 0;
        return;
    }
    if (!ir_receiving)
        return;

    byteIdx = (unsigned char)(ir_bitcnt >> 3);
    bitIdx  = (unsigned char)(ir_bitcnt & 0x07);
    if (byteIdx > 3) {
        ir_receiving = 0;
        return;
    }
    if (dt > 1400)                          /* 约 2.25ms 为 1，1.12ms 为 0 */
        ir_data[byteIdx] |= (unsigned char)(1 << bitIdx);

    ir_bitcnt++;
    if (ir_bitcnt >= 32) {
        ir_receiving = 0;
        ir_ready = 1;
    }
}

static unsigned char Run_Ir(void)
{
    unsigned char cmd;

    P32 = 1;
    ir_ready = 0;
    ir_receiving = 0;
    TMOD = 0x01;
    TH0 = 0;
    TL0 = 0;
    IT0 = 1;
    EX0 = 1;
    TR0 = 1;
    EA = 1;

    Smg_Clear();
    Smg_SetRaw(7, SEG_DASH);
    Smg_SetRaw(6, SEG_DASH);

    while (1) {
        Smg_Scan();
        if (ir_ready) {
            ir_ready = 0;
            Smg_Clear();
            Smg_SetHex(5, (unsigned char)(ir_data[0] >> 4));
            Smg_SetHex(4, ir_data[0] & 0x0F);
            Smg_SetHex(1, (unsigned char)(ir_data[2] >> 4));
            Smg_SetHex(0, ir_data[2] & 0x0F);
            Beep_Tone(250, 40);
        }
        if ((cmd = Key_Poll())) break;
    }

    EX0 = 0;
    EA = 0;
    TR0 = 0;
    return cmd;
}

/* ==================================================================== */
/* 10 步进电机                                                          */
/* ==================================================================== */
static const unsigned char code STEP_SEQ[8] = {
    0x08, 0x0C, 0x04, 0x06, 0x02, 0x03, 0x01, 0x09
};

static unsigned char Run_Stepper(void)
{
    unsigned char step = 0, cmd = 0;

    /* ULN2003 是反相驱动：输入低 = 该相断开，先全部断电再开始 */
    P1 = 0xF0;
    Beep_Tone(250, 120);

    while (1) {
        P1 = (unsigned char)(STEP_SEQ[step] | 0xF0);   /* 只给一相通电 */
        Smg_Clear();
        Smg_SetHex(0, step);
        Smg_Scan();
        if ((cmd = Key_Wait(25))) break;

        P1 = 0xF0;                                     /* 断电间隔，降低平均电流 */
        if ((cmd = Key_Wait(25))) break;

        step = (unsigned char)((step + 1) & 0x07);
    }
    P1 = 0xF0;
    return cmd;
}

/* ==================================================================== */
/* 11 LCD1602                                                           */
/* ==================================================================== */
static void Lcd_WriteCmd(unsigned char cmd)
{
    LCD_RS = 0;
    LCD_RW = 0;
    P0 = cmd;
    Delay10us(1);
    LCD_EN = 1;
    Delay10us(1);
    LCD_EN = 0;
    DelayMs(2);
}

static void Lcd_WriteData(unsigned char dat)
{
    LCD_RS = 1;
    LCD_RW = 0;
    P0 = dat;
    Delay10us(1);
    LCD_EN = 1;
    Delay10us(1);
    LCD_EN = 0;
    DelayMs(1);
}

static void Lcd_ShowStr(unsigned char line, const char code *s)
{
    Lcd_WriteCmd(line ? 0xC0 : 0x80);
    while (*s)
        Lcd_WriteData((unsigned char)*s++);
}

static unsigned char Run_Lcd(void)
{
    unsigned char cmd;

    LCD_RW = 0;
    LCD_EN = 0;
    DelayMs(20);
    Lcd_WriteCmd(0x38);
    DelayMs(5);
    Lcd_WriteCmd(0x38);
    Lcd_WriteCmd(0x0C);
    Lcd_WriteCmd(0x06);
    Lcd_WriteCmd(0x01);
    Lcd_ShowStr(0, "PUZHONG A2 TEST");
    Lcd_ShowStr(1, "LCD1602  OK");

    while (1) {
        if ((cmd = Beep_Key(250, 60))) return cmd;
        if ((cmd = Key_Wait(1500))) return cmd;
    }
}

/* ==================================================================== */
/* 12 电位器 AD（XPT2046）                                              */
/* ==================================================================== */
static unsigned int Xpt_Read12(unsigned char cmd)
{
    unsigned char i;
    unsigned int val = 0;

    XPT_CS = 0;
    for (i = 0; i < 8; i++) {
        XPT_DIN = (bit)(cmd & 0x80);
        cmd <<= 1;
        XPT_DCLK = 1;
        XPT_DCLK = 0;
    }
    for (i = 0; i < 12; i++) {
        XPT_DCLK = 1;
        XPT_DCLK = 0;
        val <<= 1;
        if (XPT_DOUT)
            val |= 0x01;
    }
    XPT_CS = 1;
    return val;
}

static unsigned char Run_Ad(void)
{
    unsigned int val;
    unsigned char cmd;

    XPT_CS = 1;
    Xpt_Read12(0x94);                       /* 首次读数无效，丢弃 */

    while (1) {
        val = Xpt_Read12(0x94);
        Smg_Clear();
        Smg_Number((unsigned int)(val >> 4), 3);
        if ((cmd = Smg_Wait(150))) return cmd;
    }
}

/* ==================================================================== */
/* 13 8x8 LED 点阵                                                      */
/*    74HC595：SER=P3.4  SH_CP=P3.6  ST_CP=P3.5；列选 P0（低电平选中）   */
/*    注意：P0 与数码管段选共用，测点阵时数码管会乱亮，属正常            */
/* ==================================================================== */
#define MX_SER  P34
#define MX_SCK  P36
#define MX_RCK  P35

static unsigned char idata mat_buf[8];

static void Hc595_Write(unsigned char dat)
{
    unsigned char i;
    for (i = 0; i < 8; i++) {
        MX_SER = (bit)(dat & 0x80);
        dat <<= 1;
        MX_SCK = 1;
        MX_SCK = 0;
    }
    MX_RCK = 1;
    MX_RCK = 0;
}

/* 扫描一帧，约 3ms */
static void Matrix_ShowFrame(void)
{
    unsigned char col;
    for (col = 0; col < 8; col++) {
        P0 = 0xFF;                          /* 消隐，防拖影 */
        Hc595_Write(mat_buf[col]);
        P0 = (unsigned char)~(0x80 >> col);
        DelayUs(400);
    }
    P0 = 0xFF;
}

/* 显示 ms 毫秒，期间查按键 */
static unsigned char Matrix_Wait(unsigned int ms)
{
    unsigned char cmd;
    while (ms >= 4) {
        Matrix_ShowFrame();
        ms -= 4;
        if ((cmd = Key_Poll()))
            return cmd;
    }
    return 0;
}

static const unsigned char code MAT_HEART[8] = {
    0x00, 0x66, 0xFF, 0xFF, 0xFF, 0x7E, 0x3C, 0x18
};
static const unsigned char code MAT_CROSS[8] = {
    0x18, 0x18, 0x18, 0xFF, 0xFF, 0x18, 0x18, 0x18
};

static unsigned char Run_Dot(void)
{
    unsigned char i, j, cmd;

    while (1) {
        /* 1. 全亮：检查有没有坏点 */
        for (i = 0; i < 8; i++)
            mat_buf[i] = 0xFF;
        if ((cmd = Matrix_Wait(1500))) return cmd;

        /* 2. 竖线从左扫到右，再横线从上扫到下 */
        for (i = 0; i < 8; i++) {
            for (j = 0; j < 8; j++)
                mat_buf[j] = 0x00;
            mat_buf[i] = 0xFF;
            if ((cmd = Matrix_Wait(200))) return cmd;
        }
        for (i = 0; i < 8; i++) {
            for (j = 0; j < 8; j++)
                mat_buf[j] = (unsigned char)(0x80 >> i);
            if ((cmd = Matrix_Wait(200))) return cmd;
        }

        /* 3. 棋盘格，检查交叉点是否串亮 */
        for (i = 0; i < 8; i++)
            mat_buf[i] = (unsigned char)((i & 0x01) ? 0xAA : 0x55);
        if ((cmd = Matrix_Wait(1200))) return cmd;

        /* 4. 十字 */
        for (i = 0; i < 8; i++)
            mat_buf[i] = MAT_CROSS[i];
        if ((cmd = Matrix_Wait(1200))) return cmd;

        /* 5. 心形 */
        for (i = 0; i < 8; i++)
            mat_buf[i] = MAT_HEART[i];
        if ((cmd = Matrix_Wait(1200))) return cmd;
    }
}

/* ==================================================================== */
/* 14 点阵诊断                                                          */
/*   逐个试 12 种驱动组合，每种让点阵全亮 2.5 秒：                        */
/*     1~8  ：单字节（单色点阵），两种时钟脚顺序 × 行极性 × 列极性         */
/*     9~12 ：双字节（双色点阵，两片 595 级联）                           */
/*   开始时数码管显示编号，然后蜂鸣器响“编号”声，接着全亮 2.5 秒          */
/*   哪个编号能让点阵亮起来，就说明该组合正确                            */
/* ==================================================================== */
static void Hc595_Shift(unsigned char dat, unsigned char swap)
{
    unsigned char i;
    for (i = 0; i < 8; i++) {
        P34 = (bit)(dat & 0x80);
        dat <<= 1;
        if (swap) {
            P35 = 1; P35 = 0;           /* P3.5 当移位时钟 */
        } else {
            P36 = 1; P36 = 0;           /* P3.6 当移位时钟 */
        }
    }
}

static void Hc595_Latch(unsigned char swap)
{
    if (swap) {
        P36 = 1; P36 = 0;
    } else {
        P35 = 1; P35 = 0;
    }
}

/* 单点扫描：一次只点 1 颗 LED，避免整列大电流导致看不出来 */
static void Matrix_TryDots(unsigned char combo, unsigned int ms)
{
    unsigned char swap, dbl, rowdat, coldat, r, c;
    unsigned int t;

    swap = (unsigned char)(combo & 0x01);
    dbl  = (unsigned char)((combo >= 8) ? 1 : 0);

    for (t = 0; t < ms; t += 16) {
        for (r = 0; r < 8; r++) {
            for (c = 0; c < 8; c++) {
                rowdat = (unsigned char)((combo & 0x02) ? ~(0x80 >> r) : (0x80 >> r));
                coldat = (unsigned char)((combo & 0x04) ? (0x80 >> c) : ~(0x80 >> c));
                Hc595_Shift(rowdat, swap);
                if (dbl)
                    Hc595_Shift((unsigned char)~rowdat, swap);   /* 另一颜色全灭 */
                Hc595_Latch(swap);
                P0 = coldat;
                DelayUs(400);
            }
        }
        if (Key_Poll()) {
            P0 = 0xFF;
            return;
        }
    }
    P0 = 0xFF;
}

static unsigned char Run_DotDiag(void)
{
    unsigned char combo, k, cmd;

    while (1) {
        for (combo = 0; combo < 12; combo++) {
            Smg_Clear();
            Smg_Number((unsigned int)(combo + 1), 2);
            if ((cmd = Smg_Wait(900))) return cmd;

            for (k = 0; k <= combo; k++) {      /* 响 combo+1 声，方便数 */
                if ((cmd = Beep_Key(250, 90))) return cmd;
                if ((cmd = Key_Wait(110))) return cmd;
            }
            Matrix_TryDots(combo, 2500);
        }
        if ((cmd = Key_Wait(600))) return cmd;
    }
}

/* ==================================================================== */
/* 15 点阵慢速单点扫描                                                  */
/*   按丝印定义：SER=P3.4  SCLK=P3.6  RCLK=P3.5，行高有效、列低有效       */
/*   一次只点 1 颗 LED，每颗停 250ms，64 颗逐个点亮，便于肉眼确认         */
/* ==================================================================== */
static unsigned char Run_DotSlow(void)
{
    unsigned char r, c, cmd;

    while (1) {
        for (r = 0; r < 8; r++) {
            for (c = 0; c < 8; c++) {
                Hc595_Shift((unsigned char)(0x80 >> r), 0);
                Hc595_Latch(0);
                P0 = (unsigned char)~(0x80 >> c);
                if ((cmd = Key_Wait(250))) {
                    P0 = 0xFF;
                    return cmd;
                }
            }
        }
    }
}

/* ==================================================================== */
/* 调度                                                                 */
/* ==================================================================== */
#define TEST_COUNT 15

static unsigned char Run_Test(unsigned char idx)
{
    switch (idx) {
    case 0:  return Run_Led();
    case 1:  return Run_Smg();
    case 2:  return Run_Beep();
    case 3:  return Run_Key();
    case 4:  return Run_Matrix();
    case 5:  return Run_Temp();
    case 6:  return Run_Rtc();
    case 7:  return Run_Eeprom();
    case 8:  return Run_Ir();
    case 9:  return Run_Lcd();
    case 10: return Run_Stepper();
    case 11: return Run_Ad();
    case 12: return Run_Dot();
    case 13: return Run_DotDiag();
    default: return Run_DotSlow();
    }
}

void main(void)
{
    unsigned char cur = 0;
    unsigned char cmd;

    Board_Init();

    while (1) {
        cmd = Run_Test(cur);
        if (cmd == 2)
            cur = (unsigned char)((cur + 1) % TEST_COUNT);
        else
            cur = (unsigned char)((cur + TEST_COUNT - 1) % TEST_COUNT);
        Board_Init();
        Show_Index(cur);
        Board_Init();
    }
}
