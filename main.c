/* ==========================================================================
 * main.c - 智能小车整车主控（STC89C52RC @ 11.0592MHz / SDCC）
 *
 * 结构：
 *   1. 时间基准     Timer0 自由运行（1.085us）+ 主循环 1ms 软计数
 *   2. 舵机         Timer1 中断产生 50Hz / 0.5~2.5ms 脉宽，上电 90 度
 *   3. 电机         L298N 四线，1ms 时隙软件 PWM（50Hz，20 级）
 *   4. 蜂鸣器       有源，低电平响，非阻塞鸣叫序列
 *   5. 数码管       单只共阳数码管，显示当前模式号，故障时闪烁
 *   6. 传感器       左右避障红外 + 左右循迹红外（软件消抖）
 *   7. 超声波       非阻塞状态机，带超时与连续故障判定
 *   8. 串口         9600（Timer2 作波特率），环形缓冲，指令校验 + 失联保护
 *   9. 红外遥控     INT1 下降沿 + 时间差解 NEC，校验反码，支持自学习
 *  10. 按键         INT0 下降沿 + 时间戳去抖，切换模式
 *  11. 模式         1 避障 / 2 循迹 / 3 蓝牙 / 4 遥控 / 5 待机
 *
 * 可靠性约定：
 *   - 主循环内没有任何死等，所有等待都有超时
 *   - 每个输入源都有失效判定：超声波连续超时 -> 只看红外并闪烁提示；
 *     蓝牙/遥控失联 -> 自动停车；循迹脱线超时 -> 停车报警
 *   - 数字滤波：传感器 2/3 一致才翻转，避免噪声误动作
 * ========================================================================== */
#include <reg52.h>
#include "board.h"

/* ============================ 全局状态 ============================ */
static unsigned char s_mode = MODE_AVOID;   /* 当前模式 */
static unsigned int  s_ms;                  /* 主循环毫秒计数 */
static unsigned int  s_ms_t;                /* 1ms 计数校准点 */

/* 前向声明 */
static void Motor_Set(signed char l, signed char r);

/* ======================================================================== */
/* 1. 时间基准                                                              */
/* ======================================================================== */
/* 读 16 位计时器：先读 TH0，再读 TL0，若期间发生进位则重读一次（最多重读 1 次） */
static unsigned int Time_Now(void)
{
    unsigned char h, l;

    do {
        h = TH0;
        l = TL0;
    } while (h != TH0);
    return ((unsigned int)h << 8) | l;
}

/* 用 16 位自由运行计时器换算毫秒；单次追赶上限 60ms，杜绝长时间跳变 */
static void Tick_Poll(unsigned int now)
{
    unsigned char n = 0;
    while ((unsigned int)(now - s_ms_t) >= TICK_1MS) {
        s_ms_t += TICK_1MS;
        s_ms++;
        if (++n >= 60) {
            s_ms_t = now;
            break;
        }
    }
}

/* ======================================================================== */
/* 2. 舵机：Timer1 每 20ms 输出一个 0.5~2.5ms 高电平脉冲                     */
/* ======================================================================== */
static volatile bit s_servo_phase;                /* 0=脉宽阶段 1=间隔阶段 */
static volatile unsigned int  s_servo_pulse;      /* 脉宽（机器周期数） */
static unsigned char s_servo_angle;
static unsigned char s_servo_target;

#define SERVO_FRAME  CY(20000)                    /* 20ms = 18432 周期 */

static unsigned int Servo_PulseOf(unsigned char a)
{
    /* 0 度 461 周期(0.5ms)，约 10.2 周期/度，误差 <1.5 度 */
    return (unsigned int)(461u + (unsigned int)a * 10u);
}

void Timer1_ISR(void) __interrupt(3)
{
    unsigned int reload;

    TR1 = 0;
    TF1 = 0;
    if (s_servo_phase == 0) {
        SERVO_PIN = 0;
        s_servo_phase = 1;
        reload = (unsigned int)(SERVO_FRAME - s_servo_pulse);
    } else {
        /* 每帧（20ms）限速逼近目标角，无需主循环参与 */
        if (s_servo_angle != s_servo_target) {
            if (s_servo_angle < s_servo_target) {
                s_servo_angle = (unsigned char)(s_servo_angle + SERVO_SLEW_STEP);
                if (s_servo_angle > s_servo_target)
                    s_servo_angle = s_servo_target;
            } else {
                s_servo_angle = (unsigned char)(s_servo_angle - SERVO_SLEW_STEP);
                if (s_servo_angle < s_servo_target)
                    s_servo_angle = s_servo_target;
            }
            s_servo_pulse = Servo_PulseOf(s_servo_angle);
        }
        SERVO_PIN = 1;
        s_servo_phase = 0;
        reload = s_servo_pulse;
    }
    reload = (unsigned int)(65536u - reload);
    TH1 = (unsigned char)(reload >> 8);
    TL1 = (unsigned char)(reload & 0xFF);
    TR1 = 1;
}

static void Servo_Init(void)
{
    s_servo_angle  = SERVO_CENTER;
    s_servo_target = SERVO_CENTER;
    s_servo_pulse  = Servo_PulseOf(SERVO_CENTER);
    s_servo_phase  = 0;
    SERVO_PIN = 1;
    TH1 = (unsigned char)((65536u - s_servo_pulse) >> 8);
    TL1 = (unsigned char)((65536u - s_servo_pulse) & 0xFF);
    ET1 = 1;
    TR1 = 1;
}

/* 目标角限制在 90±45 度范围内；实际转动由 Timer1 中断每 20ms 限速完成 */
static void Servo_SetTarget(unsigned char a)
{
    if (a < (unsigned char)(SERVO_CENTER - SERVO_HALF_RANGE))
        a = (unsigned char)(SERVO_CENTER - SERVO_HALF_RANGE);
    if (a > (unsigned char)(SERVO_CENTER + SERVO_HALF_RANGE))
        a = (unsigned char)(SERVO_CENTER + SERVO_HALF_RANGE);
    s_servo_target = a;
}

/* ======================================================================== */
/* 3. 电机：L298N 四线，1ms 时隙软件 PWM                                    */
/* ======================================================================== */
#define PWM_SLOTS   20

static signed char   s_m_l, s_m_r;
static unsigned char s_on_l, s_on_r;
static unsigned char s_slot;
static unsigned int  s_slot_t;
static bit           s_motor_direct;      /* 1 = 自检模式直接控制引脚，停用 PWM */

static unsigned char Duty_To_Slot(signed char v)
{
    unsigned char a = (v < 0) ? (unsigned char)(-v) : (unsigned char)v;
    if (a > 100)
        a = 100;
    return (unsigned char)(((unsigned int)a * PWM_SLOTS + 50u) / 100u);
}

static void Motor_Set(signed char l, signed char r)
{
    if (l > 100)  l = 100;
    if (l < -100) l = -100;
    if (r > 100)  r = 100;
    if (r < -100) r = -100;
    s_m_l  = l;
    s_m_r  = r;
    s_on_l = Duty_To_Slot(l);
    s_on_r = Duty_To_Slot(r);
}

/* 方向脚只负责方向，速度由 ENA/ENB 上的 PWM 占空比控制 */
static void Motor_Apply(unsigned char slot)
{
    unsigned char on;

    if (s_m_l > 0)      { M1_PIN = 1; M2_PIN = 0; }
    else if (s_m_l < 0) { M1_PIN = 0; M2_PIN = 1; }
    else                { M1_PIN = 0; M2_PIN = 0; }
    on = (unsigned char)(slot < s_on_l);
    MOTOR_EN_L_PIN = (s_m_l != 0) ? on : 0;

    if (s_m_r > 0)      { M3_PIN = 1; M4_PIN = 0; }
    else if (s_m_r < 0) { M3_PIN = 0; M4_PIN = 1; }
    else                { M3_PIN = 0; M4_PIN = 0; }
    on = (unsigned char)(slot < s_on_r);
    MOTOR_EN_R_PIN = (s_m_r != 0) ? on : 0;
}

static void Motor_Tick(unsigned int now)
{
    if (s_motor_direct)
        return;                            /* 自检模式接管引脚 */
    if ((unsigned int)(now - s_slot_t) < TICK_1MS)
        return;
    s_slot_t = now;
    s_slot++;
    if (s_slot >= PWM_SLOTS)
        s_slot = 0;
    Motor_Apply(s_slot);
}

/* ======================================================================== */
/* 4. 蜂鸣器：有源、低电平响，非阻塞鸣叫序列                                */
/* ======================================================================== */
static unsigned char s_bz_state;      /* 0 空闲 1 响 2 间隔 */
static unsigned char s_bz_left;
static unsigned int  s_bz_t;

static void Buzzer_BeepTimes(unsigned char n)
{
    if (n == 0)
        return;
    s_bz_left  = n;
    s_bz_state = 1;
    s_bz_t     = s_ms;
    BUZ_PIN = 0;
}

static void Buzzer_Tick(void)
{
    if (s_bz_state == 0)
        return;
    if ((unsigned int)(s_ms - s_bz_t) < 120u)
        return;
    s_bz_t = s_ms;
    if (s_bz_state == 1) {
        BUZ_PIN = 1;
        if (--s_bz_left == 0) {
            s_bz_state = 0;
            return;
        }
        s_bz_state = 2;
    } else {
        BUZ_PIN = 0;
        s_bz_state = 1;
    }
}

/* ======================================================================== */
/* 5. 数码管：单只共阳，bit1..bit7 = g f e d c b a，低电平点亮              */
/* ======================================================================== */
static const unsigned char code s_seg_map[10] = {
    0x03, 0x9F, 0x25, 0x0D, 0x99, 0x49, 0x41, 0x1F, 0x01, 0x09
};

static bit           s_seg_blink;     /* 1 = 故障闪烁 */
static bit           s_seg_on = 1;
static unsigned int  s_seg_t;
static unsigned char s_seg_val = 1;   /* 当前要显示的字符（默认模式号） */

static void Seg_Show(unsigned char d)
{
    s_seg_val = d;
    if (d > 9) {
        SEG_PORT = 0xFF;
        return;
    }
    SEG_PORT = (unsigned char)(s_seg_map[d] | 0x01);   /* bit0 未接，保持高 */
}

static void Seg_Tick(void)
{
    if (!s_seg_blink) {
        if (!s_seg_on) {
            s_seg_on = 1;
            Seg_Show(s_seg_val);
        }
        return;
    }
    if ((unsigned int)(s_ms - s_seg_t) < 250u)
        return;
    s_seg_t = s_ms;
    s_seg_on = (bit)!s_seg_on;
    if (s_seg_on)
        Seg_Show(s_seg_val);
    else
        SEG_PORT = 0xFF;
}

/* ======================================================================== */
/* 6. 红外传感器：4 路（避障 2 + 循迹 2），2/3 一致滤波                     */
/* ======================================================================== */
/* 4 路传感器合并为 4 字节：高 4 位计数，bit0 为滤波后电平，省内部 RAM */
static unsigned char s_sen[4];
static unsigned int  s_sen_t;

static void Sensor_Sample(unsigned char i, unsigned char raw)
{
    unsigned char c = (unsigned char)(s_sen[i] >> 4);

    if (raw) {
        if (c < 3)
            c++;
    } else if (c) {
        c--;
    }
    s_sen[i] = (unsigned char)((c << 4) | (unsigned char)(c >= 2));
}

static void Sensors_Poll(void)
{
    unsigned char v;

    if ((unsigned int)(s_ms - s_sen_t) < 5u)
        return;
    s_sen_t = s_ms;

    v = (unsigned char)(IR_ACTIVE_LOW ? !IR_L_PIN : IR_L_PIN);
    Sensor_Sample(0, v);
    v = (unsigned char)(IR_ACTIVE_LOW ? !IR_R_PIN : IR_R_PIN);
    Sensor_Sample(1, v);
    v = (unsigned char)(TRACK_ACTIVE_LOW ? !TRK_L_PIN : TRK_L_PIN);
    Sensor_Sample(2, v);
    v = (unsigned char)(TRACK_ACTIVE_LOW ? !TRK_R_PIN : TRK_R_PIN);
    Sensor_Sample(3, v);
}

#define IR_L_BLOCK()   (s_sen[0] & 0x01)
#define IR_R_BLOCK()   (s_sen[1] & 0x01)
#define TRK_L_HIT()    (s_sen[2] & 0x01)
#define TRK_R_HIT()    (s_sen[3] & 0x01)

/* ======================================================================== */
/* 7. 超声波：非阻塞状态机                                                  */
/* ======================================================================== */
#define SN_IDLE        0
#define SN_TRIG        1
#define SN_WAIT_RISE   2
#define SN_WAIT_FALL   3

static unsigned char s_sn_state;
static bit           s_sn_ok;          /* 1 = 最近读数有效 */
static unsigned char s_sn_err;         /* 连续失败次数 */
static unsigned int  s_sn_cm = 400;
static unsigned int  s_sn_t;           /* 阶段计时 / 回波起点（复用） */
static unsigned int  s_sn_t0;

static void Sonar_Fail(void)
{
    if (s_sn_err < 10)
        s_sn_err++;
    if (s_sn_err >= 3)
        s_sn_ok = 0;                    /* 连续 3 次失败 -> 判定异常 */
}

static void Sonar_Poll(unsigned int now)
{
    unsigned int w, cm;

    switch (s_sn_state) {
    case SN_IDLE:
        if ((unsigned int)(now - s_sn_t0) >= CY(65000)) {   /* 65ms 一次 */
            s_sn_t0 = now;
            s_sn_t  = now;
            SONAR_TRIG = 1;
            s_sn_state = SN_TRIG;
        }
        break;

    case SN_TRIG:
        if ((unsigned int)(now - s_sn_t) >= CY(12)) {       /* 12us 触发脉冲 */
            SONAR_TRIG = 0;
            s_sn_t = now;
            s_sn_state = SN_WAIT_RISE;
        }
        break;

    case SN_WAIT_RISE:
        if (SONAR_ECHO) {
            s_sn_t = now;                                  /* 记下回波起点 */
            s_sn_state = SN_WAIT_FALL;
        } else if ((unsigned int)(now - s_sn_t) >= CY(3000)) {  /* 3ms 无回波 */
            s_sn_state = SN_IDLE;
            Sonar_Fail();
        }
        break;

    case SN_WAIT_FALL:
        if (!SONAR_ECHO) {
            w  = (unsigned int)(now - s_sn_t);
            cm = (unsigned int)(((unsigned long)w * 187UL) / 10000UL);
            if (cm >= 2u && cm <= 400u) {
                s_sn_cm = cm;
                s_sn_ok = 1;
                s_sn_err = 0;
            } else {
                Sonar_Fail();
            }
            s_sn_state = SN_IDLE;
        } else if ((unsigned int)(now - s_sn_t) >= CY(28000)) {  /* 30ms 超时 */
            s_sn_state = SN_IDLE;
            Sonar_Fail();
        }
        break;

    default:
        s_sn_state = SN_IDLE;
        break;
    }
}

static unsigned int Sonar_Distance(void)
{
    return s_sn_ok ? s_sn_cm : 400u;    /* 传感器异常时按“无障碍”处理 */
}

/* ======================================================================== */
/* 8. 串口 / 蓝牙：9600 8N1，Timer2 作波特率发生器                          */
/* ======================================================================== */
#define RX_MASK  0x03
static unsigned char s_rx[4];
static volatile unsigned char s_rx_h, s_rx_t;

void Uart_ISR(void) __interrupt(4)
{
    unsigned char c, nh;

    if (RI) {
        RI = 0;
        c  = SBUF;
        nh = (unsigned char)((s_rx_h + 1) & RX_MASK);
        if (nh != s_rx_t) {             /* 缓冲满则丢弃新字节 */
            s_rx[s_rx_h] = c;
            s_rx_h = nh;
        }
    }
}

static unsigned char Uart_GetChar(unsigned char *c)
{
    if (s_rx_t == s_rx_h)
        return 0;
    *c = s_rx[s_rx_t];
    s_rx_t = (unsigned char)((s_rx_t + 1) & RX_MASK);
    return 1;
}

static void Uart_PutChar(unsigned char c)
{
    unsigned int t = Time_Now();
    TI = 0;
    SBUF = c;
    while (!TI && (unsigned int)(Time_Now() - t) < CY(2500)) {  /* 2.5ms 超时 */
    }
    TI = 0;
}

static void Uart_Init(void)
{
    SCON   = 0x50;      /* 模式1，允许接收 */
    T2CON  = 0x34;      /* RCLK=TCLK=1, TR2=1 */
    RCAP2L = 0xDC;      /* 9600 @ 11.0592MHz */
    RCAP2H = 0xFF;
    TL2    = 0xDC;
    TH2    = 0xFF;
    ES     = 1;
}

/* 状态回传：模式号 + 距离（两位） + 换行 */
static void Uart_SendStatus(unsigned char m, unsigned int d)
{
    Uart_PutChar((unsigned char)('0' + m));
    if (d > 99u)
        d = 99u;
    Uart_PutChar((unsigned char)('0' + d / 10u));
    Uart_PutChar((unsigned char)('0' + d % 10u));
    Uart_PutChar('\n');
}

/* ======================================================================== */
/* 9. 红外遥控：INT1 下降沿，按边沿间隔解 NEC（含反码校验）                 */
/* ======================================================================== */
/* 只保留命令字节与反码字节（地址段丢弃），足够区分遥控器按键 */
static volatile unsigned char s_rc_cmd;
static volatile unsigned char s_rc_inv;
static volatile bit s_rc_ready;
static bit s_rc_active;
static unsigned char s_rc_bits;
static unsigned int  s_rc_last;

void Ext1_ISR(void) __interrupt(2)
{
    unsigned int now = Time_Now();
    unsigned int dt  = (unsigned int)(now - s_rc_last);
    s_rc_last = now;

    if (dt > CY(11000)) {           /* 帧头：9ms 引导 + 4.5ms 间隔 */
        s_rc_active = 1;
        s_rc_bits   = 0;
        s_rc_cmd    = 0;
        s_rc_inv    = 0;
        return;
    }
    if (!s_rc_active) {
        if (dt > CY(3000)) {        /* 失去同步后重新对齐 */
            s_rc_active = 1;
            s_rc_bits   = 0;
            s_rc_cmd    = 0;
            s_rc_inv    = 0;
        }
        return;
    }
    {
        unsigned char b;

        if (dt > CY(1700)) {        /* 逻辑 1 */
            b = 1;
        } else if (dt > CY(700)) {  /* 逻辑 0 */
            b = 0;
        } else {
            s_rc_active = 0;        /* 间隔异常，放弃本帧 */
            return;
        }

        /* 位 0~15 是地址段（丢弃），16~23 命令，24~31 命令反码 */
        if (s_rc_bits >= 16 && s_rc_bits < 24) {
            s_rc_cmd = (unsigned char)((s_rc_cmd >> 1) | (unsigned char)(b << 7));
        } else if (s_rc_bits >= 24) {
            s_rc_inv = (unsigned char)((s_rc_inv >> 1) | (unsigned char)(b << 7));
        }

        if (++s_rc_bits >= 32) {
            s_rc_active = 0;
            if (s_rc_inv == (unsigned char)~s_rc_cmd)
                s_rc_ready = 1;     /* 反码校验通过才认这一帧 */
        }
    }
}

/* ======================================================================== */
/* 10. 按键：INT0 下降沿 + 时间戳去抖                                       */
/* ======================================================================== */
static volatile unsigned char s_key_press;
static unsigned int s_key_last;

void Ext0_ISR(void) __interrupt(0)
{
    unsigned int now = Time_Now();

    if ((unsigned int)(now - s_key_last) < CY(20000))   /* 20ms 去抖 */
        return;
    s_key_last = now;
    if (s_key_press < 100)
        s_key_press++;
}

/* ======================================================================== */
/* 11. 模式逻辑                                                             */
/* ======================================================================== */
#define AV_FWD    0
#define AV_SCAN   1
#define AV_BACK   2
#define AV_TURN   3

static unsigned char s_av_state;
static unsigned int  s_av_t;
static unsigned char s_av_turn;        /* 1 左转 2 右转 */
static unsigned char s_scan_step;      /* 扫描阶段：0 已看左，1 已看右 */
static unsigned int  s_sw_t;           /* 扫描阶段计时 */
static unsigned char s_dist_l = 255, s_dist_r = 255;
static bit           s_ir_ignore;
static unsigned int  s_ir_stuck;
static unsigned char s_trk_last;       /* 0 直 1 左 2 右 */
static unsigned int  s_trk_t;

static unsigned char s_bt_speed = 60;
static unsigned int  s_bt_t, s_bt_tx;

static unsigned char s_rc_map[RC_LEARN_SLOTS];
static unsigned char s_rc_cnt;
static unsigned int  s_rc_t;

static unsigned char s_sw_ang = SERVO_CENTER;   /* 巡航张望角度 */
static bit           s_sw_dir;                  /* 1 = 向右张望 */
static unsigned char s_front = 200;             /* 最近一次朝正前方测到的有效距离(cm) */

/* 实时距离（当前舵机方向），限幅到 250，无回波时沿用最近前向值 */
static unsigned char Live_CM(void)
{
    unsigned int cm;

    if (!s_sn_ok)
        return s_front;
    cm = s_sn_cm;
    if (cm > 250u)
        cm = 250u;
    return (unsigned char)cm;
}

/* 判断用的“前方距离”：
 * - 舵机朝前时用实时值，并刷新 s_front
 * - 舵机朝侧面张望时用最近一次前向值
 * - 无回波（近距离软目标吸声）时沿用 s_front —— 绝不因为丢回波而当成空旷 */
static unsigned int Avoid_Distance(void)
{
    unsigned int cm;

    if (!s_sn_ok) {
        /* 近距离软目标（手、布）容易丢回波：沿用最近前向值，
         * 若刚才就不远则直接判为障碍，绝不加速前进 */
        if (s_front <= AV_SLOW_CM)
            return AV_STOP_CM;
        return s_front;
    }

    cm = s_sn_cm;
    if (cm > 250u)
        cm = 250u;

    if ((unsigned char)(s_servo_angle + 15u) >= (unsigned char)SERVO_CENTER &&
        s_servo_angle <= (unsigned char)(SERVO_CENTER + 15u)) {
        s_front = (unsigned char)cm;
        return cm;
    }
    return s_front;
}

/* 避障：巡航时舵机在 90±20 度缓慢张望；遇障停车 -> 看左右 -> 后退 -> 转向 */
static void Avoid_Run(void)
{
    unsigned int d;
    unsigned char irl, irr;

    irl = IR_L_BLOCK();
    irr = IR_R_BLOCK();

    /* 左右红外同时长时间遮挡 -> 判定为卡死，改用超声波单源 */
    if (irl && irr) {
        if ((unsigned int)(s_ms - s_ir_stuck) >= AV_IR_STUCK_MS)
            s_ir_ignore = 1;
    } else {
        s_ir_stuck  = s_ms;
        s_ir_ignore = 0;
    }
    if (s_ir_ignore) {
        irl = 0;
        irr = 0;
    }

    s_seg_blink = (bit)!s_sn_ok;                  /* 超声波无回波 -> 数码管闪 */

    /* --- 巡航张望：左右小幅摆动，同时记录两侧余量 --- */
    if (s_av_state == AV_FWD && (unsigned int)(s_ms - s_sw_t) >= AV_SWEEP_MS) {
        s_sw_t = s_ms;
        Servo_SetTarget(s_sw_ang);
        if (s_sw_ang <= (unsigned char)(SERVO_CENTER - AV_SWEEP_DEG))
            s_dist_l = Live_CM();
        else if (s_sw_ang >= (unsigned char)(SERVO_CENTER + AV_SWEEP_DEG))
            s_dist_r = Live_CM();

        if (s_sw_dir)
            s_sw_ang = (unsigned char)(s_sw_ang + AV_SWEEP_DEG);
        else
            s_sw_ang = (unsigned char)(s_sw_ang - AV_SWEEP_DEG);

        if (s_sw_ang >= (unsigned char)(SERVO_CENTER + AV_SWEEP_HALF)) {
            s_sw_ang = (unsigned char)(SERVO_CENTER + AV_SWEEP_HALF);
            s_sw_dir = 0;
        }
        if (s_sw_ang <= (unsigned char)(SERVO_CENTER - AV_SWEEP_HALF)) {
            s_sw_ang = (unsigned char)(SERVO_CENTER - AV_SWEEP_HALF);
            s_sw_dir = 1;
        }
    }

    d = Avoid_Distance();

    switch (s_av_state) {
    case AV_FWD:
        if (d <= AV_STOP_CM || irl || irr) {
            Motor_Set(0, 0);
            s_av_state  = AV_SCAN;
            s_scan_step = 0;
            s_sw_t      = s_ms;
            Servo_SetTarget((unsigned char)(SERVO_CENTER - SERVO_HALF_RANGE));
        } else if (d <= AV_SLOW_CM) {
            Motor_Set(AV_SPEED_SLOW, AV_SPEED_SLOW);   /* 接近减速 */
        } else {
            Motor_Set(AV_SPEED_FAST, AV_SPEED_FAST);
        }
        break;

    case AV_SCAN:
        if ((unsigned int)(s_ms - s_sw_t) >= AV_SCAN_MS) {
            s_sw_t = s_ms;
            d = Live_CM();
            if (s_scan_step == 0) {
                s_dist_l    = (unsigned char)d;
                s_scan_step = 1;
                Servo_SetTarget((unsigned char)(SERVO_CENTER + SERVO_HALF_RANGE));
            } else {
                s_dist_r = (unsigned char)d;
                Servo_SetTarget(SERVO_CENTER);
                if (irl && !irr)
                    s_av_turn = 2;                /* 左侧有障碍 -> 右转 */
                else if (irr && !irl)
                    s_av_turn = 1;
                else
                    s_av_turn = (unsigned char)((s_dist_l > s_dist_r) ? 1 : 2);
                s_av_state = AV_BACK;
                s_av_t     = s_ms;
            }
        }
        break;

    case AV_BACK:
        Motor_Set(-55, -55);
        if ((unsigned int)(s_ms - s_av_t) >= AV_BACK_MS) {
            s_av_state = AV_TURN;
            s_av_t     = s_ms;
        }
        break;

    case AV_TURN:
        if (s_av_turn == 1)
            Motor_Set(-55, 60);
        else
            Motor_Set(60, -55);
        if ((unsigned int)(s_ms - s_av_t) >= AV_TURN_MS) {
            s_av_state = AV_FWD;
            s_sw_ang   = SERVO_CENTER;            /* 回到正前方继续张望 */
            s_sw_dir   = 1;
            s_sw_t     = s_ms;
        }
        break;

    default:
        s_av_state = AV_FWD;
        break;
    }
}

/* 循迹：两路传感器夹线。都压线=十字直行；单侧压线=该侧修正；
 * 都不压线时保持上一次修正 300ms，之后回直行（避免长直线误判脱线） */
static void Track_Run(void)
{
    unsigned char l = TRK_L_HIT();
    unsigned char r = TRK_R_HIT();

    if (l && r) {
        s_trk_last = 0;
        s_trk_t    = s_ms;
        Motor_Set(TRK_SPEED, TRK_SPEED);
    } else if (l) {
        s_trk_last = 1;
        s_trk_t    = s_ms;
        Motor_Set(TRK_TURN_SLOW, TRK_TURN_FAST);
    } else if (r) {
        s_trk_last = 2;
        s_trk_t    = s_ms;
        Motor_Set(TRK_TURN_FAST, TRK_TURN_SLOW);
    } else if ((unsigned int)(s_ms - s_trk_t) < TRK_HOLD_MS) {
        if (s_trk_last == 1)
            Motor_Set(TRK_TURN_SLOW, TRK_TURN_FAST);
        else if (s_trk_last == 2)
            Motor_Set(TRK_TURN_FAST, TRK_TURN_SLOW);
        else
            Motor_Set(TRK_SPEED, TRK_SPEED);
    } else {
        Motor_Set(TRK_SPEED, TRK_SPEED);            /* 直行找线 */
    }
}

/* 桌面边缘防跌落：车头两路下视红外（离地约 1cm）
 * 有反射 = 探头下方还有桌面；无反射 = 探头已越过桌边
 * 单侧到边 -> 向安全侧边走边转；两侧到边 -> 后退再原地转向 */
static void Edge_Run(void)
{
    unsigned char l = TRK_L_HIT();
    unsigned char r = TRK_R_HIT();

    switch (s_av_state) {
    case 0:                                   /* 正常巡行 */
        if (l && r) {
            s_trk_last = 0;                   /* 两侧都安全 */
            Motor_Set(ET_SPEED, ET_SPEED);
        } else if (l) {                       /* 右侧到边 -> 左转 */
            s_trk_last = 1;
            Motor_Set(-35, 55);
        } else if (r) {                       /* 左侧到边 -> 右转 */
            s_trk_last = 2;
            Motor_Set(55, -35);
        } else {                              /* 两侧都到边 -> 先退再转 */
            Motor_Set(0, 0);
            s_av_state = 1;
            s_av_t     = s_ms;
        }
        break;

    case 1:                                   /* 后退，把探头拉回桌面 */
        Motor_Set(-50, -50);
        if ((unsigned int)(s_ms - s_av_t) >= ET_BACK_MS) {
            s_av_state = 2;
            s_av_t     = s_ms;
        }
        break;

    default:                                  /* 原地转向安全侧 */
        if (s_trk_last == 1)
            Motor_Set(-55, 55);
        else
            Motor_Set(55, -55);
        if ((unsigned int)(s_ms - s_av_t) >= ET_TURN_MS)
            s_av_state = 0;
        break;
    }
}

static void Bt_Run(void)
{
    unsigned char c;

    while (Uart_GetChar(&c)) {
        switch (c) {
        case 'F': case 'f': Motor_Set((signed char)s_bt_speed, (signed char)s_bt_speed); break;
        case 'B': case 'b': Motor_Set((signed char)-s_bt_speed, (signed char)-s_bt_speed); break;
        case 'L': case 'l': Motor_Set(-40, (signed char)s_bt_speed); break;
        case 'R': case 'r': Motor_Set((signed char)s_bt_speed, -40); break;
        case 'S': case 's': Motor_Set(0, 0); break;
        default:
            if (c >= '1' && c <= '9')
                s_bt_speed = (unsigned char)(20 + (c - '1') * 10);
            break;
        }
        s_bt_t = s_ms;
    }

    if ((unsigned int)(s_ms - s_bt_t) >= BT_FAILSAFE_MS)
        Motor_Set(0, 0);                            /* 失联保护 */

    if ((unsigned int)(s_ms - s_bt_tx) >= BT_STATUS_MS) {
        s_bt_tx = s_ms;
        Uart_SendStatus(s_mode, Sonar_Distance());
    }
}

static void Rc_Run(void)
{
    unsigned char key, i;

    if (s_rc_ready) {
        s_rc_ready = 0;
        key    = s_rc_cmd;                          /* 命令字节即按键标识 */
        s_rc_t = s_ms;

        if (s_rc_cnt < RC_LEARN_SLOTS) {            /* 学习阶段 */
            unsigned char dup = 0;
            for (i = 0; i < s_rc_cnt; i++) {
                if (s_rc_map[i] == key)
                    dup = 1;
            }
            if (!dup) {
                s_rc_map[s_rc_cnt] = key;
                s_rc_cnt++;
                Buzzer_BeepTimes(s_rc_cnt);         /* 学习到第几个响几声 */
            }
        } else {
            for (i = 0; i < RC_LEARN_SLOTS; i++) {
                if (s_rc_map[i] != key)
                    continue;
                switch (i) {
                case 0: Motor_Set(60, 60);   break; /* 前进 */
                case 1: Motor_Set(-60, -60); break; /* 后退 */
                case 2: Motor_Set(-40, 60);  break; /* 左转 */
                case 3: Motor_Set(60, -40);  break; /* 右转 */
                default: Motor_Set(0, 0);    break; /* 停止 */
                }
            }
        }
    }

    if ((unsigned int)(s_ms - s_rc_t) >= RC_FAILSAFE_MS)
        Motor_Set(0, 0);                            /* 失联保护 */
}

/* ======================================================================== */
/* 自检模式（硬件排障用）                                                   */
/* ======================================================================== */
/* 6. 电机通道自检：M1+ → M1- → M3+ → M3- 各通电 1.2 秒，数码管显示 1~4 */
static unsigned char s_mt_step;
static unsigned int  s_mt_t;

static void MotorTest_Run(void)
{
    if ((unsigned int)(s_ms - s_mt_t) >= 1200u) {
        s_mt_t    = s_ms;
        s_mt_step = (unsigned char)((s_mt_step + 1) & 0x03);
        Seg_Show((unsigned char)(s_mt_step + 1));
    }

    /* 自检模式：使能全开，直接点动方向脚 */
    MOTOR_EN_L_PIN = 1;
    MOTOR_EN_R_PIN = 1;

    M1_PIN = (bit)(s_mt_step == 0);
    M2_PIN = (bit)(s_mt_step == 1);
    M3_PIN = (bit)(s_mt_step == 2);
    M4_PIN = (bit)(s_mt_step == 3);
}

/* 7. 舵机 + 超声波自检：舵机 45/90/135 度各停 1.5 秒，
 *    数码管显示超声波距离的十位（0~9），传感器无效时闪烁 */
static unsigned char s_st_step;
static unsigned int  s_st_t;

static void ServoTest_Run(void)
{
    unsigned int d;

    if ((unsigned int)(s_ms - s_st_t) >= 1500u) {
        s_st_t = s_ms;
        s_st_step = (unsigned char)((s_st_step + 1) % 3);
        if (s_st_step == 0)
            Servo_SetTarget((unsigned char)(SERVO_CENTER - SERVO_HALF_RANGE));
        else if (s_st_step == 1)
            Servo_SetTarget(SERVO_CENTER);
        else
            Servo_SetTarget((unsigned char)(SERVO_CENTER + SERVO_HALF_RANGE));
    }

    if ((unsigned int)(s_ms - s_seg_t) >= 300u) {
        s_seg_t = s_ms;
        d = Sonar_Distance();
        if (s_sn_ok) {
            if (d > 99u)
                d = 99u;
            Seg_Show((unsigned char)(d / 10u));   /* 显示距离十位 */
            s_seg_blink = 0;
        } else {
            Seg_Show(0);
            s_seg_blink = 1;                      /* 无回波：闪烁提示 */
        }
    }
}

/* 切换模式：数码管显示模式号 + 蜂鸣器响对应次数 */
static void Mode_Enter(unsigned char m)
{
    s_mode = m;

    /* 先彻底断开电机，避免退出自检模式时残留通电 */
    s_motor_direct = 0;
    Motor_Set(0, 0);
    M1_PIN = 0;
    M2_PIN = 0;
    M3_PIN = 0;
    M4_PIN = 0;

    Seg_Show(m);
    s_seg_blink = 0;
    Buzzer_BeepTimes((unsigned char)(m <= 5 ? m : 1));

    /* 复位各模式状态 */
    s_av_state  = AV_FWD;
    s_scan_step = 0;
    s_sw_t      = s_ms;
    s_dist_l    = 255;
    s_dist_r    = 255;
    s_ir_ignore = 0;
    s_ir_stuck  = s_ms;
    s_trk_last  = 0;
    s_trk_t     = s_ms;
    s_bt_t      = s_ms;
    s_bt_tx     = s_ms;
    s_bt_speed  = 60;
    s_rc_t      = s_ms;

    if (m == MODE_MOTORTEST) {
        s_motor_direct = 1;
        s_mt_step = 3;                 /* 第一次调用立即进入通道 1 */
        s_mt_t    = s_ms;
        Servo_SetTarget(SERVO_CENTER);
    } else if (m == MODE_SERVOTEST) {
        s_st_step    = 2;              /* 第一次调用立即从 45 度开始 */
        s_st_t       = s_ms;
        s_seg_t      = s_ms;
    } else if (m != MODE_AVOID) {
        Servo_SetTarget(SERVO_CENTER);              /* 非避障模式舵机回中 */
    }
}

static void Mode_Run(void)
{
    switch (s_mode) {
    case MODE_AVOID:     Avoid_Run();     break;
    case MODE_TRACK:     Track_Run();     break;
    case MODE_BT:        Bt_Run();        break;
    case MODE_RC:        Rc_Run();        break;
    case MODE_MOTORTEST: MotorTest_Run(); break;
    case MODE_SERVOTEST: ServoTest_Run(); break;
    case MODE_EDGE:      Edge_Run();      break;
    default:             Motor_Set(0, 0); break;
    }
}

/* ======================================================================== */
/* 初始化                                                                   */
/* ======================================================================== */
static void Board_Init(void)
{
    /* 端口初值：先写端口再配置功能，避免上电毛刺 */
    P0 = 0xFF;                 /* 数码管全灭 */
    P1 = 0x00;                 /* 电机全停 */
    P2 = 0xFF;                 /* 蜂鸣器关、超声波 TRIG 低、ECHO 上拉 */
    P3 = 0xFF;                 /* 全部输入上拉 */
    SONAR_TRIG = 0;
    BUZ_PIN    = 1;
    MOTOR_EN_L_PIN = 0;        /* 使能先关，等 PWM 接管 */
    MOTOR_EN_R_PIN = 0;

    /* Timer0 模式1（16 位自由运行，不作中断源），Timer1 模式1（舵机） */
    TMOD = 0x11;
    TH0  = 0;
    TL0  = 0;
    TR0  = 1;

    s_ms_t = Time_Now();
    s_ms   = 0;

    Servo_Init();

    /* 外部中断：按键(INT0) + 遥控(INT1)，下降沿触发 */
    IT0 = 1;
    IT1 = 1;
    EX0 = 1;
    EX1 = 1;

    Uart_Init();

    s_key_last = Time_Now();
    s_rc_last  = Time_Now();
    s_sn_t0    = 0;

    PT1 = 1;                   /* 舵机高优先级，保证脉宽精度 */
    EA  = 1;
}

/* ======================================================================== */
/* 主循环                                                                   */
/* ======================================================================== */
void main(void)
{
    unsigned int now;

    Board_Init();
    Mode_Enter(MODE_AVOID);    /* 上电：避障模式，数码管 1，响一声 */

    while (1) {
        now = Time_Now();

        Tick_Poll(now);
        Sonar_Poll(now);
        Motor_Tick(now);
        Sensors_Poll();
        Buzzer_Tick();

        if (s_key_press) {
            s_key_press = 0;
            Mode_Enter((unsigned char)(s_mode >= MODE_COUNT ? 1 : s_mode + 1));
        }

        Mode_Run();
        Seg_Tick();
    }
}
