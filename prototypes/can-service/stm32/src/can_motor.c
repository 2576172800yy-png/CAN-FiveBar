/*
 * CAN 控制双电机（Flash 版，适配新换的 STM32F407）
 *
 * 硬件（引脚映射手册）：
 *   CAN_RX = PB8 (AF9)   CAN_TX = PB9 (AF9)   -> TJA1050 -> U12 (CANL / CANH)
 *   电机 A: AIN1=PB0 AIN2=PB1 PWMA=PA8 (TIM1_CH1)
 *   电机 B: BIN1=PG0 BIN2=PE7 PWMB=PE9（主循环软件 PWM）
 *   STBY  : PC5（高有效）
 *   编码器: PA0/PA1 (TIM2)、PD12/PD13 (TIM4)
 *
 * 设计要点：
 *   - 全轮询，不使用任何中断。
 *   - 电机 B 的 PWM 在主循环里用 TIM1 的计数器生成，20 kHz。
 *   - CAN 500 kbps；正常模式按条件回传，回环模式自测。
 *   - 1 秒内没有有效命令则自动停机（失效保护）。
 *   - 上电 STBY 保持低，仅有效 107 唤醒心跳允许使能驱动。
 *   - HSE 8 MHz 起不来时自动退回 HSI 16 MHz（CAN 位时序、PWM 参数自适应）。
 *
 * 接收报文（标准帧，11 位 ID，500 kbps）：
 *   0x101  电机 A：[0] 模式 0=停(滑行) 1=正转 2=反转 3=刹车
 *                  [1..2] 速度 0..1000（小端，0.1%）
 *                  [3..4] 持续时间 ms（小端，0 = 收到下一条前一直运行）
 *   0x102  电机 B：同上
 *   0x103/0x104：A/B 目标位置，4 字节有符号输出轴计数（相对本次上电零点）
 *   0x105：原子双轴目标，8 字节 int32 LE；每轴 +/-1716，位置周期提交
 *   0x100  广播：  [0] 0x00 全部停止 / 0x01 全部刹车 / 0x02 清除
 *
 * 遥测块固定在 0x2001E000，调试器可直接读取。
 */

#include "stm32f4xx.h"
#include <stdint.h>
#include <stddef.h>

#define PWM_ARR_HSE     8399u         /* 168 MHz / 8400 = 20 kHz          */
#define PWM_ARR_HSI     799u          /* 16 MHz  / 800  = 20 kHz          */
#define PERIODS_PER_MS  20u           /* 20 kHz -> 50 us 一个周期         */
#define CMD_TIMEOUT_MS  1000u

#define MAGIC_INIT      0x43414E31u   /* "CAN1"：固件已初始化             */
#define MAGIC_NOHSE     0xDEAD0001u   /* 仅用于诊断                       */
#define BOOT_MAGIC      0xA5A5A5A5u   /* 预先写入 0x2001E100 即进入回环   */
#define BOOT_MAGIC_ADDR 0x2001E100u
#define JOG_LOCK_CMD    0x4A4F4700u   /* ST-Link 单轴标定命令              */
#define JOG_A_FWD_CMD   0x4A4F4701u
#define JOG_A_REV_CMD   0x4A4F4702u
#define JOG_B_FWD_CMD   0x4A4F4703u
#define JOG_B_REV_CMD   0x4A4F4704u
#define JOG_STOP_CMD    0x4A4F470Fu
#define JOG_UNLOCK_CMD  0x4A4F47FFu
#define JOG_SPEED       200u          /* 20%，每次点动最多 500 ms          */
#define JOG_TIME_MS     500u
#define POS_DEBUG_ENTER 0x504F5301u
#define POS_DEBUG_STOP  0x504F5302u
#define POS_DEBUG_EXIT  0x504F5303u
#define POS_PATH_START  0x50415401u
#define POS_PATH_STOP   0x50415402u
#define POS_PATH_ADDR   0x2001E100u
#define POS_PATH_MAX    256u
#define ENC_COUNTS_REV  3432
#define POS_LIMIT_COUNTS (ENC_COUNTS_REV / 2) /* +/-180 degrees             */
#define POS_DEADBAND     25          /* about 2.6 degrees                 */
#define POS_MIN_DUTY     180u        /* 18%, measured motor start region   */
#define POS_MAX_DUTY     250u        /* 25%, conservative commissioning   */

static uint32_t g_pwm_arr = PWM_ARR_HSE;
static uint32_t g_sysclk;

typedef struct {
    uint32_t magic;
    uint32_t loopback;      /* 1 = 回环自测模式                        */
    uint32_t cmd;           /* 调试器写 0xA5A5A5A5 即切换到回环自测     */
    uint32_t rx_count;
    uint32_t last_id;
    uint32_t last_dlc;
    uint32_t last_data_lo;
    uint32_t last_data_hi;
    uint32_t can_msr;
    uint32_t can_esr;
    uint32_t can_btr;
    uint32_t mode_a;
    uint32_t mode_b;
    int32_t  duty_a;
    int32_t  duty_b;
    int32_t  enc_a;
    int32_t  enc_b;
    uint32_t timeout_stops;
    uint32_t loop_pass;
    uint32_t loop_fail;
    uint32_t period;
    uint32_t pwm_hi_cnt;    /* 诊断：PE9/IN 关断时的 TIM1->CNT */
    uint32_t sysclk;
    int32_t  pos_target_a;
    int32_t  pos_target_b;
    int32_t  pos_error_a;
    int32_t  pos_error_b;
    uint32_t pos_flags;
    int32_t  angle_a_mdeg;
    int32_t  angle_b_mdeg;
    uint32_t path_count;
    uint32_t path_index;
    uint32_t path_step_ms;
    uint32_t path_active;
    /* 旧字段之后追加；锁止与故障仅重启清除。 */
    uint32_t telemetry_fault;
    uint32_t telemetry_enabled;
    uint32_t telemetry_locked;
    uint32_t telemetry_tec;
    uint32_t telemetry_last_rx_period;
    uint32_t wake_state;
    uint32_t wake_count;
    uint32_t sleep_count;
    uint32_t wake_last_ms;
    uint32_t sleep_total_ms;
    uint32_t zero_count;
    uint32_t zero_reject_count;
    uint32_t zero_result;
} can_dbg_t;

_Static_assert(offsetof(can_dbg_t, magic) == 0u, "legacy magic offset");
_Static_assert(offsetof(can_dbg_t, loopback) == 4u, "legacy loopback offset");
_Static_assert(offsetof(can_dbg_t, cmd) == 8u, "legacy cmd offset");
_Static_assert(offsetof(can_dbg_t, rx_count) == 12u, "legacy rx_count offset");
_Static_assert(offsetof(can_dbg_t, last_id) == 16u, "legacy last_id offset");
_Static_assert(offsetof(can_dbg_t, last_dlc) == 20u, "legacy last_dlc offset");
_Static_assert(offsetof(can_dbg_t, last_data_lo) == 24u, "legacy last_data_lo offset");
_Static_assert(offsetof(can_dbg_t, last_data_hi) == 28u, "legacy last_data_hi offset");
_Static_assert(offsetof(can_dbg_t, can_msr) == 32u, "legacy can_msr offset");
_Static_assert(offsetof(can_dbg_t, can_esr) == 36u, "legacy can_esr offset");
_Static_assert(offsetof(can_dbg_t, can_btr) == 40u, "legacy can_btr offset");
_Static_assert(offsetof(can_dbg_t, mode_a) == 44u, "legacy mode_a offset");
_Static_assert(offsetof(can_dbg_t, mode_b) == 48u, "legacy mode_b offset");
_Static_assert(offsetof(can_dbg_t, duty_a) == 52u, "legacy duty_a offset");
_Static_assert(offsetof(can_dbg_t, duty_b) == 56u, "legacy duty_b offset");
_Static_assert(offsetof(can_dbg_t, enc_a) == 60u, "legacy enc_a offset");
_Static_assert(offsetof(can_dbg_t, enc_b) == 64u, "legacy enc_b offset");
_Static_assert(offsetof(can_dbg_t, timeout_stops) == 68u, "legacy timeout_stops offset");
_Static_assert(offsetof(can_dbg_t, loop_pass) == 72u, "legacy loop_pass offset");
_Static_assert(offsetof(can_dbg_t, loop_fail) == 76u, "legacy loop_fail offset");
_Static_assert(offsetof(can_dbg_t, period) == 80u, "legacy period offset");
_Static_assert(offsetof(can_dbg_t, pwm_hi_cnt) == 84u, "legacy pwm_hi_cnt offset");
_Static_assert(offsetof(can_dbg_t, sysclk) == 88u, "legacy sysclk offset");
_Static_assert(offsetof(can_dbg_t, pos_target_a) == 92u, "legacy pos_target_a offset");
_Static_assert(offsetof(can_dbg_t, pos_target_b) == 96u, "legacy pos_target_b offset");
_Static_assert(offsetof(can_dbg_t, pos_error_a) == 100u, "legacy pos_error_a offset");
_Static_assert(offsetof(can_dbg_t, pos_error_b) == 104u, "legacy pos_error_b offset");
_Static_assert(offsetof(can_dbg_t, pos_flags) == 108u, "legacy pos_flags offset");
_Static_assert(offsetof(can_dbg_t, angle_a_mdeg) == 112u, "legacy angle_a_mdeg offset");
_Static_assert(offsetof(can_dbg_t, angle_b_mdeg) == 116u, "legacy angle_b_mdeg offset");
_Static_assert(offsetof(can_dbg_t, path_count) == 120u, "legacy path_count offset");
_Static_assert(offsetof(can_dbg_t, path_index) == 124u, "legacy path_index offset");
_Static_assert(offsetof(can_dbg_t, path_step_ms) == 128u, "legacy path_step_ms offset");
_Static_assert(offsetof(can_dbg_t, path_active) == 132u, "legacy path_active offset");
_Static_assert(offsetof(can_dbg_t, telemetry_fault) == 136u, "append only");
_Static_assert(offsetof(can_dbg_t, wake_state) == 156u, "wake_state offset");
_Static_assert(offsetof(can_dbg_t, wake_count) == 160u, "wake_count offset");
_Static_assert(offsetof(can_dbg_t, sleep_count) == 164u, "sleep_count offset");
_Static_assert(offsetof(can_dbg_t, wake_last_ms) == 168u, "wake_last_ms offset");
_Static_assert(offsetof(can_dbg_t, sleep_total_ms) == 172u, "sleep_total_ms offset");
_Static_assert(offsetof(can_dbg_t, zero_count) == 176u, "legacy debug block size");
_Static_assert(offsetof(can_dbg_t, zero_reject_count) == 180u, "zero_reject_count offset");
_Static_assert(offsetof(can_dbg_t, zero_result) == 184u, "zero_result offset");
_Static_assert(sizeof(can_dbg_t) == 188u, "debug block size");
_Static_assert(sizeof(can_dbg_t) <= 240u, "debug block safety limit");
_Static_assert(sizeof(can_dbg_t) <= POS_PATH_ADDR - 0x2001E000u, "debug block overlaps path");
_Static_assert(POS_PATH_ADDR + POS_PATH_MAX * 8u <= 0x20020000u, "path exceeds DBG RAM");

typedef struct {
    int32_t target_a;
    int32_t target_b;
} pos_path_point_t;

volatile can_dbg_t g_dbg __attribute__((section(".dbg"), used));

static volatile uint32_t g_period;      /* PWM 周期计数（20 个 = 1 ms）    */
static volatile uint16_t g_duty_a;      /* TIM1 CCR1                       */
static volatile uint16_t g_duty_b;      /* 软件 PWM 比较值                 */
static volatile uint8_t  g_mode_a;      /* 0 停 1 正 2 反 3 刹车           */
static volatile uint8_t  g_mode_b;
static volatile uint32_t g_speed_a;     /* 0..1000                         */
static volatile uint32_t g_speed_b;
static volatile uint32_t g_last_cmd;    /* 最后一条命令的周期数            */
static volatile uint32_t g_stop_at;     /* 定时停止的周期数，0 = 不启用    */
static uint32_t g_loopback;
static uint8_t g_debug_jog;
static uint8_t g_debug_position;
static uint8_t g_pos_active_a;
static uint8_t g_pos_active_b;
/* Only the polling loop accesses this mailbox; no interrupt reads/writes it. */
static pos_path_point_t g_atomic_pending;
static uint8_t g_atomic_pending_valid;
static uint8_t g_atomic_mode;
static uint16_t g_enc_b_last;
static int32_t g_enc_b_extended;
static uint32_t g_path_tick;
static uint32_t g_telemetry_first_rx;
static uint32_t g_telemetry_next_pos;
static uint32_t g_telemetry_next_status;
static uint32_t g_telemetry_tx_started;
static uint8_t g_telemetry_seen;
static uint8_t g_telemetry_pending;
static uint8_t g_telemetry_wait_idle;
static uint32_t g_telemetry_idle_started;
static uint32_t g_wake_last_period;
static uint8_t g_wake_seen;
static volatile pos_path_point_t * const g_pos_path =
    (volatile pos_path_point_t *)POS_PATH_ADDR;

/* ------------------------------------------------------------------ 基础 */

static void pin_out(GPIO_TypeDef *p, uint32_t pin)
{
    p->MODER   = (p->MODER   & ~(3u << (pin * 2u))) | (1u << (pin * 2u));
    p->OTYPER &= ~(1u << pin);
    p->OSPEEDR = (p->OSPEEDR & ~(3u << (pin * 2u))) | (3u << (pin * 2u));
    p->PUPDR   = (p->PUPDR   & ~(3u << (pin * 2u)));
}

static void pin_af(GPIO_TypeDef *p, uint32_t pin, uint32_t af)
{
    p->MODER   = (p->MODER   & ~(3u << (pin * 2u))) | (2u << (pin * 2u));
    p->OSPEEDR = (p->OSPEEDR & ~(3u << (pin * 2u))) | (3u << (pin * 2u));
    p->PUPDR   = (p->PUPDR   & ~(3u << (pin * 2u))) | (1u << (pin * 2u));
    if (pin < 8u)
        p->AFR[0] = (p->AFR[0] & ~(0xFu << (pin * 4u))) | (af << (pin * 4u));
    else
        p->AFR[1] = (p->AFR[1] & ~(0xFu << ((pin - 8u) * 4u)))
                  | (af << ((pin - 8u) * 4u));
}

static void pin_pullup(GPIO_TypeDef *p, uint32_t pin)
{
    p->PUPDR = (p->PUPDR & ~(3u << (pin * 2u))) | (1u << (pin * 2u));
}

/* 成功返回 168000000；HSE 起不来返回 0（调用方退回 HSI 16 MHz） */
static uint32_t clock_init(void)
{
    uint32_t guard;

    RCC->CR |= RCC_CR_HSEON;
    guard = 0;
    while ((RCC->CR & RCC_CR_HSERDY) == 0u) {
        if (++guard > 2000000u)
            return 0u;
    }

    RCC->PLLCFGR = (8u << RCC_PLLCFGR_PLLM_Pos)
                 | (336u << RCC_PLLCFGR_PLLN_Pos)
                 | (0u << RCC_PLLCFGR_PLLP_Pos)
                 | (7u << RCC_PLLCFGR_PLLQ_Pos)
                 | RCC_PLLCFGR_PLLSRC_HSE;
    RCC->CR |= RCC_CR_PLLON;
    guard = 0;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0u) {
        if (++guard > 4000000u)
            return 0u;
    }

    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN
               | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2))
              | RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    guard = 0;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
        if (++guard > 4000000u)
            return 0u;
    }
    return 168000000u;
}

/* --------------------------------------------------------------- 电机控制 */

static void motor_apply(void)
{
    uint32_t a_mode = g_mode_a;
    uint32_t b_mode = g_mode_b;
    uint32_t da = 0u, db = 0u;

    if (a_mode == 1u || a_mode == 2u)
        da = (g_speed_a * g_pwm_arr) / 1000u;
    if (b_mode == 1u || b_mode == 2u)
        db = (g_speed_b * g_pwm_arr) / 1000u;

    /* 电机 A：方向 + TIM1_CH1 硬件 PWM */
    switch (a_mode) {
    case 1u:  GPIOB->BSRR = (1u << 0) | (1u << (1 + 16)); break;
    case 2u:  GPIOB->BSRR = (1u << (0 + 16)) | (1u << 1); break;
    case 3u:  GPIOB->BSRR = (1u << 0) | (1u << 1); break;
    default:  GPIOB->BSRR = (1u << (0 + 16)) | (1u << (1 + 16)); break;
    }
    g_duty_a = (uint16_t)da;
    TIM1->CCR1 = da;

    /* 电机 B：方向 + PWMB(PE9) 软件 PWM（主循环生成） */
    switch (b_mode) {
    case 1u:  GPIOG->BSRR = (1u << 0);        GPIOE->BSRR = (1u << (7 + 16)); break;
    case 2u:  GPIOG->BSRR = (1u << (0 + 16)); GPIOE->BSRR = (1u << 7);        break;
    case 3u:  GPIOG->BSRR = (1u << 0);        GPIOE->BSRR = (1u << 7);        break;
    default:  GPIOG->BSRR = (1u << (0 + 16)); GPIOE->BSRR = (1u << (7 + 16)); break;
    }
    g_duty_b = (b_mode == 1u || b_mode == 2u) ? (uint16_t)db : 0u;
    if (g_duty_b == 0u)
        GPIOE->BSRR = (1u << (9 + 16));     /* PWMB 拉低 */

    g_dbg.mode_a = g_mode_a;
    g_dbg.mode_b = g_mode_b;
    g_dbg.duty_a = g_duty_a;
    g_dbg.duty_b = g_duty_b;
}

static void all_stop(void)
{
    g_atomic_pending_valid = 0u;
    g_atomic_mode = 0u;
    g_mode_a = 0u; g_mode_b = 0u;
    g_speed_a = 0u; g_speed_b = 0u;
    g_pos_active_a = 0u; g_pos_active_b = 0u;
    g_dbg.path_active = 0u;
    motor_apply();
}

/* ---------------------------------------------------------------- CAN 部分 */

static void can_gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    pin_af(GPIOB, 8, 9);    /* CAN1_RX */
    pin_af(GPIOB, 9, 9);    /* CAN1_TX */
}

static void can_init(uint32_t loopback)
{
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;

    /* 退出睡眠，进入初始化模式 */
    CAN1->MCR &= ~CAN_MCR_SLEEP;
    while (CAN1->MSR & CAN_MSR_SLAK) { }
    CAN1->MCR |= CAN_MCR_INRQ;
    while ((CAN1->MSR & CAN_MSR_INAK) == 0u) { }

    if (loopback == 0u)
        CAN1->MCR |= CAN_MCR_NART; /* 遥测单次发送，不自动重发 */
    else
        CAN1->MCR &= ~CAN_MCR_NART; /* 保持旧回环行为 */

    /* 500 kbps：168 MHz 时 APB1=42 MHz -> BRP=7, 1+9+2=12 tq
                 16 MHz 时 APB1=16 MHz -> BRP=4, 1+6+1=8  tq */
    if (g_sysclk >= 168000000u)
        CAN1->BTR = (0u << 24) | (1u << 20) | (8u << 16) | (6u << 0);
    else
        CAN1->BTR = (0u << 24) | (0u << 20) | (5u << 16) | (3u << 0);
    if (loopback)
        CAN1->BTR |= CAN_BTR_LBKM;

    /* 过滤器 0：32 位掩码模式，掩码全 0 -> 全部帧进 FIFO0 */
    CAN1->FMR  |= CAN_FMR_FINIT;
    CAN1->FA1R  = 0u;
    CAN1->FS1R  = 1u;
    CAN1->FM1R  = 0u;
    CAN1->FFA1R = 0u;
    CAN1->sFilterRegister[0].FR1 = 0u;
    CAN1->sFilterRegister[0].FR2 = 0u;
    CAN1->FA1R  = 1u;
    CAN1->FMR  &= ~CAN_FMR_FINIT;

    CAN1->MCR &= ~CAN_MCR_INRQ;
    while (CAN1->MSR & CAN_MSR_INAK) { }

    g_dbg.can_btr = CAN1->BTR;
    g_dbg.loopback = loopback;
}

static void can_send(uint32_t id, const uint8_t *d, uint32_t dlc)
{
    uint32_t lo = (uint32_t)d[0] | ((uint32_t)d[1] << 8)
                | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    uint32_t hi = (uint32_t)d[4] | ((uint32_t)d[5] << 8)
                | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);

    while ((CAN1->TSR & CAN_TSR_TME0) == 0u) { }
    CAN1->sTxMailBox[0].TDTR = dlc & 0xFu;
    CAN1->sTxMailBox[0].TDLR = lo;
    CAN1->sTxMailBox[0].TDHR = hi;
    CAN1->sTxMailBox[0].TIR  = (id << 21) | CAN_TI0R_TXRQ;
}

/* 回传只使用邮箱 0；每周期检查一次，不等待 CAN 硬件。 */
#define TELEMETRY_TIMEOUT (1000u * PERIODS_PER_MS)
#define TELEMETRY_TX_TIMEOUT (10u * PERIODS_PER_MS)

static void telemetry_cancel(void)
{
    /* 在清除等待状态或重置计时前保留已经发生的超时。 */
    if ((g_telemetry_pending != 0u &&
         (g_period - g_telemetry_tx_started) > TELEMETRY_TX_TIMEOUT) ||
        (g_telemetry_wait_idle != 0u &&
         (g_period - g_telemetry_idle_started) > TELEMETRY_TX_TIMEOUT)) {
        g_dbg.telemetry_fault |= 4u;
        g_dbg.telemetry_locked = 1u;
        if (g_telemetry_pending == 0u && (CAN1->TSR & CAN_TSR_TME0) == 0u)
            CAN1->TSR = CAN_TSR_ABRQ0;
    }
    if (g_telemetry_pending == 1u) {
        uint32_t esr = CAN1->ESR;
        uint32_t tsr = CAN1->TSR;
        g_dbg.telemetry_tec = (esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;
        if (g_dbg.telemetry_tec >= 96u || (esr & CAN_ESR_BOFF) != 0u ||
            (tsr & CAN_TSR_TERR0) != 0u ||
            (esr & CAN_ESR_LEC) == (3u << CAN_ESR_LEC_Pos)) {
            g_dbg.telemetry_fault |= 4u;
            g_dbg.telemetry_locked = 1u;
        }
        CAN1->TSR = CAN_TSR_ABRQ0;
        g_telemetry_pending = 2u; /* 异步等待中止完成 */
        g_telemetry_tx_started = g_period;
    }
    g_telemetry_wait_idle = 0u;
    g_dbg.telemetry_enabled = 0u;
}

static void telemetry_lock(void)
{
    g_dbg.telemetry_fault |= 4u;
    g_dbg.telemetry_locked = 1u;
    if (g_telemetry_pending == 0u && (CAN1->TSR & CAN_TSR_TME0) == 0u)
        CAN1->TSR = CAN_TSR_ABRQ0;
    telemetry_cancel();
}

static uint8_t telemetry_error(uint32_t esr)
{
    g_dbg.telemetry_tec = (esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;
    return (uint8_t)(g_dbg.telemetry_tec >= 96u || (esr & CAN_ESR_BOFF) != 0u);
}

static void telemetry_valid_rx(uint32_t rir, uint32_t id, uint32_t dlc, const uint8_t *d)
{
    uint8_t valid = 0u;
    if (g_loopback != 0u || (rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) != 0u || dlc > 8u)
        return;
    /* 遥测准入严格校验；不改变旧 handler 对相同帧的处理。 */
    if (id == 0x107u && dlc == 1u && d[0] == 1u)
        valid = 1u;
    else if (id == 0x100u && dlc == 1u && d[0] <= 2u)
        valid = 1u;
    else if ((id == 0x101u || id == 0x102u) && (dlc == 3u || dlc == 5u) &&
             d[0] <= 3u && ((uint32_t)d[1] | ((uint32_t)d[2] << 8)) <= 1000u)
        valid = 1u;
    else if ((id == 0x103u || id == 0x104u) && dlc == 4u)
        valid = 1u;
    if (valid == 0u)
        return;
    if (g_telemetry_seen == 0u ||
        (g_period - g_dbg.telemetry_last_rx_period) > TELEMETRY_TIMEOUT) {
        telemetry_cancel();
        g_telemetry_first_rx = g_period;
        g_telemetry_seen = 1u;
    }
    g_dbg.telemetry_last_rx_period = g_period;
}

static void telemetry_submit(uint32_t id, uint32_t lo, uint32_t hi)
{
    uint32_t esr = CAN1->ESR;
    if (telemetry_error(esr) != 0u) { telemetry_lock(); return; }
    if ((CAN1->TSR & CAN_TSR_TME0) == 0u) {
        if (g_telemetry_wait_idle == 0u) {
            g_telemetry_wait_idle = 1u;
            g_telemetry_idle_started = g_period;
        }
        return;
    }
    g_telemetry_wait_idle = 0u;
    CAN1->TSR = CAN_TSR_RQCP0;
    CAN1->ESR = CAN_ESR_LEC; /* 区分本次新发生的 ACK 错误 */
    CAN1->sTxMailBox[0].TDTR = 8u;
    CAN1->sTxMailBox[0].TDLR = lo;
    CAN1->sTxMailBox[0].TDHR = hi;
    g_telemetry_pending = 1u;
    g_telemetry_tx_started = g_period;
    CAN1->sTxMailBox[0].TIR = (id << 21) | CAN_TI0R_TXRQ;
    if (telemetry_error(CAN1->ESR) != 0u) telemetry_lock();
}

static void telemetry_poll(void)
{
    uint32_t esr, tsr;
    if (g_loopback != 0u || g_dbg.telemetry_locked != 0u) {
        telemetry_cancel();
        return;
    }
    esr = CAN1->ESR;
    tsr = CAN1->TSR;
    if (telemetry_error(esr) != 0u ||
        (g_telemetry_pending != 0u &&
         (((tsr & CAN_TSR_TERR0) != 0u) ||
          ((esr & CAN_ESR_LEC) == (3u << CAN_ESR_LEC_Pos)) ||
          ((g_period - g_telemetry_tx_started) > TELEMETRY_TX_TIMEOUT))) ||
        (g_telemetry_wait_idle != 0u &&
         (g_period - g_telemetry_idle_started) > TELEMETRY_TX_TIMEOUT)) {
        telemetry_lock();
        return;
    }
    if (g_telemetry_wait_idle != 0u && (tsr & CAN_TSR_TME0) != 0u)
        g_telemetry_wait_idle = 0u;
    if (g_telemetry_pending != 0u && (tsr & CAN_TSR_RQCP0) != 0u) {
        CAN1->TSR = CAN_TSR_RQCP0;
        g_telemetry_pending = 0u;
    }
    if (g_telemetry_seen == 0u ||
        (g_period - g_dbg.telemetry_last_rx_period) > TELEMETRY_TIMEOUT) {
        telemetry_cancel();
        g_telemetry_seen = 0u;
        return;
    }
    if (g_dbg.telemetry_enabled == 0u) {
        if ((g_period - g_telemetry_first_rx) < TELEMETRY_TIMEOUT) return;
        g_dbg.telemetry_enabled = 1u;
        g_telemetry_next_pos = g_period;
        g_telemetry_next_status = g_period;
    }
    if (g_telemetry_pending != 0u) return;
    if ((int32_t)(g_period - g_telemetry_next_pos) >= 0) {
        g_telemetry_next_pos = g_period + 50u * PERIODS_PER_MS;
        telemetry_submit(0x201u, (uint32_t)g_dbg.enc_a, (uint32_t)g_dbg.enc_b);
    } else if ((int32_t)(g_period - g_telemetry_next_status) >= 0) {
        uint32_t fault = (g_dbg.telemetry_fault & 7u) | 8u;
        uint32_t lo = (uint32_t)g_mode_a | ((uint32_t)g_mode_b << 8)
                    | (fault << 16) | (1u << 24);
        uint32_t hi = (uint32_t)g_duty_a | ((uint32_t)g_duty_b << 16);
        g_telemetry_next_status = g_period + 500u * PERIODS_PER_MS;
        telemetry_submit(0x202u, lo, hi);
    }
}

static void motor_command(uint8_t which, uint8_t mode, uint32_t speed, uint32_t ms)
{
    if (mode > 3u)
        mode = 0u;
    if (speed > 1000u)
        speed = 1000u;

    if (which == 0u) {
        g_pos_active_a = 0u;
        g_mode_a = mode; g_speed_a = speed;
    } else {
        g_pos_active_b = 0u;
        g_mode_b = mode; g_speed_b = speed;
    }

    g_last_cmd = g_period;
    g_stop_at  = (ms != 0u) ? (g_period + ms * PERIODS_PER_MS) : 0u;
    motor_apply();
}

static int32_t clamp_target(int32_t target)
{
    if (target > POS_LIMIT_COUNTS) return POS_LIMIT_COUNTS;
    if (target < -POS_LIMIT_COUNTS) return -POS_LIMIT_COUNTS;
    return target;
}

static int32_t read_i32_le(const uint8_t *d)
{
    uint32_t value = (uint32_t)d[0] | ((uint32_t)d[1] << 8)
                   | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    return (int32_t)value;
}

static void position_axis(uint8_t axis_a, int32_t current, int32_t target)
{
    int32_t error = target - current;
    uint32_t magnitude = (error >= 0) ? (uint32_t)error : (uint32_t)(-error);
    uint32_t duty;
    uint8_t mode;

    if (axis_a != 0u)
        g_dbg.pos_error_a = error;
    else
        g_dbg.pos_error_b = error;

    if (magnitude <= POS_DEADBAND || current > POS_LIMIT_COUNTS + 40 ||
        current < -POS_LIMIT_COUNTS - 40) {
        mode = 0u;
        duty = 0u;
    } else {
        duty = POS_MIN_DUTY + magnitude / 4u;
        if (duty > POS_MAX_DUTY)
            duty = POS_MAX_DUTY;
        if (axis_a != 0u)
            mode = (error > 0) ? 2u : 1u; /* A positive encoder is motor reverse */
        else
            mode = (error > 0) ? 1u : 2u;
    }

    if (axis_a != 0u) {
        g_mode_a = mode;
        g_speed_a = duty;
    } else {
        g_mode_b = mode;
        g_speed_b = duty;
    }
}

static void position_control(void)
{
    int32_t current_a = (int32_t)TIM2->CNT;
    uint8_t active = 0u;

    /* One 1 ms position boundary: publish BOTH before either axis is read. */
    if (g_atomic_pending_valid != 0u) {
        g_dbg.pos_target_a = g_atomic_pending.target_a;
        g_dbg.pos_target_b = g_atomic_pending.target_b;
        g_pos_active_a = 1u;
        g_pos_active_b = 1u;
        g_atomic_pending_valid = 0u;
    }

    if (g_dbg.path_active != 0u && g_dbg.path_count > 0u) {
        uint32_t interval = g_dbg.path_step_ms;
        if (interval < 10u) interval = 10u;
        if (interval > 1000u) interval = 1000u;
        if (++g_path_tick >= interval) {
            g_path_tick = 0u;
            if (g_dbg.path_index + 1u < g_dbg.path_count) {
                g_dbg.path_index++;
                g_dbg.pos_target_a = clamp_target(g_pos_path[g_dbg.path_index].target_a);
                g_dbg.pos_target_b = clamp_target(g_pos_path[g_dbg.path_index].target_b);
            } else {
                g_dbg.path_active = 0u;
            }
        }
    }

    if (g_pos_active_a != 0u) {
        position_axis(1u, current_a, g_dbg.pos_target_a);
        active = 1u;
    }
    if (g_pos_active_b != 0u) {
        position_axis(0u, g_enc_b_extended, g_dbg.pos_target_b);
        active = 1u;
    }

    g_dbg.pos_flags = (uint32_t)g_pos_active_a
                    | ((uint32_t)g_pos_active_b << 1)
                    | ((uint32_t)g_debug_position << 2)
                    | ((uint32_t)g_debug_jog << 3);
    if (active != 0u)
        motor_apply();
}

static void debug_jog_command(void)
{
    uint32_t cmd = g_dbg.cmd;

    if ((cmd & 0xFFFFFF00u) != 0x4A4F4700u)
        return;
    g_dbg.cmd = 0u;

    if (cmd == JOG_LOCK_CMD) {
        g_debug_jog = 1u;
        all_stop();
        g_stop_at = 0u;
    } else if (cmd == JOG_UNLOCK_CMD) {
        all_stop();
        g_stop_at = 0u;
        g_debug_jog = 0u;
    } else if (g_debug_jog != 0u) {
        switch (cmd) {
        case JOG_A_FWD_CMD: motor_command(0u, 1u, JOG_SPEED, JOG_TIME_MS); break;
        case JOG_A_REV_CMD: motor_command(0u, 2u, JOG_SPEED, JOG_TIME_MS); break;
        case JOG_B_FWD_CMD: motor_command(1u, 1u, JOG_SPEED, JOG_TIME_MS); break;
        case JOG_B_REV_CMD: motor_command(1u, 2u, JOG_SPEED, JOG_TIME_MS); break;
        case JOG_STOP_CMD:  all_stop(); g_stop_at = 0u; break;
        default: break;
        }
    }
}

static void debug_position_command(void)
{
    uint32_t cmd = g_dbg.cmd;

    if (cmd == POS_PATH_START) {
        all_stop();
        g_debug_jog = 0u;
        g_debug_position = 1u;
        GPIOC->BSRR = (1u << 5);
        if (g_dbg.path_count > POS_PATH_MAX)
            g_dbg.path_count = POS_PATH_MAX;
        if (g_dbg.path_step_ms < 10u) g_dbg.path_step_ms = 10u;
        if (g_dbg.path_step_ms > 1000u) g_dbg.path_step_ms = 1000u;
        g_dbg.path_index = 0u;
        g_path_tick = 0u;
        if (g_dbg.path_count > 0u) {
            g_dbg.pos_target_a = clamp_target(g_pos_path[0].target_a);
            g_dbg.pos_target_b = clamp_target(g_pos_path[0].target_b);
            g_pos_active_a = 1u;
            g_pos_active_b = 1u;
            g_dbg.path_active = 1u;
        }
        g_last_cmd = g_period;
        g_stop_at = 0u;
        g_dbg.cmd = 0u;
    } else if (cmd == POS_PATH_STOP) {
        all_stop();
        g_stop_at = 0u;
        g_dbg.cmd = 0u;
    } else if (cmd == POS_DEBUG_ENTER) {
        all_stop();
        g_debug_jog = 0u;
        g_debug_position = 1u;
        GPIOC->BSRR = (1u << 5); /* 调试器直控时没有 CAN 帧来使能 STBY */
        g_dbg.pos_target_a = clamp_target(g_dbg.pos_target_a);
        g_dbg.pos_target_b = clamp_target(g_dbg.pos_target_b);
        g_pos_active_a = 1u;
        g_pos_active_b = 1u;
        g_last_cmd = g_period;
        g_stop_at = 0u;
        g_dbg.cmd = 0u;
    } else if (cmd == POS_DEBUG_STOP) {
        all_stop();
        g_stop_at = 0u;
        g_dbg.cmd = 0u;
    } else if (cmd == POS_DEBUG_EXIT) {
        all_stop();
        g_stop_at = 0u;
        g_debug_position = 0u;
        if (g_dbg.rx_count == 0u)
            GPIOC->BSRR = (1u << (5 + 16));
        g_dbg.cmd = 0u;
    }
}

static void handle_frame(uint32_t id, const uint8_t *d, uint32_t dlc)
{
    uint32_t speed, ms;

    g_dbg.last_id = id;
    g_dbg.last_dlc = dlc;
    g_dbg.last_data_lo = (uint32_t)d[0] | ((uint32_t)d[1] << 8)
                       | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    g_dbg.last_data_hi = (uint32_t)d[4] | ((uint32_t)d[5] << 8)
                       | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);

    if (id == 0x101u && dlc >= 3u) {
        speed = (uint32_t)d[1] | ((uint32_t)d[2] << 8);
        ms = (dlc >= 5u) ? ((uint32_t)d[3] | ((uint32_t)d[4] << 8)) : 0u;
        motor_command(0u, d[0], speed, ms);
    } else if (id == 0x102u && dlc >= 3u) {
        speed = (uint32_t)d[1] | ((uint32_t)d[2] << 8);
        ms = (dlc >= 5u) ? ((uint32_t)d[3] | ((uint32_t)d[4] << 8)) : 0u;
        motor_command(1u, d[0], speed, ms);
    } else if (id == 0x103u && dlc >= 4u) {
        g_dbg.pos_target_a = clamp_target(read_i32_le(d));
        g_pos_active_a = 1u;
        g_last_cmd = g_period;
        g_stop_at = 0u;
    } else if (id == 0x104u && dlc >= 4u) {
        g_dbg.pos_target_b = clamp_target(read_i32_le(d));
        g_pos_active_b = 1u;
        g_last_cmd = g_period;
        g_stop_at = 0u;
    } else if (id == 0x100u && dlc >= 1u) {
        if (d[0] == 0x01u) {
            g_mode_a = 3u; g_mode_b = 3u;
            g_speed_a = 0u; g_speed_b = 0u;
            motor_apply();
        } else {
            all_stop();
        }
    }
}

/* Preserve the legacy handler; arbitrate the new mailbox before calling it. */
static void atomic_handle_frame(uint32_t rir, uint32_t id, const uint8_t *d, uint32_t dlc)
{
    if (id == 0x105u) {
        int32_t a, b;
        if ((rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) != 0u || dlc != 8u)
            return;
        a = read_i32_le(d);
        b = read_i32_le(d + 4);
        if (a < -POS_LIMIT_COUNTS || a > POS_LIMIT_COUNTS ||
            b < -POS_LIMIT_COUNTS || b > POS_LIMIT_COUNTS)
            return;
        /* Legacy single-axis frames have no queue: discard their active flags.
         * Already active atomic targets remain in force until this boundary. */
        if (g_atomic_mode == 0u) {
            g_pos_active_a = 0u;
            g_pos_active_b = 0u;
        }
        g_dbg.path_active = 0u;
        g_atomic_pending.target_a = a;
        g_atomic_pending.target_b = b;
        g_atomic_pending_valid = 1u; /* latest pair replaces any older pair */
        g_atomic_mode = 1u;          /* includes pending, before first commit */
        g_last_cmd = g_period;
        g_stop_at = 0u;
        g_dbg.last_id = id;
        g_dbg.last_dlc = dlc;
        g_dbg.last_data_lo = (uint32_t)a;
        g_dbg.last_data_hi = (uint32_t)b;
        return;
    }
    if (g_atomic_mode != 0u && (id == 0x103u || id == 0x104u))
        return; /* ignored frames do NOT feed the motion watchdog */
    if (g_atomic_mode != 0u &&
        (((id == 0x101u || id == 0x102u) && dlc >= 3u) ||
         (id == 0x100u && dlc >= 1u)))
        all_stop(); /* revoke both axes and queued pair before legacy action */
    handle_frame(id, d, dlc);
}

/* Gate sits outside the original command handler and watchdog. */
static void wake_sleep(void)
{
    if (g_dbg.wake_state != 0u) {
        g_dbg.wake_state = 0u;
        g_dbg.sleep_count++;
        all_stop();
        g_stop_at = 0u;
        g_debug_jog = 0u;
        g_debug_position = 0u;
        g_telemetry_seen = 0u;
        telemetry_cancel();
    }
    TIM1->CCR1 = 0u;
    GPIOE->BSRR = (1u << (9 + 16));
    GPIOC->BSRR = (1u << (5 + 16));
}

static void wake_tick(void)
{
    if (g_wake_seen != 0u)
        g_dbg.wake_last_ms = (g_period - g_wake_last_period) / PERIODS_PER_MS;
    if (g_dbg.wake_state != 0u &&
        (g_loopback != 0u || (g_period - g_wake_last_period) > 200u * PERIODS_PER_MS))
        wake_sleep();
    if (g_dbg.wake_state == 0u && (g_period % PERIODS_PER_MS) == 0u)
        g_dbg.sleep_total_ms++;
}

static void can_poll(void)
{
    uint32_t rir, rdl, rdh, dlc, id;
    uint8_t d[8];

    if ((CAN1->RF0R & CAN_RF0R_FMP0) == 0u)
        return;

    rir = CAN1->sFIFOMailBox[0].RIR;
    dlc = CAN1->sFIFOMailBox[0].RDTR & 0xFu;
    rdl = CAN1->sFIFOMailBox[0].RDLR;
    rdh = CAN1->sFIFOMailBox[0].RDHR;
    CAN1->RF0R = CAN_RF0R_RFOM0;

    id = (rir >> 21) & 0x7FFu;
    d[0] = (uint8_t)(rdl);       d[1] = (uint8_t)(rdl >> 8);
    d[2] = (uint8_t)(rdl >> 16); d[3] = (uint8_t)(rdl >> 24);
    d[4] = (uint8_t)(rdh);       d[5] = (uint8_t)(rdh >> 8);
    d[6] = (uint8_t)(rdh >> 16); d[7] = (uint8_t)(rdh >> 24);

    /* 0x106 never enters the wake, telemetry or motion-command paths. */
    if (id == 0x106u) {
        if ((rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) != 0u ||
            dlc != 1u || d[0] != 1u)
            return;
        if (g_dbg.wake_state != 0u || g_loopback != 0u ||
            (GPIOC->ODR & (1u << 5)) != 0u || TIM1->CCR1 != 0u ||
            g_mode_a != 0u || g_mode_b != 0u ||
            g_dbg.mode_a != 0u || g_dbg.mode_b != 0u ||
            g_duty_a != 0u || g_duty_b != 0u ||
            g_dbg.duty_a != 0 || g_dbg.duty_b != 0 ||
            (g_dbg.pos_flags & 3u) != 0u ||
            g_pos_active_a != 0u || g_pos_active_b != 0u ||
            g_atomic_pending_valid != 0u || g_debug_jog != 0u ||
            g_debug_position != 0u || g_dbg.path_active != 0u) {
            g_dbg.telemetry_fault |= 2u;
            g_dbg.zero_reject_count++;
            g_dbg.zero_result = 2u;
            return;
        }
        /* Reset both hardware counters and B's extension in this poll cycle. */
        TIM2->CNT = 0u;
        TIM4->CNT = 0u;
        g_enc_b_last = 0u;
        g_enc_b_extended = 0;
        g_dbg.enc_a = 0;
        g_dbg.enc_b = 0;
        g_dbg.angle_a_mdeg = 0;
        g_dbg.angle_b_mdeg = 0;
        g_dbg.pos_target_a = 0;
        g_dbg.pos_target_b = 0;
        g_dbg.pos_error_a = 0;
        g_dbg.pos_error_b = 0;
        g_pos_active_a = 0u;
        g_pos_active_b = 0u;
        g_dbg.pos_flags = 0u;
        g_atomic_pending.target_a = 0;
        g_atomic_pending.target_b = 0;
        g_atomic_pending_valid = 0u;
        g_atomic_mode = 0u;
        g_dbg.path_count = 0u;
        g_dbg.path_index = 0u;
        g_dbg.path_step_ms = 0u;
        g_dbg.path_active = 0u;
        g_path_tick = 0u;
        g_dbg.zero_count++;
        g_dbg.zero_result = 1u;
        return;
    }

    g_dbg.rx_count++;
    g_dbg.can_msr = CAN1->MSR;
    g_dbg.can_esr = CAN1->ESR;

    if (g_loopback == 0u && (rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) == 0u &&
        id == 0x107u && dlc == 1u && d[0] == 1u) {
        g_wake_last_period = g_period;
        g_wake_seen = 1u;
        g_dbg.wake_last_ms = 0u;
        if (g_dbg.wake_state == 0u) {
            g_dbg.wake_state = 1u;
            g_dbg.wake_count++;
            g_telemetry_seen = 0u;
        }
        telemetry_valid_rx(rir, id, dlc, d);
        return;
    }
    if (g_dbg.wake_state == 0u || g_loopback != 0u ||
        g_debug_jog != 0u || g_debug_position != 0u)
        return;
    telemetry_valid_rx(rir, id, dlc, d);
    atomic_handle_frame(rir, id, d, dlc);
}

/* ---------------------------------------------------------------- 定时器 */

static void tim1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    TIM1->CR1   = 0u;
    TIM1->PSC   = 0u;
    TIM1->ARR   = g_pwm_arr;
    TIM1->CCMR1 = (6u << 4) | (1u << 3);   /* CH1: PWM1 + 预装载 */
    TIM1->CCER  = (1u << 0);               /* CC1E */
    TIM1->CCR1  = 0u;
    TIM1->BDTR  = (1u << 15) | (1u << 11) | (1u << 10);
    TIM1->EGR   = 1u;
    TIM1->SR    = 0u;
    TIM1->DIER  = 0u;                      /* 不用中断 */
    TIM1->CR1   = (1u << 7) | (1u << 0);   /* ARPE + CEN */
}

static void encoder_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM4EN;

    TIM2->CR1 = 0u; TIM2->PSC = 0u; TIM2->ARR = 0xFFFFFFFFu;
    TIM2->CCMR1 = (1u << 0) | (3u << 4) | (1u << 8) | (3u << 12);
    TIM2->CCER = (1u << 0) | (1u << 4);
    TIM2->SMCR = 3u; TIM2->CNT = 0u; TIM2->CR1 = 1u;

    TIM4->CR1 = 0u; TIM4->PSC = 0u; TIM4->ARR = 0xFFFFu;
    TIM4->CCMR1 = (1u << 0) | (3u << 4) | (1u << 8) | (3u << 12);
    TIM4->CCER = (1u << 0) | (1u << 4);
    TIM4->SMCR = 3u; TIM4->CNT = 0u; TIM4->CR1 = 1u;
}

/* ------------------------------------------------------------------ 主程序 */

int main(void)
{
    volatile uint32_t *clr = (volatile uint32_t *)&g_dbg;
    uint32_t i;
    uint32_t next_test;

    for (i = 0u; i < (sizeof(g_dbg) / 4u); ++i)
        clr[i] = 0u;

#ifdef RUN_FROM_RAM
    SCB->VTOR = 0x20000000u;
#else
    SCB->VTOR = 0x08000000u;
#endif
    __enable_irq();
    __set_BASEPRI(0u);
    __set_FAULTMASK(0u);

    g_sysclk = clock_init();
    if (g_sysclk == 0u) {                   /* HSE 失败 -> HSI 16 MHz */
        g_sysclk = 16000000u;
        g_pwm_arr = PWM_ARR_HSI;
    } else {
        g_pwm_arr = PWM_ARR_HSE;
    }
    g_dbg.sysclk = g_sysclk;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN
                  | RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN
                  | RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOGEN;

    pin_out(GPIOC, 5);                      /* STBY */
    pin_out(GPIOB, 0);                      /* AIN1 */
    pin_out(GPIOB, 1);                      /* AIN2 */
    pin_out(GPIOG, 0);                      /* BIN1 */
    pin_out(GPIOE, 7);                      /* BIN2 */
    pin_out(GPIOE, 9);                      /* PWMB 软件 PWM 输出 */
    pin_af(GPIOA, 8, 1);                    /* PWMA = TIM1_CH1 */

    pin_af(GPIOA, 0, 1);  pin_pullup(GPIOA, 0);
    pin_af(GPIOA, 1, 1);  pin_pullup(GPIOA, 1);
    pin_af(GPIOD, 12, 2); pin_pullup(GPIOD, 12);
    pin_af(GPIOD, 13, 2); pin_pullup(GPIOD, 13);

    GPIOC->BSRR = (1u << (5 + 16));         /* 先保持待机 */
    g_mode_a = 0u; g_mode_b = 0u;
    motor_apply();

    tim1_init();
    encoder_init();
    can_gpio_init();

    /* 启动前由调试器写入的魔数决定是否进入回环自测 */
    if (*(volatile uint32_t *)BOOT_MAGIC_ADDR == BOOT_MAGIC) {
        g_loopback = 1u;
        g_dbg.loopback = 1u;
    }
    can_init(g_loopback);

    g_dbg.magic = MAGIC_INIT;
    g_last_cmd = g_period;
    next_test = g_period;

    for (;;) {
        /* 等一个新的 PWM 周期 */
        while ((TIM1->SR & TIM_SR_UIF) == 0u) { }
        TIM1->SR = (uint16_t)~TIM_SR_UIF;
        g_period++;
        g_dbg.loop_pass++;
        g_dbg.loop_fail = TIM1->CNT;

        wake_tick();

        /* 调试器可随时切换成回环自测 */
        if (g_dbg.cmd == 0xA5A5A5A5u) {
            g_dbg.cmd = 0u;
            wake_sleep();
            telemetry_cancel();
            can_init(1u);
            g_telemetry_pending = 0u;
            g_loopback = 1u;
            g_dbg.loopback = 1u;
            next_test = g_period;
        }

        if (g_dbg.wake_state != 0u && g_loopback == 0u) {
            debug_jog_command();
            debug_position_command();
        } else {
            g_dbg.cmd = 0u;
        }

        /* 电机 B：PWMB(PE9) 软件 PWM，20 kHz */
        if (g_duty_b == 0u) {
            GPIOE->BSRR = (1u << (9 + 16));
        } else {
            GPIOE->BSRR = (1u << 9);
            while (TIM1->CNT < g_duty_b) { }
            g_dbg.pwm_hi_cnt = TIM1->CNT;       /* 诊断：拉低时的 CNT */
            GPIOE->BSRR = (1u << (9 + 16));
        }

        /* 每个周期轮询一次 CAN（20 kHz，对 500 kbps 足够） */
        can_poll();

        /* 回环自测：每 500 ms 重发测试帧 */
        if (g_dbg.wake_state != 0u && g_loopback != 0u && (int32_t)(g_period - next_test) >= 0) {
            uint8_t d[8] = {0};
            next_test = g_period + 500u * PERIODS_PER_MS;

            d[0] = 1u; d[1] = 0x2Cu; d[2] = 0x01u;   /* A 正转 300 */
            can_send(0x101u, d, 5u);
            d[0] = 2u; d[1] = 0xC8u; d[2] = 0x00u;   /* B 反转 200 */
            can_send(0x102u, d, 5u);
        }

        /* 定时停止 / 超时停机 */
        if (g_debug_position != 0u)
            g_last_cmd = g_period;

        if (g_mode_a != 0u || g_mode_b != 0u ||
            g_pos_active_a != 0u || g_pos_active_b != 0u) {
            if (g_stop_at != 0u &&
                (int32_t)(g_period - g_stop_at) >= 0) {
                all_stop();
                g_stop_at = 0u;
            } else if ((g_period - g_last_cmd) > CMD_TIMEOUT_MS * PERIODS_PER_MS) {
                all_stop();
                g_dbg.timeout_stops++;
                g_dbg.telemetry_fault |= 1u;
            }
        }

        /* 有效唤醒心跳保持期间才允许使能驱动 */
        if (g_dbg.wake_state != 0u && g_dbg.rx_count != 0u)
            GPIOC->BSRR = (1u << 5);

        g_dbg.enc_a = (int32_t)TIM2->CNT;
        {
            uint16_t enc_b_now = (uint16_t)TIM4->CNT;
            g_enc_b_extended += (int16_t)(enc_b_now - g_enc_b_last);
            g_enc_b_last = enc_b_now;
            g_dbg.enc_b = g_enc_b_extended;
        }
        g_dbg.angle_a_mdeg = (int32_t)(((int64_t)g_dbg.enc_a * 360000) / ENC_COUNTS_REV);
        g_dbg.angle_b_mdeg = (int32_t)(((int64_t)g_dbg.enc_b * 360000) / ENC_COUNTS_REV);
        g_dbg.pos_flags = (uint32_t)g_pos_active_a
                        | ((uint32_t)g_pos_active_b << 1)
                        | ((uint32_t)g_debug_position << 2)
                        | ((uint32_t)g_debug_jog << 3);
        g_dbg.period = g_period;

        if (g_dbg.wake_state != 0u && (g_period % PERIODS_PER_MS) == 0u)
            position_control();

        telemetry_poll(); /* 使用本控制周期的两轴采样 */
    }
}
