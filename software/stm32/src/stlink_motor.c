/* STM32F407 dual-motor controller for the local ST-Link arm panel. */
#include "stm32f4xx.h"
#include <stddef.h>
#include <stdint.h>
#include "arm_can_protocol.h"

#define ARM_MAGIC 0x41524D31u
#define PWM_TICKS_PER_MS 20u
#define PATH_CAPACITY ARM_CAPACITY
#define POSITION_LIMIT ARM_LIMIT
#define MAX_STEP ARM_MAX_STEP
#define DEADBAND 25
#ifdef ARM_USE_CAN
#define LEASE_MS 750u
#else
#define LEASE_MS 2500u
#endif
#define TRACKING_LIMIT 85
#define SETTLE_TIMEOUT_MS 1800u

enum { CMD_START = 1, CMD_STOP = 2 };
enum { IDLE, RUNNING, SETTLING, REACHED, INVALID_PATH, LINK_LOST, TRACKING_ERROR, SETTLE_TIMEOUT };

typedef struct {
    uint32_t magic, session, heartbeat, command;
    uint32_t state, count, step_ms, index;
    int32_t encoder_a, encoder_b, target_a, target_b;
    uint32_t duty_a, duty_b, sysclk;
} arm_debug_t;

typedef struct {
    int32_t a, b;
} point_t;

volatile arm_debug_t arm __attribute__((section(".dbg"), used));
static volatile point_t *const path = (volatile point_t *)0x2001E100u;
_Static_assert(offsetof(arm_debug_t, encoder_a) == 0x20, "encoder offset");
_Static_assert(sizeof(arm_debug_t) == 60, "debug interface size");
_Static_assert(0x100u + PATH_CAPACITY * sizeof(point_t) <= 0x1800u, "path/stack overlap");

static uint32_t g_pwm_arr;
static uint32_t elapsed_ms;
static uint32_t heartbeat_value, heartbeat_ms;
static uint32_t segment_ms, settle_ms, stable_ms;
static uint16_t last_b;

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

static void set_motor(uint8_t primary, int32_t error)
{
    uint32_t magnitude = error < 0 ? (uint32_t)-error : (uint32_t)error;
    uint32_t duty = magnitude <= DEADBAND ? 0u : 180u + magnitude / 4u;
    if (duty > 250u)
        duty = 250u;
    duty = duty * (g_pwm_arr + 1u) / 1000u;

    if (primary) {
        uint32_t pins = duty == 0u ? 0u : (error > 0 ? 2u : 1u);
        GPIOB->BSRR = pins | ((3u ^ pins) << 16);
        TIM1->CCR1 = duty;
        arm.duty_a = duty;
    } else {
        GPIOG->BSRR = duty != 0u && error > 0 ? (1u << 0) : (1u << 16);
        GPIOE->BSRR = duty != 0u && error < 0 ? (1u << 7) : (1u << 23);
        arm.duty_b = duty;
    }
}

static void stop(uint32_t state)
{
    GPIOC->BSRR = (1u << 21);
    GPIOE->BSRR = (1u << 25);
    set_motor(1u, 0);
    set_motor(0u, 0);
    arm.state = state;
}

static uint8_t in_range(int32_t value, int32_t limit)
{
    return value >= -limit && value <= limit;
}

static uint8_t path_is_valid(void)
{
    if (arm.count < 2u || arm.count > PATH_CAPACITY ||
        arm.step_ms < 20u || arm.step_ms > 100u)
        return 0u;

    point_t previous = {arm.encoder_a, arm.encoder_b};
    if (!in_range(previous.a, POSITION_LIMIT) || !in_range(previous.b, POSITION_LIMIT))
        return 0u;
    for (uint32_t i = 0; i < arm.count; ++i) {
        point_t target = path[i];
        if (!in_range(target.a, POSITION_LIMIT) || !in_range(target.b, POSITION_LIMIT) ||
            !in_range(target.a - previous.a, MAX_STEP) ||
            !in_range(target.b - previous.b, MAX_STEP))
            return 0u;
        previous = target;
    }
    return 1u;
}

static void control_tick(void)
{
    ++elapsed_ms;
    uint32_t heartbeat = arm.heartbeat;
    if (heartbeat != heartbeat_value) {
        heartbeat_value = heartbeat;
        heartbeat_ms = elapsed_ms;
    }
    uint8_t link_alive = heartbeat != 0u && elapsed_ms - heartbeat_ms < LEASE_MS;
    uint32_t command = arm.command;
    if (command == CMD_STOP) {
        stop(IDLE);
        arm.command = 0u;
        return;
    }
    if (command == CMD_START) {
        stop(IDLE);
        arm.index = 0u;
        segment_ms = settle_ms = stable_ms = 0u;
        if (!link_alive)
            stop(LINK_LOST);
        else if (!path_is_valid())
            stop(INVALID_PATH);
        else
            arm.state = RUNNING;
        arm.command = 0u;
    }
    if (arm.state != RUNNING && arm.state != SETTLING)
        return;
    if (!link_alive) {
        stop(LINK_LOST);
        return;
    }
    if (!in_range(arm.encoder_a, POSITION_LIMIT + 25) ||
        !in_range(arm.encoder_b, POSITION_LIMIT + 25)) {
        stop(TRACKING_ERROR);
        return;
    }

    if (arm.state == RUNNING && segment_ms >= arm.step_ms) {
        segment_ms = 0u;
        if (++arm.index + 1u >= arm.count)
            arm.state = SETTLING;
    }
    point_t target = path[arm.index];
    if (arm.state == RUNNING) {
        point_t next = path[arm.index + 1u];
        target.a += (next.a - target.a) * (int32_t)segment_ms / (int32_t)arm.step_ms;
        target.b += (next.b - target.b) * (int32_t)segment_ms / (int32_t)arm.step_ms;
        ++segment_ms;
    }
    arm.target_a = target.a;
    arm.target_b = target.b;
    int32_t error_a = target.a - arm.encoder_a;
    int32_t error_b = target.b - arm.encoder_b;
    if (!in_range(error_a, TRACKING_LIMIT) || !in_range(error_b, TRACKING_LIMIT)) {
        stop(TRACKING_ERROR);
        return;
    }
    if (arm.state == SETTLING) {
        if (in_range(error_a, DEADBAND) && in_range(error_b, DEADBAND))
            ++stable_ms;
        else
            stable_ms = 0u;
        if (stable_ms >= 100u) {
            stop(REACHED);
            return;
        }
        if (++settle_ms >= SETTLE_TIMEOUT_MS) {
            stop(SETTLE_TIMEOUT);
            return;
        }
    }
    set_motor(1u, error_a);
    set_motor(0u, error_b);
    if (arm.duty_a || arm.duty_b)
        GPIOC->BSRR = (1u << 5);
    else
        GPIOC->BSRR = (1u << 21);
}

#ifdef ARM_USE_CAN
#include "arm_can_transport.inc"
#endif

int main(void)
{
    volatile uint32_t *words = (volatile uint32_t *)&arm;
    for (uint32_t i = 0; i < sizeof(arm) / sizeof(*words); ++i)
        words[i] = 0u;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN |
                    RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOGEN;
    GPIOC->BSRR = (1u << 21);
    pin_out(GPIOC, 5);
    pin_out(GPIOB, 0); pin_out(GPIOB, 1);
    pin_out(GPIOG, 0); pin_out(GPIOE, 7); pin_out(GPIOE, 9);
    pin_af(GPIOA, 8, 1);
    pin_af(GPIOA, 0, 1); pin_pullup(GPIOA, 0);
    pin_af(GPIOA, 1, 1); pin_pullup(GPIOA, 1);
    pin_af(GPIOD, 12, 2); pin_pullup(GPIOD, 12);
    pin_af(GPIOD, 13, 2); pin_pullup(GPIOD, 13);

    arm.sysclk = clock_init();
    if (arm.sysclk == 0u)
        arm.sysclk = 16000000u;
    g_pwm_arr = arm.sysclk / 20000u - 1u;
    tim1_init();
    encoder_init();
    stop(IDLE);
#ifdef ARM_USE_CAN
    arm_can_init();
    arm.magic = 0x41434E31u; /* ACN1 */
#else
    arm.magic = ARM_MAGIC;
#endif

    uint32_t pwm_period = 0u;
    for (;;) {
        while ((TIM1->SR & TIM_SR_UIF) == 0u) { }
        TIM1->SR = (uint16_t)~TIM_SR_UIF;
        if (TIM1->CNT < arm.duty_b) {
            GPIOE->BSRR = (1u << 9);
            while (TIM1->CNT < arm.duty_b) { }
            GPIOE->BSRR = (1u << 25);
        }
#ifdef ARM_USE_CAN
        arm_can_poll();
#endif
        if (++pwm_period == PWM_TICKS_PER_MS) {
            pwm_period = 0u;
            arm.encoder_a = (int32_t)TIM2->CNT;
            uint16_t current_b = (uint16_t)TIM4->CNT;
            arm.encoder_b += (int16_t)(current_b - last_b);
            last_b = current_b;
            control_tick();
#ifdef ARM_USE_CAN
            arm_can_status();
#endif
        }
    }
}

