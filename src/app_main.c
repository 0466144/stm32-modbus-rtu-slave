#include "app_main.h"
#include "modbus_slave.h"
#include "bsp_rs485.h"

#include "main.h"
#include <stdio.h>
#include <stdarg.h>

/* ================= 可配置项 ================= */
#define APP_LOG_ENABLE      0       /* 工程没配 USART2，关掉调试日志（否则 huart2 未定义） */
#define SAMPLE_RES_OHM      150     /* 4-20mA 采样电阻，单位 Ω */
#define ADC_REF_MV          3300    /* ADC 参考电压 mV */
#define ADC_FULL_SCALE      4095    /* 12 位 ADC */
#define RANGE_MAX           1000    /* 工程量程上限，单位 0.1，1000 表示 100.0 */
#define DI_DEBOUNCE_CNT     3       /* 连续 3 次一致才认账，5ms 一次 => 15ms 防抖 */

/* ================= 外部外设句柄 ================= */
extern ADC_HandleTypeDef  hadc1;
extern UART_HandleTypeDef huart2;   /* 调试日志口，可选 */

/* ================= 内部状态 ================= */
static uint32_t last_sample_tick = 0;
static uint32_t last_log_tick    = 0;
static uint32_t last_di_tick     = 0;

static uint16_t ai_filtered = 0;
static uint8_t  di_last     = 0;
static uint8_t  di_stable   = 0;
static uint8_t  di_cnt      = 0;

/* ================= 内部函数 ================= */
static void     log_printf(const char *fmt, ...);
static uint16_t adc_read_once(void);
static uint16_t code_to_ua(uint16_t code);
static uint16_t ua_to_value(uint16_t ua);
static void     ai_sample(void);
static void     di_scan(void);
static void     do_set(uint8_t on);
static void     do_apply(uint8_t on);     /* 统一设置DO：引脚 + reg3 同步 */
static void     temp_control(void);       /* 本地超温闭环控制 */

/* ================= 初始化 ================= */
void App_Init(void)
{
    RS485_Init();
    MB_Init();

    do_set(0);              /* 关键：上电默认断开，故障安全 */

    ai_filtered = 0;
    di_last = 0;
    di_stable = 0;
    di_cnt = 0;

    /* 温控闭环默认值：手动模式，阈值 80.0℃ */
    MB_SetReg(REG_TEMP_SIM,   0);
    MB_SetReg(REG_TEMP_LIMIT, 800);
    MB_SetReg(REG_TEMP_ALARM, 0);
    MB_SetReg(REG_TEMP_MODE,  0);

    last_sample_tick = HAL_GetTick();
    last_log_tick    = HAL_GetTick();
    last_di_tick     = HAL_GetTick();

    log_printf("\r\n[BOOT] Industrial Modbus RTU Slave v1.0\r\n");
    log_printf("[BOOT] addr=0x%02X, uart=115200 8N1, gap=%d ticks\r\n",
               MB_SLAVE_ADDR, MB_FRAME_GAP_TICKS);
}

/* ================= 主循环 ================= */
void App_Loop(void)
{
    uint32_t now = HAL_GetTick();

    /* 1. 协议处理优先，保证响应实时性 */
    MB_Poll();

    /* 2. DI 每 5ms 扫一次 */
    if ((now - last_di_tick) >= 5)
    {
        last_di_tick = now;
        di_scan();
    }

    /* 3. AI 每 100ms 采一次 */
    if ((now - last_sample_tick) >= 100)
    {
        last_sample_tick = now;
        ai_sample();
    }

    /* 4. 每秒打一条状态日志 */
    if ((now - last_log_tick) >= 1000)
    {
        last_log_tick = now;
        log_printf("[LOG] AI=%u raw=%u DI=%u DO=%u\r\n",
                   MB_GetReg(REG_AI_VALUE),
                   MB_GetReg(REG_AI_RAW),
                   MB_GetReg(REG_DI_STATUS),
                   MB_GetReg(REG_DO_STATUS));
    }
}

/* ================= ADC 采集与换算 ================= */
static uint16_t adc_read_once(void)
{
    uint16_t v = 0;

    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
    {
        v = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }
    HAL_ADC_Stop(&hadc1);

    return v;
}

/* ADC 码值 -> 电流（uA），I = V / R */
static uint16_t code_to_ua(uint16_t code)
{
    uint32_t mv = ((uint32_t)code * ADC_REF_MV) / ADC_FULL_SCALE;
    return (uint16_t)((mv * 1000UL) / SAMPLE_RES_OHM);
}

/* 4~20mA -> 工程量（0 ~ RANGE_MAX） */
static uint16_t ua_to_value(uint16_t ua)
{
    if (ua <= 4000)
    {
        return 0;
    }
    if (ua >= 20000)
    {
        return RANGE_MAX;
    }
    return (uint16_t)(((uint32_t)(ua - 4000) * RANGE_MAX) / 16000UL);
}

static void ai_sample(void)
{
    uint16_t raw = adc_read_once();

    /* 一阶低通：y += (x - y) / 8，等价于 alpha≈0.125 */
    if (ai_filtered == 0)
    {
        ai_filtered = raw;
    }
    else
    {
        int32_t d = (int32_t)raw - (int32_t)ai_filtered;
        ai_filtered = (uint16_t)((int32_t)ai_filtered + d / 8);
    }

    MB_SetReg(REG_AI_RAW, raw);
    MB_SetReg(REG_AI_VALUE, ua_to_value(code_to_ua(ai_filtered)));
}

/* ================= DI 防抖 ================= */
static void di_scan(void)
{
    /* 上拉输入：松开=高=0，按下/导通=低=1（按你的接线调整） */
    uint8_t raw = (HAL_GPIO_ReadPin(DI_GPIO_Port, DI_Pin) == GPIO_PIN_RESET) ? 1 : 0;

    if (raw != di_last)
    {
        di_cnt++;
        if (di_cnt >= DI_DEBOUNCE_CNT)
        {
            di_stable = raw;
            di_cnt = 0;
            di_last = raw;
        }
    }
    else
    {
        di_cnt = 0;
    }

    MB_SetReg(REG_DI_STATUS, di_stable);
}

/* ================= DO 继电器 ================= */
static void do_set(uint8_t on)
{
    /*
     * 光耦继电器低电平触发：
     *   on = 1 -> 输出低 -> 吸合
     *   on = 0 -> 输出高 -> 断开（上电默认安全态）
     */
    HAL_GPIO_WritePin(DO_GPIO_Port, DO_Pin,
                      on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* 统一设置 DO：引脚 + 寄存器同步，保证主站读 reg3 与实际一致 */
static void do_apply(uint8_t on)
{
    do_set(on);
    MB_SetReg(REG_DO_STATUS, on ? 1 : 0);
}

/*
 * 本地超温闭环控制（不依赖主站发 DO 命令）：
 *   自动模式(reg9=1)：温度(reg6) > 阈值(reg7) → 风扇吸合 + 报警(reg8=1)
 *                     温度回落到阈值以下 → 风扇断开 + 报警清除
 *   手动模式(reg9=0)：不干预 DO，由主站 06 写 reg3 直接控制
 */
static void temp_control(void)
{
    uint16_t temp  = MB_GetReg(REG_TEMP_SIM);
    uint16_t limit = MB_GetReg(REG_TEMP_LIMIT);
    uint8_t  mode  = (uint8_t)MB_GetReg(REG_TEMP_MODE);

    if (!mode) return;              /* 手动模式不干预 */

    if (temp > limit)
    {
        MB_SetReg(REG_TEMP_ALARM, 1);
        do_apply(1);                /* 超温 → 风扇开 */
    }
    else
    {
        MB_SetReg(REG_TEMP_ALARM, 0);
        do_apply(0);                /* 正常 → 风扇关 */
    }
}

/* ================= 重写 Modbus 写寄存器回调 ================= */
void MB_OnWriteReg(uint16_t addr, uint16_t val)
{
    if (addr == REG_DO_STATUS)
    {
        do_set((val & 0x0001) ? 1 : 0);   /* 手动模式直接控；寄存器值由 06 已写入 */
    }
    /* 模式切换处理 */
    if (addr == REG_TEMP_MODE)
    {
        if (val == 1)
        {
            temp_control();              /* 进自动：立即执行一次 */
        }
        else
        {
            MB_SetReg(REG_TEMP_ALARM, 0); /* 退手动：清报警，避免卡在旧状态 */
        }
    }
}

/* ================= 简易日志（走 USART2） ================= */
static void log_printf(const char *fmt, ...)
{
#if APP_LOG_ENABLE
    char buf[128];
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n > 0)
    {
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 100);
    }
#else
    (void)fmt;
#endif
}

/* ================= FreeRTOS 任务入口 =================
 * 这三个函数把原来 App_Loop 里的四件事拆开，
 * 由 main.c 里的三个任务按各自周期调用。
 * 内部计时仍用 HAL_GetTick，保持和裸机版一致的节拍。
 */
void App_ModbusTask(void)
{
    MB_Poll();    /* 协议优先：有完整帧就解析并响应 */
}

void App_SampleTask(void)
{
    uint32_t now = HAL_GetTick();

    /* DI 每 5ms 扫一次 */
    if ((now - last_di_tick) >= 5)
    {
        last_di_tick = now;
        di_scan();
    }

    /* AI 每 100ms 采一次 */
    if ((now - last_sample_tick) >= 100)
    {
        last_sample_tick = now;
        ai_sample();
    }

    /* 本地温控闭环，每 10ms 判断一次（任务周期就是 10ms） */
    temp_control();
}

void App_LogTask(void)
{
    log_printf("[LOG] AI=%u raw=%u DI=%u DO=%u\r\n",
               MB_GetReg(REG_AI_VALUE),
               MB_GetReg(REG_AI_RAW),
               MB_GetReg(REG_DI_STATUS),
               MB_GetReg(REG_DO_STATUS));
}
