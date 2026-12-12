#ifndef APP_MAIN_H
#define APP_MAIN_H

void App_Init(void);
void App_Loop(void);   /* 裸机版保留，FreeRTOS 版不用 */

/* FreeRTOS 任务调用的三个入口（app_main.c 里实现） */
void App_ModbusTask(void);   /* 调 MB_Poll()，周期 1ms */
void App_SampleTask(void);   /* 调 di_scan() + ai_sample()，周期 10ms */
void App_LogTask(void);      /* 打状态日志，周期 1s */

#endif /* APP_MAIN_H */
