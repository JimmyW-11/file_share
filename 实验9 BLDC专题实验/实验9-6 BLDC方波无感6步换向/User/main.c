/**
 ****************************************************************************************************
 * @file        main.c
 * @author      正点原子团队(ALIENTEK)
 * @version     V1.0
 * @date        2021-10-16
 * @brief       BLDC无感6步换向 实验
 * @license     Copyright (c) 2020-2032, 广州市星翼电子科技有限公司
 ****************************************************************************************************
 * @attention
 *
 * 实验平台:正点原子 F407电机开发板
 * 在线视频:www.yuanzige.com
 * 技术论坛:www.openedv.com
 * 公司网址:www.alientek.com
 * 购买地址:openedv.taobao.com
 *
 ****************************************************************************************************
 */

#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LED/led.h"
#include "./BSP/TIMER/bldc_tim.h"
#include "./BSP/KEY/key.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/BLDC/bldc.h"
#include "./BSP/ZERO_CTR/zero_ctr.h"


int main(void)
{
    uint8_t key,t;
    char buf[32];

    HAL_Init();                                 /* 初始化HAL库 */
    sys_stm32_clock_init(336, 8, 2, 7);         /* 设置时钟,168Mhz */
    delay_init(168);                            /* 延时初始化 */
    usart_init(115200);                         /* 串口初始化为115200 */
    led_init();                                 /* 初始化LED */
    key_init();                                 /* 初始化按键 */
    lcd_init();                                 /* 初始化LCD */
    bldc_init(168000/18-1,0);                   /* 18K的中断频率 */
    bldc_ctrl(MOTOR_1,CW,1000);                 /* 初始无刷电机接口1速度 */

    g_point_color = WHITE;
    g_back_color  = BLACK;
    lcd_show_string(10,10,200,16,16,"BLDC Motor Test",g_point_color);
    lcd_show_string(10,30,200,16,16,"KEY0:Step++",g_point_color);
    lcd_show_string(10,50,200,16,16,"KEY1:Step--",g_point_color);
    lcd_show_string(10,70,200,16,16,"KEY2:Stop",g_point_color);

    printf("按下KEY0 开启正转\r\n");
    printf("按下KEY1 开启反转\r\n");
    printf("按下KEY2 停止电机\r\n");

    while (1)
    {
        t++;
        if(t % 20 == 0)
        {
            sprintf(buf,"PWM_Duty:%.1f%%",(float)((g_bldc_motor1.pwm_duty/MAX_PWM_DUTY)*100));/* 显示控制PWM占空比 */
            lcd_show_string(10,110,200,16,16,buf,g_point_color);
            LED0_TOGGLE();                  /* LED0(红灯) 翻转 */
        }

        key = key_scan(0);
        if(key == KEY0_PRES)                /* 按下KEY0开启电机正转 */
        {
            g_bldc_motor1.dir = CW;
            g_bldc_motor1.run_flag = RUN;   /* 标记运行 */
            start_motor1();                 /* 开启运行 */
        }
        else if(key == KEY1_PRES)           /* 按下KEY1开启电机反转 */
        {
            g_bldc_motor1.dir = CCW;
            g_bldc_motor1.run_flag = RUN;   /* 标记运行 */
            start_motor1();                 /* 运行电机 */
        }
        else if(key == KEY2_PRES)           /* 按下KEY2关闭电机 */
        {
            stop_motor1();                  /* 停机 */
            g_bldc_motor1.run_flag = STOP;  /* 标记停机 */
            g_zero_ctr_status = 0;
            g_bldc_motor1.pwm_duty = 0;
        }
        delay_ms(10);
    }
}
