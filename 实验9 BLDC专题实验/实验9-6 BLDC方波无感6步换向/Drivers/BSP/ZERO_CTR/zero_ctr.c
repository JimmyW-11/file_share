/**
 ****************************************************************************************************
 * @file        zero_ctr.c
 * @author      正点原子团队(ALIENTEK)
 * @version     V1.0
 * @date        2021-10-19
 * @brief       无感控制 驱动代码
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
 * 修改说明
 * V1.0 20220518
 * 第一次发布
 *
 ****************************************************************************************************
 */


#include "./BSP/ZERO_CTR/zero_ctr.h"
#include "./BSP/BLDC/bldc.h"

VvvF_start  g_vvvf_sp;                          /* 无感开环结构体 */
uint16_t g_delay_temp = 0;                      /* 延迟变量 */
uint8_t g_zero_ctr_status = 0;                  /* 无感状态标志位 */
/**
 * @brief       无感控制逻辑
 * @note        无感开环六步换相步骤：先将转子固定至某一相-->从无感6步换相顺序依次导通，即可实现
 * @param       无
 * @retval      无
 */
void zero_ctr_loop(void)
{
    if(g_bldc_motor1.run_flag == RUN)
    {
        switch(g_zero_ctr_status)
        {
            case 0:                             /* 定位：固定一相*/
            {
                g_vvvf_sp.Voilage_Ref = (uint16_t)(MAX_PWM_DUTY/10);
                g_bldc_motor1.pwm_duty = g_vvvf_sp.Voilage_Ref;
                m1_uhvl();                      /* U+V-*/
                g_delay_temp = 0;
                g_vvvf_sp.Freq_T_Ref = 1200;    /* 初始延迟时间为：55*1200us，不同电机此参数不同，如4对级的可设置：55*300us */
                g_zero_ctr_status = 1;          /* 切换至延迟计数 */
                g_vvvf_sp.Count = 0;            /* 换相电压的换相计数 */
            }
            break;
            case 1:                             /* 定时延迟 */
            {
                g_delay_temp++;
                if(g_delay_temp >= g_vvvf_sp.Freq_T_Ref)
                {
                    g_delay_temp = 0;
                    g_zero_ctr_status = 2;      /* 切换至换相操作 */
                }
            }
            break;
            case 2:                             /* 加速换相（提高换向频率）*/
            {
                g_vvvf_sp.Freq_T_Ref -= g_vvvf_sp.Freq_T_Ref/15+1;  /* 改变换向频率 */
                g_vvvf_sp.Count++;
                change_voltage();               /* 改变换向所需电压 */
                if(g_vvvf_sp.Freq_T_Ref < 180)
                {
                    g_vvvf_sp.Freq_T_Ref = 180; /* 固定次频率（延迟时间），不同电机此参数有差异4对级的可设置150 */
                    g_zero_ctr_status = 1;      /* 切换至延迟计数 */
                }
                else
                {
                    g_zero_ctr_status = 1;      /* 切换至延迟计数 */
                }
                g_vvvf_sp.VvvF_Count++;         /* 六步换相的换向计数 */

                if(g_vvvf_sp.VvvF_Count == 6)
                {
                    g_vvvf_sp.VvvF_Count = 0;
                }
                anwerfen_sw();

            }
            break;
            default:
                break;
        }
    }
    else if(g_bldc_motor1.run_flag == STOP)
    {
        zero_ctr_init();                        /* 停止状态下执行无感初始化 */
    }
}
/**
 * @brief       无感控制初始化，将无感状态标志清0
 * @param       无
 * @retval      无
 */
void zero_ctr_init(void)
{
    g_zero_ctr_status = 0;                      /* 无感状态标志位清0 */
    g_delay_temp = 0;                           /* 延迟时间清0 */
    g_vvvf_sp.Count = 0;                        /* 换相电压的换相计数清0 */
    g_vvvf_sp.VvvF_Count = 0;                   /* 6步换相的换相计数清0 */
}
/**
 * @brief       无感开环6步换相顺序
 * @param       无
 * @retval      无
 */
void anwerfen_sw(void)
{
    if(g_bldc_motor1.dir == CCW)                /* 逆时针旋转*/
    {
        switch(g_vvvf_sp.VvvF_Count)            /* 换向次数 */
        {
            /*六步换向顺序:(U+V-)-> (U+W-)-> (V+W-)-> (V+U-)-> (W+U-)->(W+V-)*/
            case  0x00:  m1_uhvl();break;       /* U+V-* 对应初始固定相 */
            case  0x01:  m1_uhwl();break;
            case  0x02:  m1_vhwl();break;
            case  0x03:  m1_vhul();break;
            case  0x04:  m1_whul();break;
            case  0x05:  m1_whvl();break;
            default:break;
        }
    }
    else
    {
        /*正转顺序*/
        switch(g_vvvf_sp.VvvF_Count)
        {
            case  0x00:  m1_uhvl();break;       /* U+V-* 对应初始固定相 */
            case  0x01:  m1_whvl();break;
            case  0x02:  m1_whul();break;
            case  0x03:  m1_vhul();break;
            case  0x04:  m1_vhwl();break;
            case  0x05:  m1_uhwl();break;
            default:break;
        }
    }
}
#define FSCA 2
/**
 * @brief       换相电压修改
 * @param       无
 * @retval      无
 */
void change_voltage(void)
{
    switch(g_vvvf_sp.Count)
    {
        case  1:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 10;break;
        case  2:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 9;break;
        case  3:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 8;break;
        case  4:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 7;break;
        case  5:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 7;break;
        case  6:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 6;break;
        case  7:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 6;break;
        case  8:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 5;break;
        case  9:  g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 5;break;
        case  10: g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 4;break;
        case  11: g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 4;break;
        case  12: g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 4;break;
        case  13: g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 4;break;
        case  14: g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 4;break;
        case  15: g_bldc_motor1.pwm_duty = MAX_PWM_DUTY/FSCA / 4;break;
        default:    break;   
    }
}


