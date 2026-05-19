/**
 ****************************************************************************************************
 * @file        zero_ctr.h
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

#ifndef __ZERO_CTR_H
#define __ZERO_CTR_H

#include "./SYSTEM/sys/sys.h"

extern uint8_t g_zero_ctr_status;   /* 过零启动标识信号 */
extern uint32_t count_j;

typedef struct
{
    uint16_t    Freq_T_Ref;         /* 开环根据固定霍尔状态启动频率 */
    uint16_t    Voilage_Ref;        /* 开环给定参考电压 */
    uint16_t    VvvF_huanxCount;    /* 换相计数 */
    uint16_t    VvvF_Count;         /* VF计算 */
    uint16_t    VvvF_state;         /* VF换相状态 */
    uint16_t    VvvF_num[6];        /* VF霍尔换相顺序 */
    uint16_t    OldVF_State;        /* 历史VF换相状态 */
    uint16_t    initial_state;      /* VF初始状态定位 */
    uint16_t    Freq_T_Ref_Count;   /* 六步换相换相计数 */
    uint16_t    Count;              /* 换相电压的换相计数 */
}VvvF_start;


void anwerfen_sw(void);             /* 无感六步换相顺序 */
void change_voltage(void);          /* 改变换向电压 */
void zero_ctr_init(void);           /* 无感控制初始化 */
void zero_ctr_loop(void);           /* 无感控制逻辑 */

#endif
