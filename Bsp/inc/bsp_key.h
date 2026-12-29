/**
 * @file   bsp_key.h
 * @brief  按键消抖和事件队列
 */
#ifndef __BSP_KEY_H
#define __BSP_KEY_H

/* 根据应用程序的功能重命名按键宏 */
#define KEY_DOWN_K1 KEY_1_DOWN
#define KEY_UP_K1 KEY_1_UP
#define KEY_LONG_K1 KEY_1_LONG

#define KEY_DOWN_K2 KEY_2_DOWN
#define KEY_UP_K2 KEY_2_UP
#define KEY_LONG_K2 KEY_2_LONG

#define KEY_DOWN_K3 KEY_3_DOWN
#define KEY_UP_K3 KEY_3_UP
#define KEY_LONG_K3 KEY_3_LONG

#define KEY_DOWN_K4 KEY_4_DOWN
#define KEY_UP_K4 KEY_4_UP
#define KEY_LONG_K4 KEY_4_LONG

#define SYS_DOWN_K1K2 KEY_5_DOWN /* K1 K2 组合键 */
#define SYS_UP_K1K2 KEY_5_UP
#define SYS_LONG_K1K2 KEY_5_LONG

/* 逻辑按键编号，供 bsp_GetKeyState 等接口使用。 */
typedef enum
{
    KID_K1 = 0,
    KID_K2,
    KID_K3,
    KID_K4,
    KID_K5,

} KEY_ID_E;

/* 常规扫描周期为 10 ms，消抖和长按参数均以扫描次数计。 */
#define KEY_FILTER_TIME 5
#define KEY_LONG_TIME 100 /* 单位10ms， 持续1秒，认为长按事件 */

/* 每个逻辑键保存一份消抖、长按与连发状态。 */
typedef struct
{
    uint8_t (*IsKeyDownFunc)(void); /* 预留回调。当前扫描直接调用同名静态函数。 */

    uint8_t Count;       /* 滤波器计数器 */
    uint16_t LongCount;  /* 长按计数器 */
    uint16_t LongTime;   /* 按键按下持续时间, 0表示不检测长按 */
    uint8_t State;       /* 按键当前状态（按下还是弹起） */
    uint8_t RepeatSpeed; /* 连续按键周期 */
    uint8_t RepeatCount; /* 连续按键计数器 */
} KEY_T;

/* 事件码按键号分组，扫描器用 3 × 键号加 1、2、3 生成按下、松开、长按事件。 */
typedef enum
{
    KEY_NONE = 0, /* 0 表示没有待处理的按键事件 */

    KEY_1_DOWN, /* 1键按下 */
    KEY_1_UP,   /* 1键弹起 */
    KEY_1_LONG, /* 1键长按 */

    KEY_2_DOWN, /* 2键按下 */
    KEY_2_UP,   /* 2键弹起 */
    KEY_2_LONG, /* 2键长按 */

    KEY_3_DOWN, /* 3键按下 */
    KEY_3_UP,   /* 3键弹起 */
    KEY_3_LONG, /* 3键长按 */

    KEY_4_DOWN, /* 4键按下 */
    KEY_4_UP,   /* 4键弹起 */
    KEY_4_LONG, /* 4键长按 */

    /* K1 与 K2 同时按下时作为第 5 个逻辑键。 */
    KEY_5_DOWN, /* 5键按下 */
    KEY_5_UP,   /* 5键弹起 */
    KEY_5_LONG, /* 5键长按 */

} KEY_ENUM;

#define KEY_FIFO_SIZE 10

typedef struct
{
    uint8_t Buf[KEY_FIFO_SIZE]; /* 键值缓冲区 */
    uint8_t Read;               /* 缓冲区读指针1 */
    uint8_t Write;              /* 缓冲区写指针 */

} KEY_FIFO_T;

/* 供外部调用的函数声明 */
void bsp_InitKey(void);
void bsp_KeyScan10ms(void);
void bsp_PutKey(uint8_t _KeyCode);
uint8_t bsp_GetKey(void);

uint8_t bsp_GetKeyState(KEY_ID_E _ucKeyID);
void bsp_SetKeyParam(uint8_t _ucKeyID, uint16_t _LongTime, uint8_t _RepeatSpeed);
void bsp_ClearKey(void);

#endif
