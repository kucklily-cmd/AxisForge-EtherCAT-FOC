/**
 * @file   bsp_key.c
 * @brief  按键消抖和事件队列
 */
#include "bsp.h"

#define HARD_KEY_NUM 4               /* 实体按键个数 */
#define KEY_COUNT (HARD_KEY_NUM + 1) /* 4 个实体键 + 1 个组合键（K1 + K2） */

/* 依次定义GPIO */
typedef struct
{
    GPIO_TypeDef *gpio;
    uint16_t pin;
    uint8_t ActiveLevel; /* 激活电平 */
} X_GPIO_T;

/* GPIO和PIN定义 */
static const X_GPIO_T s_gpio_list[HARD_KEY_NUM] = {
    {KEY1_GPIO_Port, KEY1_Pin, 0}, /* K1 */
    {KEY2_GPIO_Port, KEY2_Pin, 0}, /* K2 */
    {KEY3_GPIO_Port, KEY3_Pin, 0}, /* K3 */
    {KEY4_GPIO_Port, KEY4_Pin, 0}, /* K4 */
};

/* 每个逻辑键独立消抖，所有按键共用一条事件队列。 */
static KEY_T s_tBtn[KEY_COUNT] = {0};
static KEY_FIFO_T s_tKey; /* 按键事件队列 */

static void bsp_InitKeyVar(void);

static void bsp_DetectKey(uint8_t i);

/**
 * @brief  比较引脚电平与按键的有效电平。
 * @param[in] _id  实体键下标
 * @return 按下返回 1，松开返回 0。
 */
static uint8_t KeyPinActive(uint8_t _id)
{
    uint8_t level;

    if ((s_gpio_list[_id].gpio->IDR & s_gpio_list[_id].pin) == 0)
    {
        level = 0;
    }
    else
    {
        level = 1;
    }

    if (level == s_gpio_list[_id].ActiveLevel)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

/**
 * @brief  区分单键与 K1、K2 组合键。
 * @param[in] _id  逻辑键下标
 * @return 满足该键的按下条件返回 1，否则返回 0。
 */
static uint8_t IsKeyDownFunc(uint8_t _id)
{
    /* 实体单键 */
    if (_id < HARD_KEY_NUM)
    {
        uint8_t i;
        uint8_t count = 0;
        uint8_t save = 255;

        /* 判断有几个键按下 */
        for (i = 0; i < HARD_KEY_NUM; i++)
        {
            if (KeyPinActive(i))
            {
                count++;
                save = i;
            }
        }

        if (count == 1 && save == _id)
        {
            return 1; /* 只有1个键按下时才有效 */
        }

        return 0;
    }

    /* 组合键 K1K2 */
    if (_id == HARD_KEY_NUM + 0)
    {
        if (KeyPinActive(KID_K1) && KeyPinActive(KID_K2))
        {
            return 1;
        }
        else
        {
            return 0;
        }
    }

    return 0;
}

/**
 * @brief  初始化按键扫描模块，GPIO 由板级启动流程配置。
 * @note   设置队列下标和按键扫描初值。
 */
void bsp_InitKey(void)
{
    bsp_InitKeyVar(); /* 初始化按键变量 */
}

/**
 * @brief  初始化按键事件队列和计数器。
 * @note   复位读写位置，给 K1、K2 配置长按连发。
 */
static void bsp_InitKeyVar(void)
{
    uint8_t i;

    /* 对按键FIFO读写指针清零 */
    s_tKey.Read = 0;
    s_tKey.Write = 0;

    /* 给每个按键结构体成员变量赋一组缺省值 */
    for (i = 0; i < KEY_COUNT; i++)
    {
        s_tBtn[i].LongTime = KEY_LONG_TIME;    /* 长按时间 0 表示不检测长按键事件 */
        s_tBtn[i].Count = KEY_FILTER_TIME / 2; /* 计数器设置为滤波时间的一半 */
        s_tBtn[i].State = 0;                   /* 按键缺省状态，0为未按下 */
        s_tBtn[i].RepeatSpeed = 0;             /* 按键连发的速度，0表示不支持连发 */
        s_tBtn[i].RepeatCount = 0;             /* 连发计数器 */
    }

    /* K1、K2 在常规扫描下长按约 1 秒后，每 6 次扫描连发一次 */
    bsp_SetKeyParam(KID_K1, 100, 6);
    bsp_SetKeyParam(KID_K2, 100, 6);
}

/**
 * @brief  将事件写入循环队列。
 * @param[in] _KeyCode  按下、松开或长按事件码
 * @note   更新写下标，队满时不检查未读事件。
 */
void bsp_PutKey(uint8_t _KeyCode)
{
    s_tKey.Buf[s_tKey.Write] = _KeyCode;

    if (++s_tKey.Write >= KEY_FIFO_SIZE)
    {
        s_tKey.Write = 0;
    }
}

/**
 * @brief  通过主读下标取出下一个按键事件。
 * @return 返回事件码，队列为空时返回 KEY_NONE。
 */
uint8_t bsp_GetKey(void)
{
    uint8_t ret;

    if (s_tKey.Read == s_tKey.Write)
    {
        return KEY_NONE;
    }
    else
    {
        ret = s_tKey.Buf[s_tKey.Read];

        if (++s_tKey.Read >= KEY_FIFO_SIZE)
        {
            s_tKey.Read = 0;
        }
        return ret;
    }
}

/**
 * @brief  查询扫描器保存的按键状态。
 * @param[in] _ucKeyID  逻辑键编号
 * @return 按下返回 1，松开返回 0。
 */
uint8_t bsp_GetKeyState(KEY_ID_E _ucKeyID)
{
    return s_tBtn[_ucKeyID].State;
}

/**
 * @brief  设置长按门限和连发间隔。
 * @param[in] _ucKeyID  键号
 * @param[in] _LongTime  长按门限（扫描次数）
 * @param[in] _RepeatSpeed  重复间隔（扫描次数）
 * @note   更新该键参数并清零连发计数。
 */
void bsp_SetKeyParam(uint8_t _ucKeyID, uint16_t _LongTime, uint8_t _RepeatSpeed)
{
    s_tBtn[_ucKeyID].LongTime = _LongTime;       /* 长按时间 0 表示不检测长按键事件 */
    s_tBtn[_ucKeyID].RepeatSpeed = _RepeatSpeed; /* 按键连发的速度，0表示不支持连发 */
    s_tBtn[_ucKeyID].RepeatCount = 0;            /* 连发计数器 */
}

/**
 * 功能：跳过主读下标尚未处理的事件。
 * 输入：无。

 */
void bsp_ClearKey(void)
{
    s_tKey.Read = s_tKey.Write;
}

/**
 * @brief  按扫描次数消抖并判断长按、连发。
 * @param[in] i  逻辑键下标
 * @note   更新该键状态，产生的事件写入队列。
 */
static void bsp_DetectKey(uint8_t i)
{
    KEY_T *pBtn;

    /* 计数器以 KEY_FILTER_TIME 为分界，按下向上累加，松开向下递减。 */
    pBtn = &s_tBtn[i];
    if (IsKeyDownFunc(i))
    {
        if (pBtn->Count < KEY_FILTER_TIME)
        {
            pBtn->Count = KEY_FILTER_TIME;
        }
        else if (pBtn->Count < 2 * KEY_FILTER_TIME)
        {
            pBtn->Count++;
        }
        else
        {
            if (pBtn->State == 0)
            {
                pBtn->State = 1;

                /* 发送按钮按下的消息 */
                bsp_PutKey((uint8_t)(3 * i + 1));
            }
            if (pBtn->LongTime > 0)
            {
                if (pBtn->LongCount < pBtn->LongTime)
                {
                    /* 发送按钮持续按下的消息 */
                    if (++pBtn->LongCount == pBtn->LongTime)
                    {
                        /* 键值放入按键FIFO */
                        bsp_PutKey((uint8_t)(3 * i + 3));
                    }
                }
                else
                {
                    if (pBtn->RepeatSpeed > 0)
                    {
                        if (++pBtn->RepeatCount >= pBtn->RepeatSpeed)
                        {
                            pBtn->RepeatCount = 0;
                            /* 长按后每隔 RepeatSpeed 次扫描再发送一次按下事件 */
                            bsp_PutKey((uint8_t)(3 * i + 1));
                        }
                    }
                }
            }
        }
    }
    else
    {
        if (pBtn->Count > KEY_FILTER_TIME)
        {
            pBtn->Count = KEY_FILTER_TIME;
        }
        else if (pBtn->Count != 0)
        {
            pBtn->Count--;
        }
        else
        {
            if (pBtn->State == 1)
            {
                pBtn->State = 0;

                /* 发送按钮弹起的消息 */
                bsp_PutKey((uint8_t)(3 * i + 2));
            }
        }

        pBtn->LongCount = 0;
        pBtn->RepeatCount = 0;
    }
}

/**
 * @brief  每 10 ms 对全部逻辑键执行一次消抖扫描。
 * @note   更新各键状态并将事件入队。
 */
void bsp_KeyScan10ms(void)
{
    uint8_t i;

    for (i = 0; i < KEY_COUNT; i++)
    {
        bsp_DetectKey(i);
    }
}
