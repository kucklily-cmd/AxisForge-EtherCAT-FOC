/**
\addtogroup CiA402appl CiA402 Sample Application
@{
*/

/**
\file cia402appl.c
\author EthercatSSC@beckhoff.com
\brief Implementation
This file contains all ciA402 specific functions

\version 5.11

<br>Changes to version V5.10:<br>
V5.11 ECAT11: create application interface function pointer, add eeprom emulation interface functions<br>
<br>Changes to version V5.01:<br>
V5.10 CIA402 1: Update complete access handling for 0xF030<br>
V5.10 ECAT6: Add "USE_DEFAULT_MAIN" to enable or disable the main function<br>
<br>Changes to version V5.0:<br>
V5.01 ESC2: Add missed value swapping<br>
<br>Changes to version V4.40:<br>
V5.0 CIA402 1: Syntax bugfix in dummy motion controller<br>
V5.0 CIA402 2: Handle 0xF030/0xF050 in correlation do PDO assign/mapping objects<br>
V5.0 CIA402 3: Trigger dummy motion controller if valid mode of operation is set.<br>
V5.0 CIA402 4: Change Axes structure handling and resources allocation.<br>
V5.0 ECAT2: Create generic application interface functions. Documentation in Application Note ET9300.<br>
<br>Changes to version V4.30:<br>
V4.40 CoE 6: add AL Status code to Init functions<br>
V4.40 CIA402 2: set motion control trigger depending on "Synchronisation", "mode of operation" and "cycle time"<br>
V4.40 CIA402 1: change behaviour and name of bit12 of the status word (0x6041) (WG CIA402 24.02.2010)<br>
V4.30 : create file (state machine; handling state transition options; input feedback)
*/

/*-----------------------------------------------------------------------------------------
------
------    Includes
------
-----------------------------------------------------------------------------------------*/
#ifdef AXIS_SSC_TEST
#include "ssc.h"
#else
#include "ecat_def.h"

/* ECATCHANGE_START(V5.11) ECAT11*/
#include "applInterface.h"
/* ECATCHANGE_END(V5.11) ECAT11*/

#include "coeappl.h"

#define _CiA402_
#include "cia402appl.h"
#undef _CiA402_

#include "emcy.h"
#endif
#if defined(AXIS_SSC_TEST) || CiA402_DEVICE
#include "axis_board.h"
#include "axis_supervisor.h"
#include "bsp.h"
#include <string.h>

static UINT8 read_sdo(UINT16, UINT8, UINT32, UINT16 MBXMEM *, UINT8);
static UINT8 write_sdo(UINT16, UINT8, UINT32, UINT16 MBXMEM *, UINT8);
#include "axis_catalog.inc"

#define STATE_ABORT ABORTIDX_IN_THIS_STATE_DATA_CANNOT_BE_READ_OR_STORED
static UINT16 selector, last_op, last_result;
static float reference;
static UINT32 session_ns, session_revision;
static unsigned mapping;
static AxisTx latched_tx;
extern UINT16 u16ErrorRegister;

static UINT16 alias_id(UINT16 index)
{
#include "axis_alias.inc"
}

/* SDO 只在主循环执行。直接地址读生效值，草稿回读走选择器，避免两份参数。 */
static UINT8 result_code(AxisResult value)
{
    last_result = value;
    if (value == AXIS_OK)
    {
        return 0;
    }
    if (value == AXIS_BUSY || value == AXIS_CONTEXT)
    {
        return STATE_ABORT;
    }
    if (value == AXIS_STORAGE)
    {
        return ABORTIDX_DATA_CANNOT_BE_READ_OR_STORED;
    }
    return ABORTIDX_VALUE_EXCEEDED;
}

/**
 * @brief  读取参数、诊断或驱动状态。
 * @param[in] index 对象索引
 * @param[in] sub 子索引
 * @param[in] size 访问字节数
 * @param[out] data 邮箱数据缓冲区
 * @param[in] ca 完整访问标志，本实现不支持
 * @return 成功返回 0，否则返回中止码索引。
 */
static UINT8 read_sdo(UINT16 index, UINT8 sub, UINT32 size, UINT16 MBXMEM *data, UINT8 ca)
{
    if (ca)
    {
        return ABORTIDX_UNSUPPORTED_ACCESS;
    }
    if (!size || size > 4)
    {
        return ABORTIDX_PARAM_LENGTH_ERROR;
    }
    const AxisParams *p = &axis_config()->p;
    AxisRx rx = axis_net_last_rx();
    AxisTx tx = axis_net_feedback();

    union
    {
        UINT32 raw;
        float real;
    } result = {0};

    float motor_nm = axis_monitor.energized ? axis_monitor.iq * p->kt : 0;
    float param = 0, draft_value = 0;
    UINT16 id = index >= 0x3000 && index < 0x6000 ? index - 0x3000 : alias_id(index);
    if (id && axis_get(p, id, &param) != AXIS_OK)
    {
        return ABORTIDX_VALUE_EXCEEDED;
    }
    if (index == 0x2001)
    {
        AxisResult status = axis_parameter(AXIS_READ_DRAFT, selector, &draft_value);
        if (status != AXIS_OK)
        {
            return result_code(status);
        }
    }
    switch (index)
    {
        case 0x1003:
            if (sub > axis_fault_log.count)
            {
                return ABORTIDX_SUBINDEX_NOT_EXISTING;
            }
            result.raw = sub ? axis_fault_log.history[sub - 1] : axis_fault_log.count;
            break;
        case 0x1010:
        case 0x1011:
            result.raw = 1;
            break;
        case 0x607d:
            if (sub > 2)
            {
                return ABORTIDX_SUBINDEX_NOT_EXISTING;
            }
            result.raw = sub ? (UINT32)axis_limits[sub - 1] : 2;
            break;
        case 0x60c2:
            result.raw = !sub ? 2u : sub == 1 ? (UINT32)p->cycle_us / 100u : 0xfcu;
            break;
        default:
#include "axis_values.inc"
            break;
    }
    memcpy(data, &result.raw, size);
    return 0;
}

/* PRE-OP 写。动作类工装命令要求一次性 key，清故障不可经 SDO 直接使能。 */
/**
 * @brief  在 PRE-OP 执行参数写入和工装命令。
 * @param[in] index 对象索引
 * @param[in] sub 子索引
 * @param[in] size 访问字节数
 * @param[in] data 邮箱数据缓冲区
 * @param[in] ca 完整访问标志，本实现不支持
 * @return 成功返回 0，否则返回中止码索引。
 */
static UINT8 write_sdo(UINT16 index, UINT8 sub, UINT32 size, UINT16 MBXMEM *data, UINT8 ca)
{
    if (ca)
    {
        return ABORTIDX_UNSUPPORTED_ACCESS;
    }
    if (nAlStatus != STATE_PREOP || axis_remote || axis_esc_fault)
    {
        return STATE_ABORT;
    }

    union
    {
        UINT32 raw;
        INT32 signed_value;
        float real;
    } v = {0};

    UINT32 expected = 4;
    if (index == 0x1003)
    {
        expected = 1;
    }
    else if (index == 0x2000 || index == 0x2003 || index == 0x6072)
    {
        expected = 2;
    }
    if (size != expected)
    {
        return ABORTIDX_PARAM_LENGTH_ERROR;
    }
    memcpy(&v.raw, data, size);
    if (index == 0x2003 && (v.raw == AXIS_CAL_ABORT || v.raw == AXIS_CANCEL))
    {
        last_op = (UINT16)v.raw;
        return result_code(axis_parameter((AxisOperation)v.raw, 0, NULL));
    }
    if (bsp_pwm_is_enable() || axis_monitor.calibrating || axis_sense.busy)
    {
        return STATE_ABORT;
    }
    switch (index)
    {
        case 0x1003:
            if (sub || v.raw)
            {
                return ABORTIDX_VALUE_EXCEEDED;
            }
            axis_fault_log.count = 0;
            return 0;
        case 0x1010:
        case 0x1011:
            if (sub != 1 || v.raw != (index == 0x1010 ? 0x65766173u : 0x64616f6cu))
            {
                return ABORTIDX_VALUE_EXCEEDED;
            }
            return result_code(axis_parameter(index == 0x1010 ? AXIS_SAVE : AXIS_DEFAULTS, 0, NULL));
        case 0x607d:
            if (!sub || sub > 2)
            {
                return ABORTIDX_SUBINDEX_NOT_EXISTING;
            }
            if ((sub == 1 && v.signed_value >= axis_limits[1]) ||
                (sub == 2 && v.signed_value <= axis_limits[0]))
            {
                return ABORTIDX_VALUE_EXCEEDED;
            }
            axis_limits[sub - 1] = v.signed_value;
            return 0;
        case 0x2000:
            selector = (UINT16)v.raw;
            return 0;
        case 0x2002:
            if (!axis_finite(v.real))
            {
                return ABORTIDX_VALUE_EXCEEDED;
            }
            reference = v.real;
            return 0;
        case 0x2003:
        {
            UINT16 selected = selector;
            if (v.raw < AXIS_APPLY || v.raw > AXIS_USER_ZERO || v.raw == AXIS_READ_DRAFT ||
                v.raw == AXIS_SAVE)
            {
                return ABORTIDX_VALUE_EXCEEDED;
            }
            if (v.raw >= AXIS_CAL_START)
            {
                selector = 0;
                if (selected != AXIS_FIXTURE_KEY)
                {
                    return ABORTIDX_VALUE_EXCEEDED;
                }
            }
            last_op = (UINT16)v.raw;
            return result_code(axis_parameter((AxisOperation)last_op, selected, &reference));
        }
        default:
        {
            UINT16 id = alias_id(index);
            float value;
            if (id)
            {
                value = index == 0x607c ? (float)v.signed_value * 0.0001f : (float)v.raw;
            }
            else if (index >= 0x3000 && index < 0x6000)
            {
                id = index - 0x3000;
                value = v.real;
            }
            else
            {
                return ABORTIDX_READ_ONLY_ENTRY;
            }
            return result_code(axis_parameter(AXIS_WRITE, id, &value));
        }
    }
}

/**
 * @brief  校验成对的 PDO 映射并设置数据长度。
 * @param[out] inputs TxPDO 字节数
 * @param[out] outputs RxPDO 字节数
 * @return 成功返回 0，否则返回 AL 状态码。
 */
UINT16 APPL_GenerateMapping(UINT16 *inputs, UINT16 *outputs)
{
    static const UINT8 rx_size[] = {24, 6, 6, 26}, tx_size[] = {22, 6, 6, 30};
    *inputs = *outputs = 0;
    if (obj1c12[0] != 1 || obj1c12[1] < 0x1600 || obj1c12[1] > 0x1603)
    {
        return ALSTATUSCODE_INVALIDOUTPUTMAPPING;
    }
    unsigned selected = obj1c12[1] - 0x1600;
    if (obj1c13[0] != 1 || obj1c13[1] != 0x1a00 + selected)
    {
        return ALSTATUSCODE_INVALIDINPUTMAPPING;
    }
    mapping = selected;
    *inputs = tx_size[mapping];
    *outputs = rx_size[mapping];
    return 0;
}

void APPL_AckErrorInd(UINT16 state)
{
    (void)state;
}

UINT16 APPL_StartMailboxHandler(void)
{
    selector = 0;
    reference = 0;
    return 0;
}

UINT16 APPL_StopMailboxHandler(void)
{
    selector = 0;
    if (axis_monitor.calibrating)
    {
        axis_parameter(AXIS_CAL_ABORT, 0, NULL);
    }
    return 0;
}

/**
 * @brief  检查采样、同步类型及周期，记录会话配置版本。
 * @param[in] mask SSC 事件掩码指针，本实现不修改。
 * @return 成功返回 0，否则返回 AL 状态码。
 */
UINT16 APPL_StartInputHandler(UINT16 *mask)
{
    (void)mask;
    const AxisParams *p = &axis_config()->p;
    if (axis_esc_fault || !axis_sense.zero_valid || axis_monitor.calibrating || axis_sense.busy ||
        bsp_pwm_is_enable())
    {
        return ALSTATUSCODE_NOVALIDINPUTS;
    }
    session_ns = 0;
    if (!bEscIntEnabled)
    {
        return ALSTATUSCODE_SYNCHRONNOTSUPPORTED;
    }
    if (bDcSyncActive)
    {
        if (sSyncManOutPar.u16SyncType != SYNCTYPE_DCSYNC0 ||
            sSyncManInPar.u16SyncType != SYNCTYPE_DCSYNC0)
        {
            return ALSTATUSCODE_DCINVALIDSYNCCFG;
        }
        HW_EscReadDWord(session_ns, ESC_DC_SYNC0_CYCLETIME_OFFSET);
        if (axis_esc_fault || session_ns != (UINT32)p->cycle_us * 1000u)
        {
            return ALSTATUSCODE_DCSYNC0CYCLETIME;
        }
    }
    else if (p->require_dc || sSyncManOutPar.u16SyncType != SYNCTYPE_SM_SYNCHRON)
    {
        return ALSTATUSCODE_SYNCHRONNOTSUPPORTED;
    }
    session_revision = axis_monitor.revision;
    latched_tx = axis_net_feedback();
    return 0;
}

UINT16 APPL_StopInputHandler(void)
{
    axis_net_leave(0);
    return 0;
}

/**
 * @brief  检查配置版本及输出状态后进入远程控制会话。
 * @return 成功返回 0，否则返回 AL 状态码。
 */
UINT16 APPL_StartOutputHandler(void)
{
    if (axis_monitor.revision != session_revision || !axis_sense.zero_valid ||
        axis_monitor.calibrating || axis_sense.busy || bsp_pwm_is_enable() || axis_esc_fault)
    {
        return ALSTATUSCODE_NOVALIDOUTPUTS;
    }
    axis_net_enter(bDcSyncActive);
    return 0;
}

/**
 * @brief  退出远程控制并锁存停机后的反馈。
 * @return 0 表示已处理。
 */
UINT16 APPL_StopOutputHandler(void)
{
    axis_net_leave(axis_bus.running ? BUS_TIMEOUT : 0);
    latched_tx = axis_net_feedback();
    return 0;
}

/* SSC 在 SM2 新输出事件调用 OutputMapping，DC 模式由 SYNC0 调用 Application。
 * 此处不运行 PID，不写 PWM，也不重放上个周期的目标。 */
static void elapsed(volatile UINT32 *peak, UINT32 start)
{
    UINT32 time = DWT->CYCCNT - start;
    if (time > *peak)
    {
        *peak = time;
    }
}

/**
 * @brief  仅在当前会话有效时解包并暂存主站指令。
 * @param[in] data 主站输出过程映像（RxPDO）
 */
void APPL_OutputMapping(UINT16 *data)
{
    UINT32 start = DWT->CYCCNT;
    const AxisParams *p = &axis_config()->p;
    if (!axis_esc_fault &&
        axis_session_allowed(nAlStatus, bEcatOutputUpdateRunning, bDcSyncActive, p->require_dc,
                             bEscIntEnabled, session_ns, (UINT32)p->cycle_us))
    {
        AxisRx rx = axis_unpack(data, mapping);
        axis_net_receive(rx, start, mapping == LINK_DEBUG);
    }
    elapsed(&axis_bus.peak_pdo_out, start);
}

/**
 * @brief  在同步事件发布目标并锁存反馈，闭环计算留给 ADC 中断。
 */
void APPL_Application(void)
{
    if (!bEcatInputUpdateRunning)
    {
        return;
    }
    if (axis_remote && nAlStatus == STATE_OP && bEcatOutputUpdateRunning && !axis_esc_fault)
    {
        axis_net_cycle(); //将之前接收到的完整控制指令锁存并发布，供 ADC 控制周期使用。
    }
    latched_tx = axis_net_feedback(); //获取当前电机反馈快照，准备发送给主站。
}

/**
 * @brief  打包周期事件中锁存的反馈。
 * @param[out] data 主站输入过程映像（TxPDO）
 */
void APPL_InputMapping(UINT16 *data)
{
    UINT32 start = DWT->CYCCNT;
    axis_pack(data, mapping, latched_tx);
    elapsed(&axis_bus.peak_feedback_age, latched_tx.cycles);
    elapsed(&axis_bus.peak_pdo_in, start);
}

/* 只从前台提交 EMCY，邮箱占用时保留最新事件，完整历史由 1003h 查询。 */
/**
 * @brief  根据故障码更新错误寄存器并发送紧急报文。
 */
static void service_emergency(void)
{
    static UINT32 sent;
    static UINT16 reported;
    UINT16 code = axis_net_feedback().error;
    u16ErrorRegister = code ? 1u : 0u;
    if ((code >> 12) == 2)
    {
        u16ErrorRegister |= 2;
    }
    if ((code >> 12) == 3)
    {
        u16ErrorRegister |= 4;
    }
    if ((code >> 12) == 4 || code == 0xFF14 || code == 0xFF15)
    {
        u16ErrorRegister |= 8;
    }
    if (code == BUS_TIMEOUT || code == BUS_SPI || code == BUS_SYNC)
    {
        u16ErrorRegister |= 0x10;
    }
    if (!bMbxRunning || bSendMbxIsFull || u8MailboxSendReqStored)
    {
        return;
    }
    UINT32 sequence = axis_fault_log.sequence;
    if (sent == sequence && code == reported)
    {
        return;
    }
    TEMCYMESSAGE *message = EMCY_GetEmcyBuffer();
    if (!message)
    {
        return;
    }
    if (sequence - sent > 1)
    {
        axis_bus.emcy_dropped += sequence - sent - 1;
    }
    reported = sent == sequence ? code : axis_fault_log.code;
    message->Emcy.Code = reported;
    message->Emcy.RegData[0] = reported ? (u16ErrorRegister | 1u) : 0;
    message->Emcy.RegData[1] = (UINT16)sequence;
    message->Emcy.RegData[2] = axis_bus.al_code;
    if (EMCY_SendEmergency(message))
    {
        PutInEmptyEmcyQueue(message);
        ++axis_bus.emcy_dropped;
    }
    sent = sequence;
}

/**
 * @brief  初始化 ESC、从站协议栈与紧急报文服务，映射通过后允许调度。
 */
void ecat_Init(void)
{
    if (HW_Init() || axis_esc_fault)
    {
        ++axis_bus.init_errors;
        return;
    }
    MainInit();
    EMCY_Init();
    if (!APPL_GenerateMapping(&nPdInputSize, &nPdOutputSize))
    {
        bRunApplication = TRUE;
    }
}

/**
 * @brief  主循环推进 SSC 并更新通信任务心跳。
 */
void ecat_main(void)
{
    if (bRunApplication && !axis_esc_fault)
    {
        MainLoop();
        axis_supervisor_ethercat();
        service_emergency();
    }
}
#endif
/** @} */
