/**
 * @file   bsp_spi_lan9252.c
 * @brief  LAN9252 的 SPI3 寄存器访问
 */
#include "bsp.h"
#include "spi.h"
#include "ecat_def.h"

#define Dummy_Byte 0xFF
#include "axis_board.h"
#include <string.h>

/**
 * @brief  在单字节时间预算内轮询 SPI3 状态。
 * @param[in] flag  掩码
 * @param[in] value  期望值
 * @param[in] start  本字节起始周期数
 * @return 就绪返回 1，异常或超时则锁存故障并返回 0。
 * @note   EXTI 中不用系统滴答计时。每个阶段最多轮询 128 次，收发共用 60 μs，含 ADC 抢占时间。
 */
static int esc_wait(uint32_t flag, uint32_t value, uint32_t start)
{
    for (unsigned i = 0; i < 128; ++i)
    {
        uint32_t status = SPI3->SR;
        if (status & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE))
        {
            break;
        }
        if (DWT->CYCCNT - start >= TIMER1_CLK_MHz * 60u)
        {
            break;
        }
        if ((status & flag) == value)
        {
            return 1;
        }
    }
    axis_esc_fault = 1;
    ++axis_bus.spi_errors;
    LAN9252_CS_HIGH();
    /* 丢弃半包并清 OVR。不得在半个 CSR/PRAM 事务中自动重发。 */
    SPI3->CR1 &= ~SPI_CR1_SPE;
    for (unsigned n = 0; n < 4 && (SPI3->SR & SPI_SR_RXNE); ++n)
    {
        (void)*(volatile uint8_t *)&SPI3->DR;
    }
    (void)SPI3->SR;
    return 0;
}

/**
 * @brief  在 SPI3 上全双工交换一个字节。
 * @param[in] value  待发字节
 * @return 返回接收值，失败返回 0 并置 axis_esc_fault。
 */
static uint8_t exchange(uint8_t value)
{
    if (axis_esc_fault)
    {
        return 0;
    }
    uint32_t start = DWT->CYCCNT;
    SPI3->CR1 |= SPI_CR1_SPE;
    if (!esc_wait(SPI_SR_TXE, SPI_SR_TXE, start))
    {
        return 0;
    }
    *(volatile uint8_t *)&SPI3->DR = value;
    if (!esc_wait(SPI_SR_RXNE, SPI_SR_RXNE, start))
    {
        return 0;
    }
    uint8_t data = *(volatile uint8_t *)&SPI3->DR;
    return esc_wait(SPI_SR_BSY, 0, start) ? data : 0;
}

/**
 * @brief  向 LAN9252 发送一个字节。
 * @param[in] data  待发字节
 * @note   丢弃同时收到的字节，异常由 axis_esc_fault 指示。
 */
void SPIWriteByte(uint8_t data)
{
    (void)exchange(data);
}

/**
 * @brief  发送占位字节以产生接收时钟。
 * @return 返回接收字节，故障时返回 0。
 */
uint8_t SPIReadByte(void)
{
    return exchange(Dummy_Byte);
}

/**
 * @brief  通过快速读命令访问 LAN9252 直接寄存器。
 * @param[in] Address  寄存器地址
 * @return 返回低字节在前拼成的 32 位值。
 */
uint32_t SPIReadDWord(uint16_t Address)
{
    UINT32_VAL dwResult;
    UINT16_VAL wAddr;

    wAddr.Val = Address;

    LAN9252_CS_LOW();

    SPIWriteByte(CMD_FAST_READ);

    SPIWriteByte(wAddr.byte.HB);
    SPIWriteByte(wAddr.byte.LB);

    SPIWriteByte(CMD_FAST_READ_DUMMY);

    dwResult.byte.LB = SPIReadByte();
    dwResult.byte.HB = SPIReadByte();
    dwResult.byte.UB = SPIReadByte();
    dwResult.byte.MB = SPIReadByte();

    LAN9252_CS_HIGH();

    return dwResult.Val;
}

/**
 * @brief  通过串行写命令访问 LAN9252 直接寄存器。
 * @param[in] Address  寄存器地址
 * @param[in] Val   32 位数据
 * @note   向目标地址依次发送四个字节。
 */
void SPIWriteDWord(uint16_t Address, uint32_t Val)
{
    UINT32_VAL dwData;
    UINT16_VAL wAddr;

    wAddr.Val = Address;
    dwData.Val = Val;

    LAN9252_CS_LOW();

    SPIWriteByte(CMD_SERIAL_WRITE);

    SPIWriteByte(wAddr.byte.HB);
    SPIWriteByte(wAddr.byte.LB);

    SPIWriteByte(dwData.byte.LB);
    SPIWriteByte(dwData.byte.HB);
    SPIWriteByte(dwData.byte.UB);
    SPIWriteByte(dwData.byte.MB);

    LAN9252_CS_HIGH();
}

/**
 * @brief  在已选中设备的事务中发送地址。
 * @param[in] Address   16 位地址
 * @note   先发高字节，再发低字节。
 */
void SPISendAddr(uint16_t Address)
{
    UINT16_VAL wAddr;

    wAddr.Val = Address;

    SPIWriteByte(wAddr.byte.HB);
    SPIWriteByte(wAddr.byte.LB);
}

/**
 * @brief  在突发读事务中接收四字节。
 * @return 返回按小端序拼接的 32 位数据。
 */
UINT32 SPIReadBurstMode()
{
    UINT32_VAL dwResult;

    dwResult.byte.LB = SPIReadByte();
    dwResult.byte.HB = SPIReadByte();
    dwResult.byte.UB = SPIReadByte();
    dwResult.byte.MB = SPIReadByte();
    return dwResult.Val;
}

/**
 * @brief  在突发写事务中发送四字节。
 * @param[in] Val  待发的 32 位数据
 * @note   按小端序写入当前事务。
 */
void SPIWriteBurstMode(uint32_t Val)
{
    UINT32_VAL dwData;
    dwData.Val = Val;

    SPIWriteByte(dwData.byte.LB);
    SPIWriteByte(dwData.byte.HB);
    SPIWriteByte(dwData.byte.UB);
    SPIWriteByte(dwData.byte.MB);
}

/**
 * @brief  经 CSR 间接读取 ESC 寄存器。
 * @param[out] ReadBuffer  接收缓冲区
 * @param[in] Address  地址
 * @param[in] Count  字节数（1～4）
 * @note   数据写入 ReadBuffer，异常时置 axis_esc_fault。
 */
void SPIReadRegUsingCSR(uint8_t *ReadBuffer, uint16_t Address, uint8_t Count)
{
    if (!Count || Count > 4u)
    {
        axis_esc_fault = 1;
        return;
    }
    memset(ReadBuffer, 0, Count);
    unsigned attempts = 0;
    UINT32_VAL param32_1 = {0};
    UINT8 i = 0;
    UINT16_VAL wAddr;
    wAddr.Val = Address;

    /* 命令字从低到高依次放地址低字节、高字节、长度和读写命令。 */
    param32_1.v[0] = wAddr.byte.LB;
    param32_1.v[1] = wAddr.byte.HB;
    param32_1.v[2] = Count;
    param32_1.v[3] = ESC_READ_BYTE;

    SPIWriteDWord(ESC_CSR_CMD_REG, param32_1.Val);

    do
    {
        if (axis_esc_fault || ++attempts > 32u)
        {
            ++axis_bus.csr_errors;
            axis_esc_fault = 1;
            return;
        }
        param32_1.Val = SPIReadDWord(ESC_CSR_CMD_REG);

    } while (param32_1.v[3] & ESC_CSR_BUSY);

    param32_1.Val = SPIReadDWord(ESC_CSR_DATA_REG);

    for (i = 0; i < Count; i++)
    {
        ReadBuffer[i] = param32_1.v[i];
    }

    return;
}

/**
 * @brief  经 CSR 间接写入 ESC 寄存器。
 * @param[in] WriteBuffer  源数据
 * @param[in] Address  地址
 * @param[in] Count  字节数（1～4）
 * @note   提交写命令，异常时置 axis_esc_fault。
 */
void SPIWriteRegUsingCSR(uint8_t *WriteBuffer, uint16_t Address, uint8_t Count)
{
    if (!Count || Count > 4u)
    {
        axis_esc_fault = 1;
        return;
    }
    unsigned attempts = 0;
    UINT32_VAL param32_1 = {0};
    UINT8 i = 0;
    UINT16_VAL wAddr;

    for (i = 0; i < Count; i++)
    {
        param32_1.v[i] = WriteBuffer[i];
    }

    /* 写操作先装载数据再提交命令，读操作则等忙位清零后取数据。 */
    SPIWriteDWord(ESC_CSR_DATA_REG, param32_1.Val);

    wAddr.Val = Address;

    param32_1.v[0] = wAddr.byte.LB;
    param32_1.v[1] = wAddr.byte.HB;
    param32_1.v[2] = Count;
    param32_1.v[3] = ESC_WRITE_BYTE;

    SPIWriteDWord(0x304, param32_1.Val);
    do
    {
        if (axis_esc_fault || ++attempts > 32u)
        {
            ++axis_bus.csr_errors;
            axis_esc_fault = 1;
            return;
        }
        param32_1.Val = SPIReadDWord(0x304);

    } while (param32_1.v[3] & ESC_CSR_BUSY);

    return;
}

#include "lan9252_pram.inc"

/**
 * @brief  从过程数据 RAM 读取指定区间。
 * @param[out] data  传输缓冲区
 * @param[in] address  起始地址
 * @param[in] length  字节数
 * @note   将读取结果写入 data。
 */
void SPIReadPDRamRegister(uint8_t *data, uint16_t address, uint16_t length)
{
    pram(data, address, length, 0);
}

/**
 * @brief  向过程数据 RAM 写入指定区间。
 * @param[in] data  源数据
 * @param[in] address  起始地址
 * @param[in] length  字节数
 * @note   通过写 FIFO 发送数据。
 */
void SPIWritePDRamRegister(uint8_t *data, uint16_t address, uint16_t length)
{
    pram(data, address, length, 1);
}

/**
 * @brief  按 ESC 地址选择 CSR 或过程数据 RAM 访问。
 * @param[in,out] data  缓冲区
 * @param[in] address  地址
 * @param[in] length  字节数
 * @param[in] writing  非零表示写
 * @note   读失败时清零缓冲区，更新 SPI3 耗时峰值。
 */
static void transfer(uint8_t *data, uint16_t address, uint16_t length, int writing)
{
    uint32_t start = DWT->CYCCNT;
    if (address >= 0x1000)
    {
        pram(data, address, length, writing);
    }
    else if (length > 4 || !length || (length == 3) || (address & (length - 1)))
    {
        ++axis_bus.csr_errors;
        axis_esc_fault = 1;
    }
    else if (writing)
    {
        SPIWriteRegUsingCSR(data, address, (uint8_t)length);
    }
    else
    {
        SPIReadRegUsingCSR(data, address, (uint8_t)length);
    }
    if (!writing && axis_esc_fault)
    {
        memset(data, 0, length);
    }
    uint32_t cycles = DWT->CYCCNT - start;
    if (cycles > axis_bus.peak_spi3)
    {
        axis_bus.peak_spi3 = cycles;
    }
}

/**
 * @brief  为协议栈提供统一的 ESC 读入口。
 * @param[out] data  传输缓冲区
 * @param[in] address  起始地址
 * @param[in] length  字节数
 * @note   写入 data，失败时清零并锁存故障。
 */
void SPIReadDRegister(uint8_t *data, uint16_t address, uint16_t length)
{
    transfer(data, address, length, 0);
}

/**
 * @brief  为协议栈提供统一的 ESC 写入口。
 * @param[in] data  源数据
 * @param[in] address  地址
 * @param[in] length  字节数
 * @note   写入目标区，失败时锁存故障。
 */
void SPIWriteRegister(uint8_t *data, uint16_t address, uint16_t length)
{
    transfer(data, address, length, 1);
}

/**
 * @brief  由 CSR 读取 ESC 标识寄存器。
 * @return 返回地址 0x0E02 处的两字节标识。
 */
unsigned long LAN9252_ReadID(void)
{
    UINT8 Temp[10] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    SPIReadRegUsingCSR(Temp, 0x0e02, 2);
    return (Temp[0] | ((UINT32)Temp[1] << 8) | ((UINT32)Temp[2] << 16) | ((UINT32)Temp[3] << 24));
}

/**
 * @brief  上电检查字节序、就绪位和芯片标识。
 * @note   重试耗尽或访问失败时置 axis_esc_fault。
 */
void bsp_lan9252_test(void)
{
    for (unsigned retry = 0; retry < 32 && !axis_esc_fault; ++retry)
    {
        if (SPIReadDWord(0x64) == 0x87654321u && (SPIReadDWord(0x74) & (1u << 27)) &&
            (SPIReadDWord(0x50) >> 16) == 0x9252u && LAN9252_ReadID() == 0x9252u)
        {
            return;
        }
    }
    axis_esc_fault = 1;
}
