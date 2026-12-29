/**
 * @file   lan9252_pram.inc
 * @brief  LAN9252 过程 RAM 分批传输
 */
/**
 * @brief  轮询过程数据通道的空闲状态或可传输字数。
 * @param[in] reg  命令寄存器
 * @param[in] idle  非零时等待空闲
 * @return 空闲返回 1，传输时返回可用字数，失败返回 0。
 * @note   读写 FIFO 共用同一套对齐逻辑。每轮重新读取可用 DWORD 数，限制在
 *       别名地址窗口内。首尾不对齐的字节由地址/长度寄存器屏蔽。
 */
static int fifo_ready(uint16_t reg, int idle)
{
    for (unsigned n = 0; n < 32 && !axis_esc_fault; ++n)
    {
        uint32_t status = SPIReadDWord(reg);
        if (idle)
        {
            if (!(status & PRAM_RW_BUSY_32B))
            {
                return 1;
            }
        }
        else if (status & IS_PRAM_SPACE_AVBL_MASK)
        {
            unsigned words = (status >> 8) & PRAM_SPACE_AVBL_COUNT_MASK;
            if (words)
            {
                return words > 7 ? 7 : (int)words;
            }
        }
    }
    ++axis_bus.fifo_errors;
    axis_esc_fault = 1;
    return 0;
}

/**
 * @brief  按 FIFO 容量分批访问过程数据 RAM。
 * @param[in,out] bytes  缓冲区
 * @param[in] address  地址
 * @param[in] length  字节数
 * @param[in] writing  非零表示写
 * @note   传输指定区间，异常由 axis_esc_fault 指示。
 */
static void pram(uint8_t *bytes, uint16_t address, uint16_t length, int writing)
{
    uint16_t command = writing ? PRAM_WRITE_CMD_REG : PRAM_READ_CMD_REG;
    uint16_t descriptor = writing ? PRAM_WRITE_ADDR_LEN_REG : PRAM_READ_ADDR_LEN_REG;
    if (!length || axis_esc_fault)
    {
        return;
    }
    if (address < 0x1000 || (uint32_t)address + length > 0x2000)
    {
        ++axis_bus.fifo_errors;
        axis_esc_fault = 1;
        return;
    }
    SPIWriteDWord(command, PRAM_RW_ABORT_MASK);
    if (!fifo_ready(command, 1))
    {
        return;
    }
    SPIWriteDWord(descriptor, address | ((uint32_t)length << 16));
    SPIWriteDWord(command, PRAM_RW_BUSY_32B);
    unsigned skip = address & 3;
    while (length && !axis_esc_fault)
    {
        int words = fifo_ready(command, 0);
        if (!words)
        {
            return;
        }
        LAN9252_CS_LOW();
        SPIWriteByte(writing ? CMD_SERIAL_WRITE : CMD_FAST_READ);
        SPISendAddr(writing ? PRAM_WRITE_FIFO_REG : PRAM_READ_FIFO_REG);
        if (!writing)
        {
            SPIWriteByte(CMD_FAST_READ_DUMMY);
        }
        for (int w = 0; w < words && length && !axis_esc_fault; ++w)
        {
            uint32_t word = writing ? 0 : SPIReadBurstMode();
            for (unsigned i = skip; i < 4 && length; ++i)
            {
                if (writing)
                {
                    word |= (uint32_t)*bytes << (8 * i);
                }
                else
                {
                    *bytes = (uint8_t)(word >> (8 * i));
                }
                ++bytes;
                --length;
            }
            skip = 0;
            if (writing)
            {
                SPIWriteBurstMode(word);
            }
        }
        LAN9252_CS_HIGH();
    }
    if (!axis_esc_fault)
    {
        (void)fifo_ready(command, 1);
    }
}
