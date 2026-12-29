/* 按字节模拟 LAN9252 地址、长度描述符及 32 位 FIFO 别名。 */
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#define PRAM_READ_CMD_REG 0x30c
#define PRAM_WRITE_CMD_REG 0x314
#define PRAM_READ_ADDR_LEN_REG 0x308
#define PRAM_WRITE_ADDR_LEN_REG 0x310
#define PRAM_RW_ABORT_MASK 0x40000000u
#define PRAM_RW_BUSY_32B 0x80000000u
#define PRAM_SPACE_AVBL_COUNT_MASK 31
#define IS_PRAM_SPACE_AVBL_MASK 1
#define CMD_SERIAL_WRITE 2
#define CMD_FAST_READ 11
#define CMD_FAST_READ_DUMMY 0
#define PRAM_READ_FIFO_REG 4
#define PRAM_WRITE_FIFO_REG 32
#define LAN9252_CS_LOW() do { bursts++; transferred=0; } while(0)
#define LAN9252_CS_HIGH() assert(transferred && transferred<=advertised && transferred<=7)
#define SPISendAddr(addr) ((void)(addr))
#define SPIWriteByte(byte) ((void)(byte))
static struct {unsigned fifo_errors;} axis_bus;
static unsigned axis_esc_fault, active, stuck, first,last,cursor,bursts,transferred,advertised;
static uint8_t ram[8192];
static void SPIWriteDWord(uint16_t reg,uint32_t val)
{
    if (reg==0x308 || reg==0x310) {
        first=val&0xffff;
        last=first+(val>>16);
        cursor=first&~3;
    } else active=(val==PRAM_RW_BUSY_32B);
}
static uint32_t SPIReadDWord(uint16_t reg)
{
    (void)reg;
    if (!active) return 0;
    advertised=(bursts%3==0 ? 1 : 16);
    return PRAM_RW_BUSY_32B | (stuck ? 0 : ((advertised<<8)|1));
}
static uint32_t exchange_word(uint32_t v,int writing)
{
    uint32_t out=0;
    ++transferred;
    for (int i=0;i<4;++i,++cursor) {
        if (cursor>=first && cursor<last) {
            out|=(uint32_t)ram[cursor]<<(8*i);
            if (writing) ram[cursor]=(uint8_t)(v>>(8*i));
        }
    }
    if (cursor>=last) active=0;
    return out;
}
#define SPIWriteBurstMode(x) ((void)exchange_word(x,1))
#define SPIReadBurstMode() exchange_word(0,0)
#include "../Bsp/src/lan9252_pram.inc"

int main(void)
{
    for (unsigned skip=0;skip<4;++skip) {
        for (unsigned n=1;n<=256;++n) {
            uint8_t src[256],dest[256]={0};
            for (unsigned i=0;i<n;++i) src[i]=(uint8_t)(i+skip+1);
            memset(ram,0x55,sizeof(ram));
            uint16_t addr=0x1200+skip;
            pram(src,addr,n,1);
            pram(dest,addr,n,0);
            assert(!axis_esc_fault && !memcmp(src,dest,n));
            assert(ram[addr-1]==0x55 && ram[addr+n]==0x55);
        }
    }
    stuck=1;
    pram(ram,0x1200,16,0);
    assert(axis_esc_fault && axis_bus.fifo_errors==1);
    puts("PRAM aligned / unaligned / FIFO flow control / timeout: PASS");
    return 0;
}
