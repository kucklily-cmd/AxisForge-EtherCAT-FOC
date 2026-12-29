/* 只模拟 SSC 接口，直接调用应用回调，不模拟整个协议栈。 */
#include <stdint.h>
#include <stddef.h>
typedef uint8_t UINT8;
typedef uint16_t UINT16;
typedef uint32_t UINT32;
typedef int32_t INT32;
typedef unsigned char UCHAR;
#define OBJMEM
#define MBXMEM
#define OBJCONST const
#define TRUE 1
enum { DEFTYPE_UNSIGNED8,DEFTYPE_INTEGER8,DEFTYPE_UNSIGNED16,DEFTYPE_INTEGER16,
       DEFTYPE_UNSIGNED32,DEFTYPE_INTEGER32,DEFTYPE_REAL32,DEFTYPE_RECORD,DEFTYPE_PDOMAPPING };
enum { OBJCODE_VAR=7, OBJCODE_ARR, OBJCODE_REC };
enum { ACCESS_READ=7,ACCESS_WRITE_PREOP=8,OBJACCESS_RXPDOMAPPING=64,OBJACCESS_TXPDOMAPPING=128 };
enum { ABORTIDX_UNSUPPORTED_ACCESS=5,ABORTIDX_READ_ONLY_ENTRY=7,ABORTIDX_PARAM_LENGTH_ERROR=14,
       ABORTIDX_SUBINDEX_NOT_EXISTING=17,ABORTIDX_VALUE_EXCEEDED=18,
       ABORTIDX_DATA_CANNOT_BE_READ_OR_STORED=24,ABORTIDX_IN_THIS_STATE_DATA_CANNOT_BE_READ_OR_STORED=26 };
enum { ALSTATUSCODE_INVALIDOUTPUTMAPPING=0x25, ALSTATUSCODE_INVALIDINPUTMAPPING=0x24,
       ALSTATUSCODE_NOVALIDINPUTS=0x18, ALSTATUSCODE_NOVALIDOUTPUTS=0x19,
       ALSTATUSCODE_DCINVALIDSYNCCFG=0x30, ALSTATUSCODE_DCSYNC0CYCLETIME=0x36,
       ALSTATUSCODE_SYNCHRONNOTSUPPORTED=0x28 };
enum { STATE_PREOP=2,STATE_OP=8,SYNCTYPE_SM_SYNCHRON=1,SYNCTYPE_DCSYNC0=2 };
typedef struct { UINT16 type,bits,flags; } TSDOINFOENTRYDESC;
typedef UINT8 (*Handler)(UINT16,UINT8,UINT32,UINT16 *,UINT8);
typedef struct {
    void *next,*prev;
    UINT16 index;
    UINT16 type[2];
    const TSDOINFOENTRYDESC *desc;
    const UCHAR *name;
    void *var;
    Handler read,write;
    UINT16 flags;
} TOBJECT;
typedef struct { struct { UINT16 Code,RegData[3]; } Emcy; } TEMCYMESSAGE;
static struct { unsigned u16SyncType; } sSyncManOutPar,sSyncManInPar;
static int bEcatInputUpdateRunning,bEcatOutputUpdateRunning,bEscIntEnabled,bDcSyncActive;
static UINT16 nAlStatus,nPdInputSize,nPdOutputSize;
static int bRunApplication,bMbxRunning,bSendMbxIsFull,u8MailboxSendReqStored;
static UINT32 period;
UINT16 u16ErrorRegister;
static TEMCYMESSAGE sent_message;
#define HW_EscReadDWord(data,addr) ((data)=period)
#define HW_Init() 0
#define MainLoop() ((void)0)
#define MainInit() ((void)0)
#define EMCY_Init() ((void)0)
#define EMCY_GetEmcyBuffer() (&sent_message)
#define EMCY_SendEmergency(msg) 0
#define PutInEmptyEmcyQueue(msg) ((void)(msg))
