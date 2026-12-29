/* 模拟 SSC 状态、计时器和板级输入输出，调用实际应用回调。 */
#define AXIS_SSC_TEST
#include "../Middlewares/Third_Party/EtherCAT/src/cia402appl.c"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static UINT8 write_value(UINT16 idx,UINT8 sub,UINT32 raw,UINT32 size)
{
    UINT16 data[2];
    memcpy(data,&raw,4);
    return write_sdo(idx,sub,size,data,0);
}

static float read_real(UINT16 idx)
{
    UINT16 data[2];
    float result;
    assert(!read_sdo(idx,0,4,data,0));
    memcpy(&result,data,4);
    return result;
}

static void mailbox(void)
{
    nAlStatus=STATE_PREOP;
    assert(!APPL_StartMailboxHandler());
    unsigned count=0;
    for (TOBJECT *o=ApplicationObjDic;o->index!=0xffff;++o) {
        if (count) assert(o[-1].index<o->index);
        ++count;
        if (o->index>=0x3000 && o->index<0x6000) {
            float value;
            assert(axis_get(&axis_config()->p,o->index-0x3000,&value)==AXIS_OK);
            assert(value==read_real(o->index));
        }
    }
    assert(count>300);
    assert(write_value(0x2003,0,AXIS_CAL_START,2));
    assert(write_value(0x1010,1,0,4));
    assert(write_value(0x607d,1,INT32_MAX,4));
    assert(write_value(0x3200,0,0x7fc00000,4));
    assert(write_value(0x3320,0,0,2)==ABORTIDX_PARAM_LENGTH_ERROR);
    float kp=read_real(0x3064);
    assert(!write_value(0x3064,0,0x3f800000,4));
    assert(!write_value(0x2000,0,100,2));
    assert(read_real(0x3064)==kp && read_real(0x2001)==1.0f);
    assert(!write_value(0x2003,0,AXIS_DISCARD,2));
    assert(!write_value(0x6076,0,250,4));
    assert(!write_value(0x2003,0,AXIS_APPLY,2));
    assert(read_real(0x3324)==250);
    assert(!write_value(0x1010,1,0x65766173,4));
    assert(!write_value(0x1011,1,0x64616f6c,4));
    assert(!write_value(0x2003,0,AXIS_DISCARD,2));
    nAlStatus=STATE_OP;
    assert(write_value(0x6076,0,200,4)==STATE_ABORT);
}

static void control(void)
{
    AxisConfig cfg=*axis_config();
    for (int state=1;state<=8;state*=2) {
        assert(axis_session_allowed(state,1,1,1,1,1000000,1000)==(state==8));
    }
    assert(!axis_session_allowed(8,1,1,0,1,250000,1000));
    assert(!axis_session_allowed(8,1,0,1,1,0,1000));
    assert(!axis_session_allowed(8,0,1,1,1,1000000,1000));
    assert(axis_session_allowed(8,1,0,0,1,0,1000));
    AxisDrive d={0};
    AxisMeasurement fb={10,0,0,0,1,1};
    AxisRx r={.mode=LINK_CSP,.position=100000,.control=15};
#define STEP(input) axis_link_step(&d,&cfg,fb,input,0,-2000000,2000000)
#define WORD(x) do { r.control=(x); STEP(&r); } while (0)
    STEP(&r);
    assert(d.state==DRIVE_DISABLED);
    WORD(6); assert(d.state==DRIVE_READY);
    WORD(7); assert(d.state==DRIVE_ON);
    WORD(15); assert(d.output.enabled && d.state==DRIVE_ENABLED);
    assert((axis_feedback_pdo(&d,&cfg,fb).status&0x6f)==0x27);
    r.position+=10000;
    STEP(&r);
    assert(d.output.degrees>10 && d.output.degrees<11);
    for (int i=1;i<cfg.cycle_ticks;++i) STEP(NULL);
    assert(d.output.degrees==11);
    WORD(0x10f); assert(d.halt && d.output.mode==AXIS_SPEED);
    WORD(7); assert(!d.output.enabled);
    r.mode=LINK_CSV;
    r.velocity=INT32_MAX;
    r.velocity_offset=1;
    WORD(15); assert(d.limited && d.output.rpm>0 && d.output.rpm<1);
    r.mode=LINK_CST;
    STEP(&r); assert(!d.output.enabled && d.state==DRIVE_REACTION && d.error==BUS_DATA);
    WORD(15); assert(d.state==DRIVE_FAULT);
    WORD(0x8f); WORD(0x80); assert(d.error);
    WORD(0); WORD(128); assert(!d.error && !d.output.enabled);
    r.torque=1000;
    WORD(6); WORD(7); WORD(15);
    assert(d.output.torque_nm>0 && d.output.torque_nm<=d.target.torque_nm);
    fb.iq=0.25f/cfg.p.kt;
    assert(axis_feedback_pdo(&d,&cfg,fb).torque==1000);
    fb.rpm=10;
    WORD(2); assert(d.state==DRIVE_QUICK && d.output.rpm<10);
    fb.rpm=0;
    fb.iq=0;
    for (unsigned n=0;n<200 && d.output.enabled;++n) WORD(15);
    assert(!d.output.enabled && d.state==DRIVE_DISABLED);
    cfg.torque_per_unit=0;
    WORD(6); WORD(7); WORD(15); assert(d.error==BUS_CONFIG);
    WORD(128);
    r.mode=LINK_CSP; fb.homed=0;
    WORD(6); WORD(7); WORD(15); assert(d.error==BUS_POSITION);
    WORD(128);
    fb.homed=1;
    r.position=100000;
    WORD(6); WORD(7); WORD(15);
    fb.degrees=-100;
    for (int i=0;i<10000 && !d.error;++i) STEP(&r);
    assert(d.error==BUS_FOLLOW);
    WORD(128);
    fb.degrees=10; fb.rpm=cfg.p.encoder.overspeed+1;
    WORD(6); WORD(7); WORD(15); assert(d.error==BUS_SPEED);
    fb.rpm=0;
    cfg.torque_per_unit=0.00001f;
    WORD(128);
    fb.iq=2*cfg.torque_per_unit*cfg.p.torque_limit/cfg.p.kt;
    WORD(6); WORD(7); WORD(15);
    for (int i=0;i<120;++i) STEP(&r);
    assert(d.error==BUS_TORQUE);
    assert(axis_i32(2147483648.f)==INT32_MAX && axis_i32(-3e10f)==INT32_MIN);
    assert(axis_i16(1e6f)==INT16_MAX && axis_i16(NAN)==0);
    r.position=INT32_MAX; r.position_offset=10;
    AxisCommand cmd;
    assert(!axis_translate(r,&cfg,INT32_MIN,INT32_MAX,0,&cmd));
#undef WORD
#undef STEP
}

static void network(void)
{
    UINT16 w[16]={6,0,0x8000,0xffff,0xffff,9,0xfff0,1,0,2,0,3,4};
    AxisRx rx=axis_unpack(w,LINK_DEBUG);
    assert(rx.position==INT32_MIN && rx.velocity==-1 && rx.torque==-16);
    assert(rx.position_offset==1 && rx.velocity_offset==2 && rx.torque_offset==3 && rx.sequence==4);
    AxisTx tx={.position=INT32_MAX,.velocity=-1,.mode=10,.error=0x7300,.iq_ma=-2,.cycles=0xffff0001};
    axis_pack(w,3,tx);
    assert(w[2]==0x7fff && w[4]==0xffff && w[7]==0x7300 && w[14]==65534 && w[13]==65535);
    ecat_Init();
    for (int i=3;i>=0;--i) {
        obj1c12[1]=0x1600+i;
        obj1c13[1]=0x1a00+i;
        assert(!APPL_GenerateMapping(&nPdInputSize,&nPdOutputSize));
        assert(nPdOutputSize==(i==3 ? 26 : i==0 ? 24 : 6));
        ++obj1c13[1];
        assert(APPL_GenerateMapping(&nPdInputSize,&nPdOutputSize));
    }
    obj1c13[1]=0x1a00;
    assert(!APPL_GenerateMapping(&nPdInputSize,&nPdOutputSize));
    assert(APPL_StartInputHandler(NULL));
    bEscIntEnabled=bDcSyncActive=1;
    axis_sense.zero_valid=1;
    sSyncManInPar.u16SyncType=sSyncManOutPar.u16SyncType=2;
    period=500000; assert(APPL_StartInputHandler(NULL));
    axis_sense.zero_valid=0;
    period=1000000; assert(APPL_StartInputHandler(NULL));
    axis_sense.zero_valid=1;
    assert(!APPL_StartInputHandler(NULL));
    bEcatInputUpdateRunning=1;
    nAlStatus=4; APPL_OutputMapping(w); APPL_Application(); assert(!axis_remote);
    assert(!APPL_StartOutputHandler());
    nAlStatus=8; bEcatOutputUpdateRunning=1;
    w[0]=6;
    APPL_OutputMapping(w);
    assert(!axis_bus.valid_frames);
    axis_net_sync(170000);
    APPL_Application(); axis_net_sample();
    assert(axis_bus.valid_frames==1);
    APPL_Application(); axis_net_sample();
    assert(axis_bus.valid_frames==1 && axis_bus.missed_sync==1);
    for (int i=0;i<3;++i) axis_net_sync(axis_bus.last_sync+300000);
    axis_net_sample();
    assert(axis_net_feedback().error==BUS_SYNC && axis_bus.jitter_events==3);
    bMbxRunning=1; ecat_main();
    assert(sent_message.Emcy.Code==BUS_SYNC && u16ErrorRegister==0x11);
    APPL_StopOutputHandler(); assert(!axis_remote && !bsp_pwm_is_enable());
    assert(!APPL_StartOutputHandler());
    assert(axis_net_feedback().error==BUS_SYNC);
    w[0]=0; APPL_OutputMapping(w); APPL_Application(); axis_net_sample();
    w[0]=128; APPL_OutputMapping(w); APPL_Application(); axis_net_sample();
    assert(!axis_net_feedback().error);
    axis_monitor.samples+=axis_config()->timeout_ticks;
    axis_net_sample(); assert(axis_bus.lost_dc==1 && axis_net_feedback().error==BUS_SYNC);
    APPL_StopOutputHandler();
    axis_net_init();
    axis_net_enter(0);
    for (int i=0;i<axis_config()->timeout_ticks;++i) axis_net_sample();
    assert(axis_bus.timeouts==1 && axis_net_feedback().error==BUS_TIMEOUT);
    APPL_StopOutputHandler();
    axis_net_init();
    axis_net_enter(0);
    for (uint32_t n=0;n<4;++n) {
        axis_net_receive(rx,n*170000,1);
        axis_net_cycle();
        axis_net_sample();
    }
    assert(axis_net_feedback().error==BUS_DATA && axis_bus.valid_frames==1);
    APPL_StopOutputHandler();
    APPL_StopInputHandler();
    APPL_StopMailboxHandler();
}

void test_protocol(void)
{
    mailbox();
    control();
    network();
    puts("CoE / ESM callbacks / CiA402 / PDO / DC / watchdog: PASS");
}

/* 使用真实的前台 EMCY 封装，模拟邮箱先忙再空闲。 */
void test_temperature_emcy(void)
{
    bMbxRunning=1;
    bSendMbxIsFull=1;
    sent_message.Emcy.Code=0;
    service_emergency();
    assert(!sent_message.Emcy.Code && u16ErrorRegister==9);
    bSendMbxIsFull=0;
    service_emergency();
    assert(sent_message.Emcy.Code==0x4310 && sent_message.Emcy.RegData[0]==9);
    puts("Thermal fault / 1001 / EMCY mailbox retry: PASS");
}
