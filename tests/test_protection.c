#include "axis_protection.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned code(float t,const AxisNtcParams *p)
{
    float r=p->r25*expf(p->beta*(1/(273.15f+t)-1/298.15f));
    unsigned a=(unsigned)(4095*r/(p->series+r)+.5f);
    return p->high_side ? 4095-a : a;
}
int main(int argc,char **argv)
{
    (void)argv;
    AxisParams p;
    AxisConfig c;
    axis_defaults(&p,1);
    assert(axis_prepare(&c,&p,1)==AXIS_OK);
    AxisNtcParams n=p.ntc[0];
    float r,t;
    assert(axis_ntc_convert(&n,0,&r,&t)==NTC_SHORT && isnan(t));
    assert(axis_ntc_convert(&n,4095,&r,&t)==NTC_OPEN);
    assert(axis_ntc_convert(&n,65535,&r,&t)==NTC_RANGE);
    n.high_side=1;
    n.offset=2;
    assert(axis_ntc_convert(&n,0,&r,&t)==NTC_OPEN);
    assert(axis_ntc_convert(&n,4095,&r,&t)==NTC_SHORT);
    assert(axis_ntc_convert(&n,2048,&r,&t)==NTC_OK && fabsf(t-27)<.1f && fabsf(r-10000)<10);
    n=p.ntc[0]; n.tau_ms=0;
    AxisTemperature m={0};
    unsigned ms=0;
#define TEMP(x) axis_temperature_update(&m,&n,code(x,&n),ms+=10,10,0)
    TEMP(25); TEMP(25); TEMP(95); TEMP(25);
    assert(m.celsius<26 && m.rejected && !m.hot);
    for (int i=0;i<7;++i) TEMP(62);
    assert(m.warning);
    TEMP(59); TEMP(59); assert(m.warning);
    TEMP(55); TEMP(55); assert(!m.warning);
    TEMP(90); TEMP(90); assert(!m.hot);
    for (int i=0;i<5;++i) TEMP(90);
    assert(m.hot && !m.fraction);
    TEMP(65); TEMP(65); assert(m.hot);
    TEMP(40); TEMP(40); assert(!m.hot && m.peak>89);
    axis_temperature_update(&m,&n,0,ms,10,NTC_DMA);
    assert(!m.fraction && m.status==NTC_DMA);
    AxisProtection s={.fraction=1};
    AxisSenseMonitor v={.zero={2048,2048,2048},.raw={2048,2048,2048,1000},
        .zero_valid=1,.bus_valid=1,.bus_raw_v=12};
    assert(!axis_electrical(&s,&p.protect,&v,0));
    v.amps[0]=2; v.bus_raw_v=20; v.raw[1]=0;
    uint32_t e=axis_electrical(&s,&p.protect,&v,0);
    assert((e&PF_BIT(PF_CURRENT)) && (e&PF_BIT(PF_HIGH)) && (e&PF_BIT(PF_SAMPLE)));
    v.amps[0]=.4f; v.bus_raw_v=6;
    for (int i=0;i<25;++i) e=axis_electrical(&s,&p.protect,&v,0);
    assert((e&PF_BIT(PF_SUM)) && (e&PF_BIT(PF_LOW)));
    v.bus_valid=0; v.zero[1]=0;
    e=axis_electrical(&s,&p.protect,&v,0);
    assert((e&PF_BIT(PF_BUS)) && (e&PF_BIT(PF_OFFSET)));
    AxisFault f={0};
    AxisIncident event={.ia=2,.stamp=17};
    assert(axis_fault_capture(&f,PF_BIT(PF_LOAD),&event));
    event.ia=0;
    assert(axis_fault_capture(&f,e,&event));
    assert(f.first==0x2350 && f.highest==0xff10 && f.origin.ia==2 && f.latest.ia==0 && f.latest.causes==e && f.head==2);
    f.active=e;
    axis_fault_clear(&f,~0u); assert(f.latched==e);
    f.active=0; axis_fault_clear(&f,~0u); assert(!f.latched);
    AxisLoad x={.powered=1,.mean_square=.25f,.mode=AXIS_POSITION,.error_deg=10};
    for (int i=0;i<600;++i) assert(!axis_load_step(&s,&c,x,.5f));
    assert(s.allowed_a<=.301f);
    x.moving_position=1;
    for (int i=0;i<500;++i) e=axis_load_step(&s,&c,x,1);
    assert(e&PF_BIT(PF_STALL));
    x.mode=AXIS_TORQUE; x.mean_square=.49f;
    for (int i=0;i<110;++i) e=axis_load_step(&s,&c,x,1);
    assert((e&PF_BIT(PF_SUSTAINED)) && !(e&PF_BIT(PF_STALL)));
    x.mean_square=.36f;
    for (int i=0;i<3100;++i) e=axis_load_step(&s,&c,x,1);
    assert(e&PF_BIT(PF_LOAD));
    x.powered=0;
    for (int i=0;i<30000;++i) e=axis_load_step(&s,&c,x,1);
    assert(!e && s.heat<.35f);
    AxisHealth h={0};
    AxisHeartbeats b={0};
    for (int i=0;i<20;++i) { ++b.adc; ++b.temperature; e=axis_watch_check(&h,b,10,0,0,0); }
    assert(e==WD_MAIN);
    axis_watch_check(&h,b,10,1,1,0);
    assert(axis_watch_check(&h,b,10,1,1,1)&WD_FOC);
    AxisState servo={0};
    AxisCommand cmd={.enabled=1,.mode=AXIS_SPEED,.supervised=1,.iq_cap=.08f,.current_cap=.08f,.rpm=500,.bias_nm=.002f};
    for (int i=0;i<3000;++i) axis_drive(&servo,&c,cmd,(AxisSample){.bus_v=12});
    assert(servo.active && fabsf(servo.applied_iq)<=.08f && fabsf(servo.loops.speed.integral)<=.08f);
    cmd.mode=AXIS_TORQUE;cmd.torque_nm=1;
    axis_drive(&servo,&c,cmd,(AxisSample){.bus_v=12});
    assert(fabsf(servo.applied_iq)<=.08f);
    p.ntc[0].warn_c=80;
    assert(axis_prepare(&c,&p,1)==AXIS_LIMIT);
    if (argc==1) {puts("Temperature / fast trips / I2t / stall / PID / health / history: PASS");return 0;}
    m=(AxisTemperature){0};
    AxisTemperature d={0};
    s=(AxisProtection){.fraction=1};
    int latch=0;
    for(int i=0;i<30000;++i) {
        if(i%10==0) {
            float target=30+65*fmaxf(0,1-fabsf(i-7000.f)/7000);
            axis_temperature_update(&m,&c.p.ntc[0],code(target+2*sinf(i*.12f),&n),i,10,0);
            axis_temperature_update(&d,&c.p.ntc[1],code(50+30*fmaxf(0,1-fabsf(i-4500.f)/3000),&n),i,10,0);
        }
        x.powered=i<4000; x.mean_square=.36f;
        axis_load_step(&s,&c,x,fminf(m.fraction,d.fraction));
        if(m.hot) latch=1;
        if(i==15000 && !m.hot) latch=0;
        if(i%20==0) printf("%d,%g,%g,%g,%u,%g,%g,%g,%g,%g,%d,%d,%g,%g\n",i,m.raw_c,m.celsius,m.ohms,m.adc,m.fraction,d.fraction,s.fraction,s.allowed_a,s.heat,m.hot,latch,latch?0:s.allowed_nm,m.warning*1.0);
    }
}
