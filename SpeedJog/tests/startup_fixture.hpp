#pragma once
// Offline tests. No EtherCAT library, hardware driver, socket, or motion thread.
#include "../controller/startup.hpp"
#include "../../AxisJog/jog.hpp"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace startup;

struct ec_master {
    bool link=true,busy=false,bad_id=false,bad_state=false,changing_io=false;
    int count=8,short_read=-1,failed_read=-1,reads=0,io_reads=0;
    unsigned sw=0x0040,cw=0,err=0,reg=0,velocity=0;
    unsigned mode=8,display=8;
    // Per-axis overrides. Preserve the original J6-only sw scalar for users
    // of this fake; fill(states) to simulate a complete retained/faulted arm.
    static constexpr unsigned unset=UINT32_MAX;
    std::array<unsigned,6> states{unset,unset,unset,unset,unset,unset};
    std::array<unsigned,6> controls{unset,unset,unset,unset,unset,unset};
    std::array<unsigned,6> modes{unset,unset,unset,unset,unset,unset};
    std::array<unsigned,6> displays{unset,unset,unset,unset,unset,unset};
    int delta=0;
    Counts q{};
    Outputs io={0xA5,0x33,0,0,0,0,0,0,0xc9,0xe2,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88};
    ec_master(){assert(jog::as_counts(Eigen::Map<const jog::Q>(spec::home),q.data()));}
    unsigned state(unsigned j) const {return states[j]==unset?(j==5?sw:0x40):states[j];}
    unsigned control(unsigned j) const {return controls[j]==unset?cw:controls[j];}
};
extern "C" int ecrt_master(ec_master_t *m,ec_master_info_t *v){
    v->link_up=m->link;v->scan_busy=m->busy;v->slave_count=m->count;return 0;
}
extern "C" int ecrt_master_get_slave(ec_master_t *m,uint16_t p,ec_slave_info_t *v){
    assert(p<8);
    v->position=p;v->vendor_id=0x60a;
    v->product_code=p==0?1:p==7?2:0xed310001;
    if(p==7&&m->bad_id)v->product_code=1;
    v->al_state=p==3&&m->bad_state?EC_AL_STATE_OP:EC_AL_STATE_PREOP;
    return 0;
}
extern "C" int ecrt_master_sdo_upload(ec_master_t *m,uint16_t p,uint16_t idx,uint8_t sub,
                                      uint8_t *to,size_t size,size_t *received,uint32_t *abort_code){
    ++m->reads;
    if(m->failed_read==m->reads){*abort_code=0x06010001;return -1;}
    *received=size-(m->short_read==m->reads);
    if(p==0||p==7){
        size_t offset=99,width=1;
        if(p==7){
            if(idx==0x6200&&sub==1)offset=0;
            if(idx==0x2a00&&sub==0)offset=1;
            if(idx==0x2022&&sub==1)offset=2;
            if(idx==0x2022&&sub==6)offset=3;
            if(idx==0x2022&&sub==7){offset=4;width=4;}
        }else{
            if(idx==0x6200&&sub>=1&&sub<=2)offset=7+sub;
            if(idx==0x6411&&sub>=1&&sub<=4){offset=8+2*sub;width=2;}
        }
        assert(width==size&&offset+width<=18);
        std::memcpy(to,m->io.data()+offset,width);
        if(++m->io_reads>11&&m->changing_io&&offset==8)to[0]^=1;
        return 0;
    }
    assert(p>=1&&p<=6&&!sub);
    uint32_t value=0;
    switch(idx){
        case 0x6041:value=m->state(p-1);assert(size==2);break;
        case 0x6040:value=m->control(p-1);assert(size==2);break;
        case 0x6060:value=m->modes[p-1]==ec_master::unset?m->mode:m->modes[p-1];assert(size==1);break;
        case 0x6061:value=m->displays[p-1]==ec_master::unset?m->display:m->displays[p-1];assert(size==1);break;
        case 0x603f:value=m->err;assert(size==2);break;
        case 0x1001:value=m->reg;assert(size==1);break;
        case 0x606c:value=m->velocity;assert(size==4);break;
        case 0x6064:value=m->q[p-1];assert(size==4);break;
        case 0x607a:value=uint32_t(m->q[p-1])+m->delta;assert(size==4);break;
        default:assert(false);
    }
    for(size_t i=0;i<size;i++)to[i]=value>>(8*i);
    return 0;
}
