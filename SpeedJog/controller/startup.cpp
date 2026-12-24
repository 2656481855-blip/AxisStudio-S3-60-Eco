#include "startup.hpp"
#include "../../AxisJog/jog.hpp"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iterator>

namespace startup {
namespace {
struct Output { unsigned slave,index,sub,size; };
// In registration order: terminal DO, LED, idle RS485, cabinet DO and AO.
// No servo control word, mode, or target is part of this byte sequence.
constexpr Output map[]={
    {7,0x6200,1,1},{7,0x2a00,0,1},{7,0x2022,1,1},{7,0x2022,6,1},{7,0x2022,7,4},
    {0,0x6200,1,1},{0,0x6200,2,1},{0,0x6411,1,2},{0,0x6411,2,2},
    {0,0x6411,3,2},{0,0x6411,4,2}
};
constexpr unsigned bytes(){
    unsigned n=0;
    for(auto field:map)n+=field.size;
    return n;
}
static_assert(bytes()==18);

std::uint64_t monotonic_us(){
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

bool topology(ec_master_t *master,Failure &fail){
    ec_master_info_t m{};
    if(!master||ecrt_master(master,&m)||m.scan_busy||!m.link_up||m.slave_count!=8){
        fail={"master link, scan or slave count"};return false;
    }
    for(unsigned i=0;i<8;++i){
        ec_slave_info_t s{};
        const auto product=i==0?1u:i==7?2u:0xed310001u;
        if(ecrt_master_get_slave(master,i,&s)||s.position!=i||s.alias||
           s.vendor_id!=0x60a||s.product_code!=product||s.error_flag||
           s.al_state!=EC_AL_STATE_PREOP){
            fail={"unexpected device or not in PREOP",i,0,0,s.al_state};return false;
        }
    }
    return true;
}

bool upload(ec_master_t *master,unsigned slave,unsigned index,unsigned sub,
            std::uint8_t *dest,unsigned bytes,Failure &fail){
    std::size_t received=0;
    std::uint32_t abort_code=0;
    if(ecrt_master_sdo_upload(master,slave,index,sub,dest,bytes,&received,&abort_code)
       ||received!=bytes||abort_code){
        fail={"SDO read failed or wrong size",slave,index,sub,abort_code};return false;
    }
    return true;
}

bool read_io(ec_master_t *master,Outputs &io,Failure &fail){
    unsigned offset=0;
    for(auto field:map){
        if(!upload(master,field.slave,field.index,field.sub,io.data()+offset,field.size,fail))
            return false;
        offset+=field.size;
    }
    if(std::any_of(io.begin()+2,io.begin()+8,[](auto v){return v!=0;})){
        fail={"serial transaction active",7,0x2022};return false;
    }
    return true;
}

bool read_pose(ec_master_t *master,Snapshot &sample,Failure &fail){
    auto &q=sample.actual;
    for(unsigned j=0;j<6;++j){
        const unsigned p=j+1;
        auto read=[&](unsigned idx,unsigned width,std::uint32_t &value){
            std::uint8_t b[4]{};
            if(!upload(master,p,idx,0,b,width,fail))return false;
            value=std::uint32_t(b[0])|(std::uint32_t(b[1])<<8)|
                  (std::uint32_t(b[2])<<16)|(std::uint32_t(b[3])<<24);
            return true;
        };
        std::uint32_t sw,cw,err,reg,actual,target,velocity,mode,display;
        if(!read(0x6041,2,sw)||!read(0x603f,2,err)||!read(0x1001,1,reg))return false;
        if(!startable(sw)){
            fail={"drive not in a supported startup state",p,0x6041,0,sw};return false;
        }
        if(!fault(sw)&&(err||reg)){
            fail={"drive fault",p,err?0x603fu:reg?0x1001u:0x6041u,0,err?err:reg?reg:sw};return false;
        }
        if(!read(0x6040,2,cw)||!read(0x6060,1,mode)||!read(0x6061,1,display))return false;
        if(enabled(sw)&&(cw!=0x000f||mode!=8||display!=8)){
            fail={"enabled axis not holding in CSP",p,cw!=15?0x6040u:mode!=8?0x6060u:0x6061u,
                  0,cw!=15?cw:mode!=8?mode:display};return false;
        }
        if(!read(0x606c,4,velocity)||!read(0x6064,4,actual)||!read(0x607a,4,target))return false;
        if(velocity){fail={"nonzero velocity",p,0x606c,0,std::int32_t(velocity)};return false;}
        q[j]=std::int32_t(actual);
        // Disabled/faulted axes discard the old target before enable. An
        // already-enabled axis may be retained only at its aligned standstill.
        if(enabled(sw)&&!aligned(q[j],std::int32_t(target))){
            fail={"target mismatch in counts",p,0x607a,0,std::int64_t(std::int32_t(target))-q[j]};
            return false;
        }
        sample.states[j]=std::uint16_t(sw);
        sample.controls[j]=std::uint16_t(cw);
    }
    if(!jog::geometry_feedback_ok(jog::measured_radians(q.data()))){
        fail={"measured pose outside model"};return false;
    }
    return true;
}
} // namespace

void Failure::report() const{
    std::fprintf(stderr,"Startup refused: %s (slave %u, object 0x%04x:%02x, value %lld / 0x%04llx). No cyclic output.\n",
        reason?reason:"unknown",slave,index,sub,static_cast<long long>(value),
        static_cast<unsigned long long>(value));
}
bool same_output_map(const unsigned *positions,std::size_t count){
    if(!positions||count!=std::size(map))return false;
    unsigned position=84;
    for(unsigned i=0;i<count;++i){
        if(i==5)position=101;
        if(positions[i]!=position)return false;
        position+=map[i].size;
    }
    return true;
}

bool acquire(ec_master_t *master,Snapshot &out,Failure &fail,
             const Snapshot *previous,const Outputs *expected){
    fail={};
    Snapshot current;
    const auto begin=monotonic_us();
    if(previous&&(!previous->sampled_us||begin<previous->sampled_us||
                  begin-previous->sampled_us>3000000)){
        fail={"previous survey expired"};return false;
    }
    if(!topology(master,fail)||!read_io(master,current.io,fail))return false;
    if((expected&&*expected!=current.io)||(previous&&previous->io!=current.io)){
        fail={"peripheral outputs changed"};return false;
    }
    if(!read_pose(master,current,fail))return false;
    if(previous){
        for(unsigned j=0;j<6;++j){
            if((previous->states[j]&0x6f)!=(current.states[j]&0x6f)||
               previous->controls[j]!=current.controls[j]){
                fail={"drive state changed during startup survey",j+1,0x6041,0,current.states[j]};return false;
            }
            if(!aligned(previous->actual[j],current.actual[j])){
                fail={"position changed",j+1,0x6064,0,current.actual[j]};return false;
            }
        }
    }
    Outputs end_io;
    if(!read_io(master,end_io,fail)||!topology(master,fail))return false;
    if(end_io!=current.io){fail={"unstable peripheral outputs"};return false;}
    const auto end=monotonic_us();
    if(end<begin||end-begin>3000000){
        fail={"survey expired"};return false;
    }
    // Timestamp the start of the window, not its end: early axes do not gain
    // artificial freshness while the remaining SDO objects are read.
    current.sampled_us=begin;
    out=current;
    return true;
}
} // namespace startup
