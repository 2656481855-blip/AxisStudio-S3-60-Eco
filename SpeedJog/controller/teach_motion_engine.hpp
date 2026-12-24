#ifndef ESTUN_TEACH_MOTION_ENGINE_HPP
#define ESTUN_TEACH_MOTION_ENGINE_HPP
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <vector>
#include <algorithm>
#include <chrono>

namespace teach {
using Frame=std::array<double,6>;
inline uint64_t monotonic_ns(){return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
static const size_t MAX_FRAMES=90001;
static const double MAX_SPEED=.75;
static const double MAX_ACCEL=.45;
static const double MAX_SPAN=100.0*3.14159265358979323846/180.0;
static const double POSITION_LIMITS[6]={2.5,2.5,2.,2.5,2.5,2.5};
enum Fault:uint32_t {NONE=0,STOP_REQUEST=1,WATCHDOG=2,DRIVES=3,TRACKING=4,CYCLE_GAP=5,INVALID_PLAN=6};
struct Snapshot {
 bool coherent=false; // internal validity only; not serialized on the wire
 uint64_t epoch=0,accepted=0,completed=0,ticks=0,sensor_ns=0;
 uint32_t flags=0,fault=0,index=0,total=0;
 Frame actual{},command{};
};
// RT consumer reads immutable banks. Network producer allocates/fills only a bank
// whose busy flag it owns. No mutex or plan destruction in the cyclic thread.
class MotionEngine {
 struct Bank {std::vector<Frame> frames; uint64_t epoch=0,id=0,owner=0; std::atomic<bool> busy{false};};
 Bank bank_[2];
 std::atomic<int> pending_{-1},active_{-1};
 std::atomic<uint64_t> epoch_{1},owner_{0},lease_{0},accepted_{0},completed_{0},sensor_ns_{0},ticks_{0},seq_{0};
 std::atomic<bool> armed_{false},ready_{false},latched_{true};
 std::atomic<uint32_t> fault_{NONE},index_{0},total_{0};
 std::array<std::atomic<double>,6> actual_,command_;
 Frame held_{};
 bool previous_ready_=false;
 uint64_t last_cycle_=0;
 unsigned tracking_cycles_=0;
 void retire(int index){if(index>=0)bank_[index].busy.store(false,std::memory_order_release);}
 void flush(){retire(active_.exchange(-1));retire(pending_.exchange(-1));index_.store(0);total_.store(0);}
 public:
 MotionEngine(){for(size_t j=0;j<6;++j){actual_[j].store(0);command_[j].store(0);} for(auto& b:bank_)b.frames.reserve(MAX_FRAMES);}
 MotionEngine(const MotionEngine&)=delete;
 void stop(Fault reason=STOP_REQUEST){armed_.store(false);latched_.store(true);fault_.store(reason);epoch_.fetch_add(1);}
 Snapshot snapshot()const {
  Snapshot out;
  for(int attempt=0;attempt<30;++attempt){
   uint64_t before=seq_.load(std::memory_order_acquire);if(before&1)continue;
   out.epoch=epoch_.load();out.accepted=accepted_.load();out.completed=completed_.load();out.ticks=ticks_.load();out.sensor_ns=sensor_ns_.load();
   bool ready=ready_.load();bool armed=armed_.load();bool active=active_.load()>=0||pending_.load()>=0;
   out.flags=(ready?1u:0u)|(armed?2u:0u)|(active?4u:0u)|(latched_.load()?8u:0u);
   out.fault=fault_.load();out.index=index_.load();out.total=total_.load();
   for(size_t j=0;j<6;++j){out.actual[j]=actual_[j].load();out.command[j]=command_[j].load();}
   uint64_t after=seq_.load(std::memory_order_acquire);if(before==after&&!(after&1)){out.coherent=true;return out;}
  }
  out.flags=0;return out; // Never claim readiness if a coherent snapshot is unavailable.
 }
 bool arm(uint64_t owner,uint64_t expected_epoch,uint64_t now){
  Snapshot s=snapshot();
  if(!owner||s.epoch!=expected_epoch||!(s.flags&1)||(s.flags&6)||now<s.sensor_ns||now-s.sensor_ns>100000000)return false;
  if(std::any_of(s.actual.begin(),s.actual.end(),[](double q){return !std::isfinite(q);}))return false;
  for(size_t j=0;j<6;++j)if(std::abs(s.actual[j]-s.command[j])>.005)return false;
  owner_.store(owner);lease_.store(now);fault_.store(NONE);latched_.store(false);armed_.store(true);
  if(epoch_.load()!=expected_epoch){armed_.store(false);latched_.store(true);return false;}
  return true;
 }
 bool io_authorized(uint64_t owner,uint64_t epoch,uint64_t now)const {
  auto s=snapshot();return owner&&owner_.load()==owner&&s.epoch==epoch&&(s.flags&3)==3&&!(s.flags&12)&&now>=s.sensor_ns&&now-s.sensor_ns<=100000000;
 }
 bool heartbeat(uint64_t owner,uint64_t epoch,uint64_t now){
  if(!armed_.load()||owner_.load()!=owner||epoch_.load()!=epoch)return false;
  lease_.store(now);return true;
 }
 bool submit(uint64_t owner,uint64_t epoch,uint64_t id,const std::vector<Frame>& frames,uint64_t now){
  Snapshot s=snapshot();
  if(!id||id==s.accepted||!armed_.load()||owner_.load()!=owner||s.epoch!=epoch||!(s.flags&1)||(s.flags&4)||now<s.sensor_ns||now-s.sensor_ns>100000000)return false;
  if(frames.size()<201||frames.size()>MAX_FRAMES)return false;
  for(size_t j=0;j<6;++j){
   if(std::abs(frames.front()[j]-s.actual[j])>.002||std::abs(frames.front()[j]-s.command[j])>.002)return false;
   for(size_t i=0;i<frames.size();++i){
    double q=frames[i][j];if(!std::isfinite(q)||std::abs(q)>POSITION_LIMITS[j]||std::abs(q-frames.front()[j])>MAX_SPAN+1e-9)return false;
    if(i>0&&std::abs(q-frames[i-1][j])>MAX_SPEED*.001+1e-9)return false;
    if(i>1&&std::abs(q-2*frames[i-1][j]+frames[i-2][j])>MAX_ACCEL*.000001+2e-9)return false;
   }
   if(std::abs(frames[1][j]-frames[0][j])>MAX_ACCEL*.000001+2e-9)return false;
   size_t n=frames.size();if(std::abs(frames[n-1][j]-frames[n-2][j])>MAX_ACCEL*.000001+2e-9)return false;
  }
  int chosen=-1;
  for(int i=0;i<2;++i){bool free=false;if(bank_[i].busy.compare_exchange_strong(free,true)){chosen=i;break;}}
  if(chosen<0)return false;
  Bank& b=bank_[chosen];b.frames=frames;b.owner=owner;b.epoch=epoch;b.id=id;
  if(!armed_.load()||epoch_.load()!=epoch){retire(chosen);return false;}
  int none=-1;if(!pending_.compare_exchange_strong(none,chosen)){retire(chosen);return false;}
  // A concurrent stop after publication is caught by epoch matching in the consumer.
  return true;
 }
 // Single cyclic-thread caller. Returns true only when targets may be written.
 bool tick(const Frame& measured,bool drives_ready,uint64_t now,Frame& target){
  seq_.fetch_add(1,std::memory_order_acq_rel);
  ticks_.fetch_add(1);sensor_ns_.store(now);
  bool finite=true;for(size_t j=0;j<6;++j){if(!std::isfinite(measured[j]))finite=false;actual_[j].store(measured[j]);}
  bool ready=drives_ready&&finite;
  if(ready&&!previous_ready_){held_=measured;flush();armed_.store(false);latched_.store(true);}
  if(!ready&&previous_ready_)stop(DRIVES);
  if(armed_.load()){
   uint64_t lease=lease_.load();
   // now was sampled by the cyclic thread before an overlapping ARM/heartbeat
   // may publish a slightly later lease. This is not a backwards clock or expiry.
   if(now>=lease&&now-lease>500000000)stop(WATCHDOG);
   else if(last_cycle_&&now-last_cycle_>20000000)stop(CYCLE_GAP);
  }
  if(!ready||!armed_.load())flush();
  if(ready&&armed_.load()){
   int active=active_.load();
   if(active<0){
    int next=pending_.exchange(-1);
    if(next>=0){
     Bank& b=bank_[next];
     if(b.epoch!=epoch_.load()||b.owner!=owner_.load()||!armed_.load())retire(next);
     else {active=next;active_.store(next);index_.store(0);total_.store(uint32_t(b.frames.size()));accepted_.store(b.id);}
    }
   }
   active=active_.load();
   if(active>=0){
    Bank& b=bank_[active];uint32_t i=index_.load();
    if(b.epoch!=epoch_.load()||!armed_.load()){flush();}
    else {
     held_=b.frames[i];index_.store(i+1);
     if(i+1==b.frames.size()){completed_.store(b.id);active_.store(-1);retire(active);}
    }
   }
   bool tracking=false;for(size_t j=0;j<6;++j)if(std::abs(measured[j]-held_[j])>.05)tracking=true;
   tracking_cycles_=tracking?tracking_cycles_+1:0;
   if(tracking_cycles_>50){stop(TRACKING);flush();}
  }else tracking_cycles_=0;
  ready_.store(ready);previous_ready_=ready;last_cycle_=now;
  for(size_t j=0;j<6;++j)command_[j].store(held_[j]);
  target=held_;
  seq_.fetch_add(1,std::memory_order_release);
  return ready;
 }
};
}
#endif
