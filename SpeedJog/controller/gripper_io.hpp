#ifndef ESTUN_TASKB_GRIPPER_IO_HPP
#define ESTUN_TASKB_GRIPPER_IO_HPP
#include "teach_motion_engine.hpp"
#include <atomic>
namespace taskb {
struct IOState { uint32_t enabled=0,flags=0,mask=3,terminal=0,msc=0,output=0,error=0; uint64_t sensor=0,accepted=0,applied=0; };
class GripperIO {
 std::atomic<bool> enabled_{false};
 std::atomic<int> queue_{0};
 uint64_t owner_=0,epoch_=0,id_=0,expires_=0;
 uint32_t value_=0,mask_=0;
 std::atomic<uint64_t> sensor_{0},accepted_{0},applied_{0};
 std::atomic<uint32_t> terminal_{0},msc_{0},output_{0},error_{0};
 public:
 void enable(){enabled_.store(true);}
 IOState state(const teach::MotionEngine& engine)const {
  IOState s; s.enabled=enabled_.load();s.flags=engine.snapshot().flags;
  s.sensor=sensor_.load(std::memory_order_acquire);s.accepted=accepted_.load();s.applied=applied_.load();
  s.terminal=terminal_.load();s.msc=msc_.load();s.output=output_.load();s.error=error_.load();return s;
 }
 bool submit(teach::MotionEngine& engine,uint64_t owner,uint64_t epoch,uint64_t id,uint32_t mask,uint32_t value,uint32_t ttl_ms,uint64_t now){
  if(!enabled_.load()||!id||id==accepted_.load()||mask!=3||value>3||ttl_ms<10||ttl_ms>500||!engine.io_authorized(owner,epoch,now))return false;
  int empty=0;if(!queue_.compare_exchange_strong(empty,1))return false;
  owner_=owner;epoch_=epoch;id_=id;mask_=mask;value_=value;expires_=now+uint64_t(ttl_ms)*1000000;
  error_.store(0);accepted_.store(id);queue_.store(2,std::memory_order_release);return true;
 }
 bool tick(teach::MotionEngine& engine,uint8_t current,uint8_t terminal,uint8_t msc,bool ready,uint64_t now,uint8_t& next){
  terminal_.store(terminal);msc_.store(msc);output_.store(current);
  bool write=false;int pending=2;
  if(queue_.compare_exchange_strong(pending,3,std::memory_order_acquire)){
   if(enabled_.load()&&ready&&now<=expires_&&engine.io_authorized(owner_,epoch_,now)){
    next=uint8_t((current&~mask_)|(value_&mask_));output_.store(next);applied_.store(id_);write=true;
   }else error_.store(1);
   queue_.store(0,std::memory_order_release);
  }
  sensor_.store(ready?now:0,std::memory_order_release);return write;
 }
};
}
extern taskb::GripperIO taskb_io;
#endif
