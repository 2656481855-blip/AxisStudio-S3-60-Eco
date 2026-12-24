#ifndef ESTUN_DRIVE_DIAGNOSTICS_HPP
#define ESTUN_DRIVE_DIAGNOSTICS_HPP
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <chrono>
namespace drive_diag {
struct Sample {
 uint64_t monotonic_ns=0,cycle_gap_ns=0;
 uint32_t working_counter=0,wc_state=0;
 bool power=false,initialized=false,communication=false,finite=false,ready=false;
 uint16_t status[6]{};
 int actual[6]{};
};
struct Event {Sample previous,current;};
class Recorder {
 static constexpr unsigned capacity=256;
 Event ring[capacity];
 std::atomic<unsigned> head{0},tail{0};
 std::atomic<uint64_t> lost{0};
 Sample previous{}; bool have_previous=false;
public:
 static_assert(std::atomic<unsigned>::is_always_lock_free,"queue indices must be lock-free");
 static_assert(std::atomic<uint64_t>::is_always_lock_free,"drop counter must be lock-free");
 // One cyclic producer, one non-real-time consumer. Never wait or perform IO here.
 void record(const Sample& s) {
  if(!have_previous || s.ready!=previous.ready) {
   unsigned h=head.load(std::memory_order_relaxed),next=(h+1)%capacity;
   if(next==tail.load(std::memory_order_acquire))lost.fetch_add(1,std::memory_order_relaxed);
   else {ring[h]=Event{previous,s};head.store(next,std::memory_order_release);}
  }
  previous=s;have_previous=true;
 }
 bool pop(Event& e) {
  unsigned t=tail.load(std::memory_order_relaxed);
  if(t==head.load(std::memory_order_acquire))return false;
  e=ring[t];tail.store((t+1)%capacity,std::memory_order_release);return true;
 }
 uint64_t dropped() const {return lost.load(std::memory_order_relaxed);}
};
inline Recorder& recorder(){static auto* p=new Recorder;return *p;}
inline Sample bus_sample; // Only cyclic thread writes/reads this context.
inline void print_sample(FILE* f,const Sample& s) {
 std::fprintf(f,"{\"monotonic_ns\":%llu,\"cycle_gap_ns\":%llu,\"working_counter\":%u,\"wc_state\":%u,\"power\":%s,\"initialized\":%s,\"communication_ready\":%s,\"finite\":%s,\"ready\":%s,\"status_words\":[",
 (unsigned long long)s.monotonic_ns,(unsigned long long)s.cycle_gap_ns,s.working_counter,s.wc_state,s.power?"true":"false",s.initialized?"true":"false",s.communication?"true":"false",s.finite?"true":"false",s.ready?"true":"false");
 for(int i=0;i<6;++i)std::fprintf(f,"%s%u",i?",":"",s.status[i]);
 std::fprintf(f,"],\"actual_counts\":[");
 for(int i=0;i<6;++i)std::fprintf(f,"%s%d",i?",":"",s.actual[i]);
 std::fprintf(f,"]}");
}
inline void start() {
 auto* queue=&recorder();
 std::thread([queue]{
  FILE* f=std::fopen("../logs/drive_readiness.jsonl","a");
  if(!f){std::perror("DRIVE_DIAG file unavailable");return;}
  for(;;){
   Event e;while(queue->pop(e)){
    std::fprintf(f,"{\"event\":\"drive_readiness_transition\",\"wall_time_ns\":%lld,\"dropped_events\":%llu,\"previous\":",
     (long long)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count(),(unsigned long long)queue->dropped());
    print_sample(f,e.previous);std::fprintf(f,",\"current\":");print_sample(f,e.current);std::fprintf(f,"}\n");std::fflush(f);
   }
   std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
 }).detach();
}
}
#endif
