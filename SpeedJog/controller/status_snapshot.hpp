#ifndef ESTUN_STATUS_SNAPSHOT_HPP
#define ESTUN_STATUS_SNAPSHOT_HPP
#include "teach_motion_engine.hpp"
#include <chrono>
#include <thread>
namespace teach {
// Called only by the non-real-time socket response path. The cyclic writer
// never waits for this reader. An exhausted read is still invalid/fail-closed.
template<class Engine, class Clock, class Pause>
Snapshot status_snapshot_with(Engine const& engine, Clock clock, Pause pause,
                              uint64_t budget_ns=2000000) {
 const uint64_t begin=clock();
 while (true) {
  Snapshot out=engine.snapshot();
  if (out.coherent) return out;
  const uint64_t now=clock();
  if (now<begin || now-begin>=budget_ns) return out;
  pause();
 }
}
inline Snapshot status_snapshot(MotionEngine const& engine) {
 return status_snapshot_with(engine, []{return monotonic_ns();},
  []{std::this_thread::sleep_for(std::chrono::microseconds(50));});
}
inline uint32_t status_reply_code(uint32_t operation_code, Snapshot const& out) {
 // Preserve operation failures. Code 7 explicitly reports snapshot failure;
 // the existing Python protocol rejects all nonzero codes.
 return operation_code ? operation_code : (out.coherent ? 0u : 7u);
}
}
#endif
