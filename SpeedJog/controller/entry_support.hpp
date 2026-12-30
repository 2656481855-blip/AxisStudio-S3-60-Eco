#pragma once
#include <atomic>
#include <cstdint>
#include "startup.hpp"
extern std::atomic<bool> teach_parameters_ready;
const startup::Outputs *speed_expected_io();
void speed_startup_progress(startup::Phase phase,startup::Issue issue);
// RT only: publish the first runtime feedback failure to the non-RT writer.
void speed_startup_feedback(const startup::FeedbackDiagnostic &sample);
void speed_idle_gap(std::uint64_t sample,unsigned wc);
void speed_late_frame();
class StartupEndpoints {
    struct Bound {const char *path=nullptr; std::uint64_t device=0,inode=0;};
    Bound owned[4]{};
    unsigned size=0;
public:
    bool record(const char *path);
    ~StartupEndpoints();
};
extern "C" uint64_t axis_clock_us(void);
// 0: informational exit; 1: explicit hardware start; -1: rejected arguments.
int speed_entry(int argc,char **argv);
uint32_t speed_operator_uid();
void speed_status_writer();
