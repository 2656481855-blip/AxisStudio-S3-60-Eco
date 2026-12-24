#ifndef ESTUN_TEACH_CONTROLLER_HPP
#define ESTUN_TEACH_CONTROLLER_HPP
#include "teach_motion_engine.hpp"
#include "general_6s.h"
extern teach::MotionEngine teach_engine;
extern std::atomic<bool> teach_parameters_ready;
bool teach_cycle(General_6S* robot,const int actual[6],const uint16_t states[6],bool communication_ready,int targets[6]);
#endif
