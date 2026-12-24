#pragma once
#include <cstdint>
int speed_reset_prepare(std::uint32_t operator_uid);
void speed_reset_run(int listener,std::uint32_t operator_uid);
