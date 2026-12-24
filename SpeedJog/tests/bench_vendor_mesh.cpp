// Offline collision and cycle-cost measurement only. No devices or sockets.
#include "jog.hpp"
#include <chrono>
#include <iostream>
#include <vector>
#include <algorithm>
int main(){
    const jog::Q start=(jog::Q()<<1.69297549183,.98217913292,-.05102883014,-.03549727696,1.46208742314,.13582920918).finished();
    const jog::Q goal=(jog::Q()<<-.92196585053,-1.21756945322,.32607555760,.08022627005,-1.44331172640,-1.62011050637).finished();
    std::vector<double> times;unsigned invalid=0;
    for(int cycle=0;cycle<20;++cycle)for(int i=0;i<=100;++i){
        const jog::Q q=start+(goal-start)*(double(i)/100.);
        const auto t=std::chrono::steady_clock::now();
        if(!jog::geometry_ok(q))++invalid;
        times.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-t).count());
    }
    std::sort(times.begin(),times.end());
    std::cout<<"{\"checks\":"<<times.size()<<",\"invalid\":"<<invalid
             <<",\"p50_us\":"<<times[times.size()/2]<<",\"p99_us\":"<<times[times.size()*99/100]
             <<",\"max_us\":"<<times.back()<<"}\n";
}
