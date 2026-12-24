// Offline MoveJ preflight. Only the same geometry model as the controller is linked.
#include "jog.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>

int main(int argc, char** argv) {
    if(argc!=13&&argc!=16)return 64;
    jog::P tool;
    jog::Q start,goal;
    for(int i=0;i<argc-1;++i){
        const char* first=argv[i+1];
        const char* last=first+std::strlen(first);
        double value;
        const auto parsed=std::from_chars(first,last,value);
        if(parsed.ec!=std::errc{}||parsed.ptr!=last||!std::isfinite(value))return 64;
        if(i<12)(i<6?start:goal)(i%6)=value;
        else tool(i-12)=value;
    }
    jog::ToolScope scope(argc==16?tool.data():nullptr);
    // Check both endpoints first; this also bounds the subdivision count.
    if(!jog::geometry_ok(start))return 2;
    if(!jog::geometry_ok(goal))return 3;
    const jog::Q delta=goal-start;
    constexpr double spacing=.0005; // maximum angular step per joint, radians
    const int count=std::max(1,int(std::ceil(delta.cwiseAbs().maxCoeff()/spacing)));
    for(int i=1;i<count;++i){
        if(!jog::geometry_ok(start+delta*(double(i)/count)))return 4;
    }
    std::puts("OK");
    return 0;
}
