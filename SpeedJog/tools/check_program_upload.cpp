// Offline only. Uses the very same Program::append/finish as the deployed receiver.
#include "program.hpp"
#include <iostream>
#include <memory>
#include <iomanip>
#include <string>
#include <cmath>
#ifdef AXIS_CALIBRATED_FRAME
#include "robot_frame.hpp"
#endif
int main(int argc,char** argv){
    const bool probe=argc==2 && std::string(argv[1])=="--probe";
    const bool custom=argc==2 && std::string(argv[1])=="--tool";
    if(argc!=1&&!probe&&!custom)return 64;
    jog::P tool;
    if(custom||probe){
        for(int i=0;i<3;++i)if(!(std::cin>>tool(i))||!std::isfinite(tool(i)))return 64;
    }
    if(probe){
        jog::Q q;
        for(int i=0;i<6;++i)if(!(std::cin>>q(i))||!std::isfinite(q(i)))return 64;
        const auto physical=jog::tcp(q);
        jog::ToolScope selected(tool.data());
        const auto tcp=jog::tcp(q);
        std::cout<<std::setprecision(17)<<"{\"offsets_rad\":[";
        for(int i=0;i<6;++i){
            if(i)std::cout<<",";
#ifdef AXIS_CALIBRATED_FRAME
            std::cout<<robot_frame::rad[i];
#else
            std::cout<<"0";
#endif
        }
        auto print=[](const jog::P& p){std::cout<<"["<<p(0)<<","<<p(1)<<","<<p(2)<<"]";};
        std::cout<<"],\"physical_m\":";print(physical.p);
        std::cout<<",\"tcp_m\":";print(tcp.p);
        std::cout<<",\"geometry\":"<<(jog::geometry_ok(q)?"true":"false")<<"}\n";
        return 0;
    }
    jog::ToolScope selected(custom?tool.data():nullptr);
    unsigned count=0;
    if(!(std::cin>>count)||count<2||count>jog::Program::maximum_nodes)return 64;
    auto program=std::make_unique<jog::Program>(1,count);
    for(unsigned i=0;i<count;++i){
        jog::ProgramNode n;
        if(!(std::cin>>n.t))return 64;
        for(int j=0;j<6;++j)if(!(std::cin>>n.q(j)))return 64;
        for(int j=0;j<6;++j)if(!(std::cin>>n.v(j)))return 64;
        if(!program->append(n)){
            std::cout<<"{\"valid\":false,\"index\":"<<i<<",\"time_us\":"<<n.t
                     <<",\"geometry\":"<<(jog::geometry_ok(n.q)?"true":"false")<<"}\n";
            return 2;
        }
    }
    if(!program->finish()){std::cout<<"{\"valid\":false,\"finish\":false}\n";return 3;}
    std::cout<<"{\"valid\":true,\"nodes\":"<<count<<"}\n";
}
