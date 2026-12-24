// Offline only. Uses the very same Program::append/finish as the deployed receiver.
#include "program.hpp"
#include <iostream>
#include <memory>
int main(){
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
