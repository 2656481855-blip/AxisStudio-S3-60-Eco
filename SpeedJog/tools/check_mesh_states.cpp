// Offline stdin-only checker. No EtherCAT, sockets, startup or enable routines.
#include "jog.hpp"
#include <iostream>
int main(){
    jog::Q q;
    while(std::cin>>q(0)){
        for(int i=1;i<6;++i)if(!(std::cin>>q(i)))return 2;
        std::cout<<(jog::geometry_ok(q)?1:0)<<'\n';
    }
}
