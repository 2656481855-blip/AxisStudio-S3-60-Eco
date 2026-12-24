// Independent inspection utility. No reservation, PDO setup, write or controller.
#include "../controller/startup.hpp"
#include <cstdio>
#include <cstring>

int main(int argc,char **argv){
    if(argc!=2||std::strcmp(argv[1],"--read-only"))return 64;
    auto *m=ecrt_open_master(0);
    if(!m)return 69;
    startup::Snapshot a,b;
    startup::Failure why;
    const bool ok=startup::acquire(m,a,why)&&startup::acquire(m,b,why,&a);
    ecrt_release_master(m);
    if(!ok){why.report();return 3;}
    std::puts("Read-only survey completed. No servo request, no output. This is not a safety permit.");
    return 0;
}
