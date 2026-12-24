#define main planner_command_main
#include "../tools/program_planner.cpp"
#undef main
#include <cassert>
#include <cstdio>
void check_curve(const Curve& curve){
    const double duration=all.back().t;
    for(std::size_t i=1;i<all.size();++i){const auto&a=all[i-1];const auto&b=all[i];double h=b.t-a.t;
        for(int j=0;j<=10;++j){double u=j/10.;Q q=hermite(a,b,u);Pose p=tcp(q),want=curve.at(smooth((a.t+u*h)/duration));
            assert((p.p-want.p).norm()<.0001);assert(angle(p.r,want.r)<.000872665);assert(geometry_ok(q));}
    }
    assert(all.front().v.isZero(0)&&all.back().v.isZero(0));
}
int main(){
    const Q home=Eigen::Map<const Q>(spec::home);Q goal=home;goal(0)+=.05;
    all={{0.,home,Q::Zero(),0}};append(home,goal,nullptr,5,0);
    assert(peak(all.back().q-goal)<1e-12);
    Curve line{tcp(home),tcp(goal)};
    all={{0.,home,Q::Zero(),0}};append(home,goal,&line,10,0);check_curve(line);
    const Pose base=tcp(home);Pose via=base,end=base;via.p+=P(.002,.003,0);end.p+=P(.006,0,0);
    Q middle=inverse(via,home),last=inverse(end,middle);auto arcs=circle(base,via,end);
    all={{0.,home,Q::Zero(),0}};append(home,middle,&arcs.first,10,0);check_curve(arcs.first);
    all={{0.,middle,Q::Zero(),0}};append(middle,last,&arcs.second,10,0);check_curve(arcs.second);
    bool rejected=false;try{circle(base,base,base);}catch(const std::exception&){rejected=true;}assert(rejected);
    Pose unreachable=base;unreachable.p.x()+=5;rejected=false;try{inverse(unreachable,home);}catch(const std::exception&){rejected=true;}assert(rejected);
    std::puts("MoveJ, MoveL, MoveC geometry, zero endpoints and invalid path tests passed");
}
