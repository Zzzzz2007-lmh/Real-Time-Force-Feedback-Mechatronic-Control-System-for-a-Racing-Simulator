#include "odrive_ascii.hpp"
#include <cstdlib>
#include <iostream>

void check(bool condition,const char* message) {
    if(!condition) {std::cerr<<"FAIL: "<<message<<'\n';std::exit(1);}
    std::cout<<"PASS: "<<message<<'\n';
}
bool near(double a,double b) { return std::abs(a-b)<1e-9; }
int main() {
    using namespace ffb;
    Config c; c.gain=1; c.full_scale=2; c.torque_limit=2;
    c.slew=1000;c.cutoff_hz=0;
    TorqueEngine e(c); WheelSample w{0,0,true};
    auto result=e.update({1,true,true},w,.01);
    check(near(result.command,1),"scale raw 1 / full scale 2 to 1 N m");
    check(near(e.update({8,true,true},w,.01).command,2),"positive saturation");
    check(near(e.update({-8,true,true},w,.01).command,-2),"negative saturation");
    check(e.update({1,true,false},w,.01).command==0,"stale input zero immediately");
    check(e.update({1,false,true},w,.01).command==0,"paused game zero immediately");
    check(e.update({1,true,true},{},.01).status==Status::no_wheel,"invalid feedback zero");
    check(e.update({1,true,true},w,.11).status==Status::late,"late iteration trips");
    check(e.update({1,true,true},{0,c.max_speed+1,true},.01).status==Status::over_speed,
          "overspeed trips");
    check(e.update({1,true,true},{c.half_travel,0,true},.01).status==Status::travel_limit,
          "travel limit trips");
    check(e.update({NAN,true,true},w,.01).status==Status::invalid,"NaN rejected");
    c.slew=10; TorqueEngine slow(c);
    check(near(slow.update({2,true,true},w,.01).command,.1),"slew bounded per dt");
    check(slow.update({2,true,false},w,.01).command==0,"fault bypasses slew");
    check(near(slow.update({2,true,true},w,.01).command,.1),"recovery resets previous force");
    c.slew=1000; c.damping=.4; c.soft_k=2; c.soft_c=.2;
    TorqueEngine effects(c);
    auto damper=effects.update({0,true,true},{0,2,true},.01);
    check(near(damper.command,-.8),"damping opposes positive motion");
    double start=c.half_travel-c.soft_zone;
    auto pos=effects.update({0,true,true},{start+.1,.5,true},.01);
    auto neg=effects.update({0,true,true},{-start-.1,-.5,true},.01);
    check(near(pos.soft_stop,-.3) && near(neg.soft_stop,.3),"soft stop symmetric and inward");
    c.game_sign=-1; c.damping=0; c.cutoff_hz=0;
    TorqueEngine reverse(c);
    check(near(reverse.update({1,true,true},w,.01).command,-1),"game sign configurable");
    c.game_sign=1; c.cutoff_hz=20; TorqueEngine filtered(c);
    auto f=filtered.update({2,true,true},w,.01);
    check(near(f.filtered,1-std::exp(-2*pi*20*.01)),"low-pass coefficient");
    auto sample=parse_feedback("1.25 -0.5",1);
    check(sample.valid && near(sample.angle,pi/2) && near(sample.speed,-pi),"feedback turns -> rad");
    check(!parse_feedback("1 2 unexpected",0).valid && !parse_feedback("nan 1",0).valid,
          "malformed feedback rejected");
    check(torque_command(-.125)=="c 0 -0.125000\n","ASCII command uses N m and newline");
    PacketFreshness age; auto t=Clock::now(); using namespace std::chrono_literals;
    check(!age.observe(10,t,100ms),"initial packet not fresh");
    check(age.observe(11,t+10ms,100ms),"packet change establishes freshness");
    check(age.observe(11,t+90ms,100ms),"recent repeated sample permitted");
    check(!age.observe(11,t+111ms,100ms),"unchanged packet expires");
    age.reset();check(!age.observe(44,t+120ms,100ms),"reconnect must establish new freshness");
    c.full_scale=0;
    bool rejected=false;try{TorqueEngine bad(c);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"invalid configuration rejected");
    std::cout<<"All tests passed.\n";
}
