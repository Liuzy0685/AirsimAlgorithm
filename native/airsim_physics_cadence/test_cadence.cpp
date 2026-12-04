#include "PhysicsCadence.hpp"
#include <iostream>
#include <limits>
#define CHECK(c) do {if(!(c)){std::cerr<<"Failed line "<<__LINE__<<"\n";return 1;}} while(false)
int main(){
    using common_utils::PhysicsCadence;
    const uint64_t period=3000000;
    PhysicsCadence normal(period);
    uint64_t now=0;
    for(int i=0;i<100;++i){auto wait=normal.delay_after(now,now+100000,true);CHECK(wait==2900000);now+=100000+wait;}
    PhysicsCadence overrun(period);
    CHECK(overrun.delay_after(0,3500000,true)==0);
    CHECK(overrun.delay_after(3500000,3600000,true)==2400000);
    PhysicsCadence bounded(period);unsigned zeros=0;
    now=0;
    for(int i=0;i<100;++i){auto wait=bounded.delay_after(now,now+4000000,true);CHECK(wait<=period);zeros=wait==0?zeros+1:0;CHECK(zeros<=32);now+=4000000+wait;}
    PhysicsCadence pause(period);
    CHECK(pause.delay_after(0,150000000,true)==0);
    CHECK(pause.delay_after(2000000000,2000000000,false)==period);
    CHECK(pause.delay_after(3000000000,3000100000,true)==2900000);
    CHECK(pause.delay_after(10,5,true)==period);
    CHECK(pause.delay_after(100,200,true)==period-100);
    bool invalid=false;try{PhysicsCadence p(0);}catch(const std::invalid_argument&){invalid=true;}CHECK(invalid);
    invalid=false;try{PhysicsCadence p(period,33);}catch(const std::invalid_argument&){invalid=true;}CHECK(invalid);
    PhysicsCadence overflow(period);
    auto maximum=std::numeric_limits<uint64_t>::max();
    CHECK(overflow.delay_after(maximum-2,maximum-1,true)<=period);
    for(unsigned limit : {1u,8u,16u,32u}) {
        PhysicsCadence candidate(period,limit);uint64_t at=0;unsigned streak=0;
        for(int i=0;i<200;++i){
            auto wait=candidate.delay_after(at,at+4000000,true);
            CHECK(wait<=period);streak=wait==0?streak+1:0;CHECK(streak<=limit);at+=4000000+wait;
        }
    }
    PhysicsCadence model(period);
    uint64_t legacy=0,optimized=0;unsigned steps=340;
    for(unsigned i=0;i<steps;++i){
        uint64_t work=(i%34==33)?150000000:100000;
        legacy+=std::max(period,work);
        auto wait=model.delay_after(optimized,optimized+work,true);
        CHECK(wait<=period);optimized+=work+wait;
    }
    CHECK(optimized<legacy);
    std::cout<<"Virtual physics steps="<<steps<<" unchanged; legacy_wall_ns="<<legacy
             <<" bounded_wall_ns="<<optimized<<"; pause/regression/overflow/burst bounds passed\n";
}
