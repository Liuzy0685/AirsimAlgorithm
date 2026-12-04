#include "common/Common.hpp"
#include <random>
#include <iostream>
using namespace msr::airlib;
int main() {
    std::mt19937 random(20261204);
    std::uniform_real_distribution<float> unit(-1.f,1.f);
    unsigned checked=0;
    for(unsigned scan=0;scan<10000;++scan) {
        Pose sensor(Vector3r(unit(random)*2,unit(random)*2,unit(random)*2),
            VectorMath::toQuaternion(unit(random)*3.14f,unit(random)*3.14f,unit(random)*3.14f));
        Pose vehicle(Vector3r(unit(random)*500,unit(random)*500,unit(random)*500),
            VectorMath::toQuaternion(unit(random)*3.14f,unit(random)*3.14f,unit(random)*3.14f));
        const Vector3r scan_start=VectorMath::add(sensor,vehicle).position;
        const Pose scan_pose=sensor+vehicle;
        for(unsigned ray=0;ray<32;++ray) {
            Vector3r original_start=VectorMath::add(sensor,vehicle).position;
            Vector3r hit(unit(random)*500,unit(random)*500,unit(random)*500);
            Vector3r original_point=VectorMath::transformToBodyFrame(hit,sensor+vehicle,true);
            Vector3r cached_point=VectorMath::transformToBodyFrame(hit,scan_pose,true);
            if (!(original_start.array()==scan_start.array()).all()
                || !(original_point.array()==cached_point.array()).all()) {
                std::cerr << "Mismatch scan=" << scan << " ray=" << ray << '\n';return 1;
            }
            ++checked;
        }
    }
    std::cout << "Exact float output comparisons passed: " << checked << '\n';
}
