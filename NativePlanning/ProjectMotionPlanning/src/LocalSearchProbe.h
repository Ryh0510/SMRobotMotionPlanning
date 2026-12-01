#pragma once
#include <NativePlanning/ProjectMotionPlanning/ExternalTrajectoryEvaluation.h>
#include <stdexcept>
// Native-only capability used by the serial, frozen-scene search worker.
// GUI and final validators never set active and cannot consume these results.
namespace rws_native_planning::local_search_probe {
struct Context {
    bool reuse=true,early=false;
    std::vector<double> risks,q;
    std::vector<std::string> keys;
    std::map<std::string,robottrajectory::JointTrajectory> passed;
    std::map<std::string,std::pair<robottrajectory::JointTrajectory,std::vector<std::string>>> failed;
    struct Witness {double time; std::vector<double> q; std::string reason;};
    std::map<std::string,Witness> rejected;
    long long hits=0,checks=0,samples=0;
    std::size_t edge=0;
    double time=0;
    std::string reason;
};
inline thread_local Context* active=nullptr;
struct Scope {
    explicit Scope(Context& value){if(active)throw std::runtime_error("Nested local probe");active=&value;}
    ~Scope(){active=nullptr;}
};
}
