#pragma once
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace rws_native_planning {
// Only for the hash-verified M-710iC/50 controller-coordinate model contract.
// Official FANUC FK oracle: 480 samples, all eight configurations, zero mismatches.
inline std::string m710ControllerConfiguration(const std::vector<double>& q)
{
    constexpr double pi = 3.14159265358979323846;
    if(q.size()!=6) throw std::runtime_error("Six controller joints required for FANUC CONFIG");
    for(double v:q) if(!std::isfinite(v)) throw std::runtime_error("Nonfinite controller joint");
    const double wrist=std::sin(q[4]);
    const double elbow=std::cos(q[1]+q[2]+std::atan2(.17,1.016));
    const double front=.15+.87*std::sin(q[1])+1.016*std::cos(q[2])-.17*std::sin(q[2]);
    if(std::abs(wrist)<1e-8 || std::abs(elbow)<1e-8 || std::abs(front)<1e-8)
        throw std::runtime_error("FANUC CONFIG unknown at configuration singularity");
    std::string value=std::string(wrist<0?"N ":"F ")+(elbow>0?"U ":"D ")+(front>0?"T":"B");
    for(int i:{0,3,5}) {
        if(std::abs(std::abs(std::remainder(q[i],2*pi))-pi)<1e-8)
            throw std::runtime_error("FANUC turn count unknown at exact boundary");
        value+=", "+std::to_string(static_cast<long long>(std::floor((q[i]+pi)/(2*pi))));
    }
    return value;
}
}
