#pragma once
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <vector>
#include <stdexcept>

namespace rws_native_planning::detail {
constexpr std::size_t maximumSafeOptimizationPoses=50;
constexpr double optimizationPi=3.14159265358979323846;
inline bool optimizationEdge(const std::vector<double>& a,const std::vector<double>& b) {
    if(a.size()!=6 || b.size()!=6)return false;
    for(std::size_t j=0;j<6;++j)
        if(!std::isfinite(a[j]) || !std::isfinite(b[j]) ||
            std::abs(a[j]-b[j]) >= (j==5?120.:90.)*optimizationPi/180.)return false;
    return true;
}
inline int optimizationCnt(const nlohmann::json& p) {
    if(p.contains("cnt")) {
        const double v=p.at("cnt").get<double>();
        if(!std::isfinite(v) || v<0 || v>100 || v!=std::floor(v))throw std::runtime_error("Invalid CNT");
        return int(v);
    }
    const auto s=p.value("source",nlohmann::json::object()).value("termination",std::string("CNT100"));
    if(s=="FINE")return 0;
    if(s.rfind("CNT",0)!=0)throw std::runtime_error("Invalid termination");
    std::size_t end=0;const int v=std::stoi(s.substr(3),&end);
    if(end!=s.size()-3 || v<0 || v>100)throw std::runtime_error("Invalid CNT");
    return v;
}
// Every import is data only. Safety receipts are always recomputed in the
// current scene; imported flags/selected joints can never authorize execution.
inline void validateOptimizationArchive(const nlohmann::json& record) {
    if(record.at("candidate_format")!="rws.free.oringe" || record.at("candidate_format_version")!=1 ||
        !record.at("candidate_layers").is_array() || record.at("points").size()!=record.at("candidate_layers").size())
        throw std::runtime_error("Invalid free.oringe trajectory");
    for(std::size_t i=0;i<record.at("candidate_layers").size();++i) {
        const auto& l=record.at("candidate_layers")[i];
        if(l.at("point_index")!=i || !l.at("poses").is_array() || l.at("poses").empty() ||
            l.at("poses").size()>maximumSafeOptimizationPoses+1 || !l.at("poses")[0].value("original",false))
            throw std::runtime_error("Invalid candidate layer or pose limit");
        for(const auto& p:l.at("poses")) {
            const auto& v=p.at("point");optimizationCnt(v);
            const auto xyz=v.at("position_m").get<std::vector<double>>();
            const auto q=v.at("quaternion_xyzw").get<std::vector<double>>();
            if(xyz.size()!=3 || q.size()!=4)throw std::runtime_error("Invalid archive pose");
            double n=0;for(double x:xyz)if(!std::isfinite(x))throw std::runtime_error("Nonfinite archive position");
            for(double x:q){if(!std::isfinite(x))throw std::runtime_error("Nonfinite archive rotation");n+=x*x;}
            if(std::abs(n-1)>1e-6)throw std::runtime_error("Invalid archive quaternion");
        }
    }
}
}
