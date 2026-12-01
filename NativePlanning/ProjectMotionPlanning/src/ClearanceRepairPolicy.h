#pragma once
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
namespace rws_native_planning::detail {
struct ClearanceRepairMetrics {
    long long collision=0, unknown=0, ik=0, insufficient=0, baffle=0;
    double minimum=std::numeric_limits<double>::infinity();
    void add(const ClearanceRepairMetrics& m) {
        collision+=m.collision;unknown+=m.unknown;ik+=m.ik;
        insufficient+=m.insufficient;baffle+=m.baffle;minimum=std::min(minimum,m.minimum);
    }
    nlohmann::json json() const {
        return {{"physical_collision_samples",collision},{"unknown_samples",unknown},{"ik_failed_samples",ik},
            {"clearance_violation_samples",insufficient},{"baffle_clearance_samples",baffle},
            {"minimum_collision_free_clearance_m",std::isfinite(minimum)?nlohmann::json(minimum):nlohmann::json()}};
    }
    static ClearanceRepairMetrics from(const nlohmann::json& j) {
        ClearanceRepairMetrics m;
        m.collision=j.value("physical_collision_samples",0LL);m.unknown=j.value("unknown_samples",0LL);
        m.ik=j.value("ik_failed_samples",0LL);m.insufficient=j.value("clearance_violation_samples",0LL);
        m.baffle=j.value("baffle_clearance_samples",0LL);
        if(j.contains("minimum_collision_free_clearance_m") && j["minimum_collision_free_clearance_m"].is_number())
            m.minimum=j["minimum_collision_free_clearance_m"].get<double>();
        return m;
    }
};
}
