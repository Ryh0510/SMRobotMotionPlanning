#pragma once
#include <SimulationProject/ProjectDocument.h>
#include <algorithm>
#include <utility>

namespace rws_native_program {
inline constexpr char robotEnvironmentDetectorId[] = "default_collision";
inline constexpr char toolWorkpieceDetectorId[] = "agent_robot_workpieces";

inline bool enableRuntimeCollisionDistance(simulation_project::CollisionDetectorDesc& detector) {
    const bool changed=!detector.enabled || !detector.distance || !detector.nearestPoints ||
        !detector.visualization.visible || !detector.visualization.showNearestPoints;
    detector.enabled=true;
    detector.distance=true;
    detector.nearestPoints=true;
    detector.visualization.visible=true;
    detector.visualization.showNearestPoints=true;
    return changed;
}

inline bool configureRuntimeCollisionMonitor(simulation_project::ProjectDocument& document,
    const std::string& detectorId)
{
    const bool toolsOnly = detectorId == toolWorkpieceDetectorId;
    simulation_project::CollisionSelectionSetDesc a, b;
    a.id = a.name = detectorId + "_monitor_A";
    b.id = b.name = detectorId + "_monitor_B";
    if(!toolsOnly) {
        for(const auto& robot : document.robots) {
            if(robot.collisionEnabled) a.members.push_back({robot.id, {}, {}, {}});
        }
    }
    for(const auto& attachment : document.mountedAttachments) {
        if(!attachment.enabled) continue;
        const auto mount = std::find_if(document.robotMounts.begin(), document.robotMounts.end(),
            [&](const auto& item) { return item.id == attachment.mountFrameId; });
        if(mount == document.robotMounts.end()) continue;
        if(toolsOnly) {
            const auto asset = std::find_if(document.attachmentAssets.begin(), document.attachmentAssets.end(),
                [&](const auto& item) { return item.id == attachment.assetId; });
            if(asset == document.attachmentAssets.end() ||
                (asset->assetKind.empty() ? asset->assetType : asset->assetKind) != "tool") continue;
        }
        a.members.push_back({{}, {}, {}, attachment.id});
    }
    for(const auto& object : document.objects) {
        if(!object.collisionEnabled || (toolsOnly && object.objectType != "workpiece")) continue;
        const auto owned = std::any_of(document.mountedAttachments.begin(), document.mountedAttachments.end(),
            [&](const auto& attachment) {
                return attachment.enabled && attachment.sourceObjectId == object.id &&
                    std::any_of(document.robotMounts.begin(), document.robotMounts.end(),
                        [&](const auto& mount) { return mount.id == attachment.mountFrameId; });
            });
        if(!owned) b.members.push_back({{}, {}, object.id, {}});
    }
    if(a.members.empty() || b.members.empty()) return false;

    const auto upsert = [](auto& items, auto entry) {
        const auto found = std::find_if(items.begin(), items.end(),
            [&](const auto& item) { return item.id == entry.id; });
        if(found == items.end()) items.push_back(std::move(entry));
        else *found = std::move(entry);
    };
    auto& collision = document.collision;
    const auto existing = std::find_if(collision.detectors.begin(), collision.detectors.end(),
        [&](const auto& detector) { return detector.id == detectorId; });
    auto detector = existing == collision.detectors.end() ?
        simulation_project::CollisionDetectorDesc{} : *existing;
    detector.id = detectorId;
    if(detector.name.empty()) detector.name = detectorId;
    detector.type = "SelectedObjects";
    detector.queryPolicy = "BetweenSets";
    detector.selectionSetAId = a.id;
    detector.selectionSetBId = b.id;
    detector.targets.clear();
    detector.pairGenerators.clear();
    detector.pairFilters.clear();
    detector.excludePairs.clear();
    enableRuntimeCollisionDistance(detector);
    upsert(collision.selectionSets, std::move(a));
    upsert(collision.selectionSets, std::move(b));
    upsert(collision.detectors, std::move(detector));
    return true;
}
}
