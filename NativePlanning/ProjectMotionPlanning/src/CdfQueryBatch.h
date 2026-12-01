#pragma once

#include "CdfDistanceField.h"

#include <functional>
#include <atomic>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace rws_native_planning::detail
{
    struct BatchStateQuery {
        bool measured=false;
        StateValidationResult validation=StateValidationResult::failure("not_checked","Not checked.");
        PlanningSceneDistanceSample nearest;
        double penetration=std::numeric_limits<double>::quiet_NaN();
    };
    struct BatchStateTask {
        std::vector<double> joints;
        // Known validation is scoped to this immutable evaluation only; it is
        // never a process-global or quantized cache certificate.
        bool known=false;
        StateValidationResult validation;
    };
    // Private to ONE repair of an immutable scene. No quantization, wrapped keys,
    // global cache, or mutable collision runtime shared between workers.
    class CdfQueryBatch
    {
    public:
        CdfQueryBatch(ProjectPlanningSceneSnapshot& primary,
            const simulation_project::ProjectDocument& document,
            const std::filesystem::path& base, const ProjectPlanningRequest& request,
            int requestedWorkers, bool cacheEnabled = true, std::function<bool()> cancelled = {});
        ~CdfQueryBatch();
        // Only between completed batches, while the caller holds its scene lease.
        void beginEvaluation(std::function<bool()> cancelled);
        void endEvaluation();

        std::vector<BatchStateQuery> states(const std::vector<BatchStateTask>& tasks,double clearance,
            const std::function<bool()>& expired = {});
        std::vector<BatchStateQuery> states(const std::vector<BatchStateTask>& tasks,double clearance,
            const std::function<bool()>& expired, bool includeNearest,
            const std::function<void(std::size_t,std::size_t)>& progress = {});
        // Collision optimization uses only the detector result. It does not
        // apply clearance or virtual-baffle policy.
        std::vector<BatchStateQuery> collisionStates(const std::vector<BatchStateTask>& tasks,
            const std::function<bool()>& expired = {});
        std::vector<SignedDistanceSample> distances(const std::vector<std::vector<double>>& path,
            double margin, double horizon, ProjectCdfQpRepairStatistics& statistics);
        bool clearanceValid(const std::vector<std::vector<double>>& path, double margin, double horizon,
            double minimumPhi, ProjectCdfQpRepairStatistics& statistics);
        std::vector<CdfLinearization> linearizations(const std::vector<std::vector<double>>& path,
            double margin, double horizon, double step, ProjectCdfQpRepairStatistics& statistics);
        std::vector<StateValidationResult> motions(const std::vector<std::vector<double>>& path,
            const MotionValidationOptions& options, bool useCache = true);
        bool pathValid(const std::vector<std::vector<double>>& path, const MotionValidationOptions& options);
        std::string summary() const;
        std::size_t workerCount() const;
        std::size_t lastWorkersUsed() const { return m_lastWorkersUsed; }

    private:
        struct StateHash { std::size_t operator()(const std::vector<double>& values) const; };
        void parallelFor(std::size_t count, const std::function<void(std::size_t, std::size_t)>& work);
        void rememberDistance(const std::vector<double>& key, const SignedDistanceSample& sample);
        void workerLoop(std::size_t worker);
        void runBatch(std::size_t worker);
        std::vector<std::unique_ptr<ProjectPlanningSceneSnapshot>> m_owned;
        std::vector<ProjectPlanningSceneSnapshot*> m_scenes;
        std::unordered_map<std::vector<double>, SignedDistanceSample, StateHash> m_distances;
        std::unordered_map<std::vector<double>, StateValidationResult, StateHash> m_motions;
        bool m_cacheEnabled = true;
        int m_requestedWorkers = 0;
        std::size_t m_lastWorkersUsed = 0;
        std::function<bool()> m_cancelled;
        std::size_t m_distanceHits = 0, m_motionHits = 0;
        double m_distanceSeconds = 0, m_gradientSeconds = 0, m_motionSeconds = 0;
        // Each thread has exclusive access to the same private scene for the
        // lifetime of this repair. Every batch joins before the next APF/QP step.
        std::vector<std::thread> m_threads;
        std::mutex m_mutex;
        std::condition_variable m_jobReady, m_jobDone;
        std::function<void(std::size_t, std::size_t)> m_work;
        std::atomic<std::size_t> m_next{0};
        std::size_t m_count = 0, m_activeWorkers = 0, m_remaining = 0, m_generation = 0;
        std::exception_ptr m_error;
        bool m_stopping = false, m_poolStarted = false;
    };
}
