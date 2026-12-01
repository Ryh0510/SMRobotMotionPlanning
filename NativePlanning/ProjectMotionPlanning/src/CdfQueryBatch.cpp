#include "CdfQueryBatch.h"
#include "CollisionWorkerBudget.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <sstream>
#include <thread>
#include <stdexcept>
#include <omp.h>

namespace rws_native_planning::detail
{
    namespace
    {
        constexpr std::size_t kCacheEntries = 32768;
        using Clock = std::chrono::steady_clock;
        std::vector<double> distanceKey(const std::vector<double>& q, double margin, double horizon)
        {
            std::vector<double> key{margin, horizon};
            key.insert(key.end(), q.begin(), q.end()); return key;
        }
        std::vector<double> motionKey(const std::vector<double>& a, const std::vector<double>& b, double step)
        {
            std::vector<double> key{step, static_cast<double>(a.size())};
            key.insert(key.end(), a.begin(), a.end()); key.insert(key.end(), b.begin(), b.end()); return key;
        }
        double secondsSince(Clock::time_point start)
        {
            return std::chrono::duration<double>(Clock::now() - start).count();
        }
    }

    std::size_t CdfQueryBatch::StateHash::operator()(const std::vector<double>& values) const
    {
        std::size_t hash = values.size();
        for(double value : values) { hash ^= std::hash<double>{}(value) + 0x9e3779b9 + (hash << 6) + (hash >> 2); }
        return hash;
    }

    CdfQueryBatch::CdfQueryBatch(ProjectPlanningSceneSnapshot& primary,
        const simulation_project::ProjectDocument& document, const std::filesystem::path& base,
        const ProjectPlanningRequest& request, int requestedWorkers, bool cacheEnabled, std::function<bool()> cancelled)
        : m_cacheEnabled(cacheEnabled), m_requestedWorkers(requestedWorkers), m_cancelled(std::move(cancelled))
    {
        m_scenes.push_back(&primary);
        const int workers = collisionWorkerCount(requestedWorkers);
        // Construct runtimes serially; all mutable FK/geometry/query state is private.
        for(int i = 1; i < workers; ++i) {
            if(m_cancelled && m_cancelled())throw std::runtime_error("Planning cancelled.");
            try {
                auto scene = ProjectPlanningSceneBuilder::build(document, base, request);
                if(!scene) { break; }
                m_owned.push_back(std::move(scene)); m_scenes.push_back(m_owned.back().get());
            } catch(const std::exception&) { break; } // Resource pressure: retain serial correctness.
        }
    }

    std::size_t CdfQueryBatch::workerCount() const
    {
        return std::min(m_scenes.size(),static_cast<std::size_t>(collisionWorkerCount(m_requestedWorkers)));
    }

    void CdfQueryBatch::beginEvaluation(std::function<bool()> cancelled)
    {
        m_distances.clear();m_motions.clear();m_cancelled=std::move(cancelled);
        m_distanceHits=0;m_motionHits=0;m_distanceSeconds=0;m_gradientSeconds=0;m_motionSeconds=0;
    }
    void CdfQueryBatch::endEvaluation()
    {
        m_cancelled={};m_work={};m_distances.clear();m_motions.clear();
    }

    CdfQueryBatch::~CdfQueryBatch()
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stopping = true;
        }
        m_jobReady.notify_all();
        for(auto& thread : m_threads) { thread.join(); }
    }

    void CdfQueryBatch::runBatch(std::size_t worker)
    {
        try {
            for(std::size_t i = m_next.fetch_add(1); i < m_count; i = m_next.fetch_add(1)) {
                if(m_cancelled && m_cancelled()) throw std::runtime_error("Planning cancelled.");
                if(!m_work)
                    throw std::runtime_error("CdfQueryBatch worker callback is not registered");
                m_work(worker, i);
            }
        } catch(...) {
            std::lock_guard<std::mutex> lock(m_mutex);
            if(!m_error) { m_error = std::current_exception(); }
        }
    }

    void CdfQueryBatch::workerLoop(std::size_t worker)
    {
        std::size_t seenGeneration = 0;
        std::unique_lock<std::mutex> lock(m_mutex);
        for(;;) {
            m_jobReady.wait(lock, [&]() { return m_stopping || m_generation != seenGeneration; });
            if(m_stopping) { return; }
            seenGeneration = m_generation;
            const bool active = worker < m_activeWorkers;
            lock.unlock();
            if(active) { runBatch(worker); }
            lock.lock();
            if(--m_remaining == 0) { m_jobDone.notify_one(); }
        }
    }

    void CdfQueryBatch::parallelFor(std::size_t count,
        const std::function<void(std::size_t, std::size_t)>& work)
    {
        m_lastWorkersUsed = 0;
        if(count == 0) { return; }
        if(!work) throw std::runtime_error("CdfQueryBatch parallel callback is not registered");
        const int workers = count<8?1:static_cast<int>(std::min(workerCount(),count));
        std::atomic<std::size_t> next{0};
        std::atomic<bool> failed{false};
        std::exception_ptr error;
        std::mutex errorMutex;
        // This synchronous region owns the primary scene. Every OpenMP lane
        // has a separate runtime, robot instance, detector and CollisionWorld.
        #pragma omp parallel for num_threads(workers) schedule(static) if(workers>1)
        for(int lane=0;lane<workers;++lane){
            if(lane==0) m_lastWorkersUsed=static_cast<std::size_t>(omp_get_num_threads());
            const auto worker = static_cast<std::size_t>(omp_get_thread_num());
            try {
                while(!failed.load(std::memory_order_relaxed)) {
                    if(m_cancelled && m_cancelled()) throw std::runtime_error("Planning cancelled.");
                    const auto index = next.fetch_add(1, std::memory_order_relaxed);
                    if(index >= count) break;
                    work(worker, index);
                }
            } catch(...) {
                failed.store(true, std::memory_order_relaxed);
                std::lock_guard<std::mutex> lock(errorMutex);
                if(!error) error = std::current_exception();
            }
        }
        if(error)std::rethrow_exception(error);
    }

    std::vector<BatchStateQuery> CdfQueryBatch::states(const std::vector<BatchStateTask>& tasks,double clearance,const std::function<bool()>& expired)
    { return states(tasks,clearance,expired,false); }

    std::vector<BatchStateQuery> CdfQueryBatch::states(const std::vector<BatchStateTask>& tasks,double clearance,const std::function<bool()>& expired, bool includeNearest,
        const std::function<void(std::size_t,std::size_t)>& progress)
    {
        if(!std::isfinite(clearance)||clearance<0)throw std::runtime_error("Invalid batch clearance.");
        std::vector<BatchStateQuery> result(tasks.size());
        std::atomic<std::size_t> completed{0};std::mutex progressMutex;
        auto lastProgress=Clock::now();
        if(progress)progress(0,tasks.size());
        const auto notify=[&](){
            const auto done=completed.fetch_add(1)+1;
            if(!progress || (done%256!=0 && done!=tasks.size()))return;
            std::lock_guard<std::mutex> lock(progressMutex);
            if(Clock::now()-lastProgress<std::chrono::milliseconds(500))return;
            lastProgress=Clock::now();try{progress(completed.load(),tasks.size());}catch(...){}
        };
        parallelFor(tasks.size(),[&](std::size_t worker,std::size_t i){
            struct Completed {const decltype(notify)& done;~Completed(){done();}} completion{notify};
            auto& scene=*m_scenes[worker];auto& out=result[i];const auto& task=tasks[i];
            if(expired && expired())return;
            out.measured=true;
            // A known pass belongs to this immutable request. Distance-enabled
            // requests are measured here to provide a fresh threshold certificate.
            if(task.known && !includeNearest && !scene.minimumClearanceEnabled() && clearance==0)
                out.validation=task.validation;
            else out.validation=scene.validateStateWithDistance(task.joints,includeNearest || clearance>0,out.nearest);
            if(out.validation.valid && !scene.minimumClearanceEnabled() && clearance>0){
                std::string why;
                if(!scene.validateVirtualBaffles(std::nextafter(clearance,std::numeric_limits<double>::infinity()),why))
                    out.validation=StateValidationResult::failure("virtual_baffle_collision",why);
                else if(!out.nearest.valid || !std::isfinite(out.nearest.distanceMeters) || out.nearest.distanceMeters<0.)
                    out.validation=StateValidationResult::failure("clearance_unavailable","Nearest distance unavailable.");
                else if(!(out.nearest.distanceMeters>clearance))
                    out.validation=StateValidationResult::failure("clearance_violation","Insufficient clearance.");
            }
            if(out.validation.diagnosticCode.rfind("virtual_baffle",0)==0)return;
            double depth=0;
            for(const auto& id:scene.collisionDetectorIds()){
                const auto* measured=scene.collisionRuntime().resultOf(id);
                if(measured&&measured->inCollision())for(const auto& contact:measured->contacts)
                    if(std::isfinite(contact.penetrationDepth))depth=std::max(depth,contact.penetrationDepth);
            }
            if(depth>0)out.penetration=depth;
        });
        if(progress)progress(completed.load(),tasks.size());
        return result;
    }

    std::vector<BatchStateQuery> CdfQueryBatch::collisionStates(
        const std::vector<BatchStateTask>& tasks, const std::function<bool()>& expired)
    {
        std::vector<BatchStateQuery> result(tasks.size());
        parallelFor(tasks.size(), [&](std::size_t worker, std::size_t i) {
            auto& out=result[i];
            if(expired && expired())return;
            out.measured=true;
            // This is deliberately the narrow collision-only gate used by
            // single-point coverage. No minimum-clearance or baffle policy is
            // applied here; those checks belong to later path validation.
            out.validation=m_scenes[worker]->validateState(tasks[i].joints);
        });
        return result;
    }

    void CdfQueryBatch::rememberDistance(const std::vector<double>& key, const SignedDistanceSample& sample)
    {
        if(!m_cacheEnabled || !sample.valid) { return; }
        if(m_distances.size() >= kCacheEntries) { m_distances.clear(); }
        auto value = sample;
        // Object IDs belong to one worker's runtime. Cache only the distance
        // observation; never reuse another worker's nearest-feature Jacobian.
        value.hasNearestFeature = false; value.objectA = 0; value.objectB = 0;
        m_distances[key] = std::move(value);
    }

    std::vector<SignedDistanceSample> CdfQueryBatch::distances(const std::vector<std::vector<double>>& path,
        double margin, double horizon, ProjectCdfQpRepairStatistics& statistics)
    {
        const auto started = Clock::now();
        std::vector<SignedDistanceSample> values(path.size());
        std::vector<std::size_t> missing;
        for(std::size_t i = 0; i < path.size(); ++i) {
            const auto found = m_distances.find(distanceKey(path[i], margin, horizon));
            if(m_cacheEnabled && found != m_distances.end()) { values[i] = found->second; ++m_distanceHits; }
            else { missing.push_back(i); }
        }
        std::vector<ProjectCdfQpRepairStatistics> counters(m_scenes.size());
        parallelFor(missing.size(), [&](std::size_t worker, std::size_t offset) {
            const auto i = missing[offset];
            values[i] = evaluateSignedPhi(*m_scenes[worker], path[i], margin, horizon, counters[worker]);
        });
        for(auto i : missing) { rememberDistance(distanceKey(path[i], margin, horizon), values[i]); }
        for(const auto& counter : counters) { statistics.collisionQueries += counter.collisionQueries; }
        m_distanceSeconds += secondsSince(started); return values;
    }

    bool CdfQueryBatch::clearanceValid(const std::vector<std::vector<double>>& path,
        double margin, double horizon, double minimumPhi, ProjectCdfQpRepairStatistics& statistics)
    {
        // A smoothing window is accepted only if EVERY sample passes. Once a
        // sample rejects it, the remaining distances cannot change that decision.
        // Keep distances() for callers that need all values/minima and final QA.
        const auto started = Clock::now();
        std::vector<SignedDistanceSample> values(path.size());
        std::vector<std::size_t> missing;
        for(std::size_t i = 0; i < path.size(); ++i) {
            const auto found = m_distances.find(distanceKey(path[i], margin, horizon));
            if(m_cacheEnabled && found != m_distances.end()) {
                ++m_distanceHits;
                if(!found->second.valid || found->second.phi < minimumPhi) {
                    m_distanceSeconds += secondsSince(started);
                    return false;
                }
            } else { missing.push_back(i); }
        }
        std::atomic<bool> accepted{true};
        std::vector<ProjectCdfQpRepairStatistics> counters(m_scenes.size());
        parallelFor(missing.size(), [&](std::size_t worker, std::size_t offset) {
            if(!accepted.load()) { return; }
            const auto i = missing[offset];
            values[i] = evaluateSignedPhi(*m_scenes[worker], path[i], margin, horizon, counters[worker]);
            if(!values[i].valid || values[i].phi < minimumPhi) { accepted.store(false); }
        });
        for(auto i : missing) { rememberDistance(distanceKey(path[i], margin, horizon), values[i]); }
        for(const auto& counter : counters) { statistics.collisionQueries += counter.collisionQueries; }
        m_distanceSeconds += secondsSince(started);
        return accepted.load();
    }

    std::vector<CdfLinearization> CdfQueryBatch::linearizations(const std::vector<std::vector<double>>& path,
        double margin, double horizon, double step, ProjectCdfQpRepairStatistics& statistics)
    {
        const auto started = Clock::now();
        std::vector<CdfLinearization> values(path.size());
        std::vector<ProjectCdfQpRepairStatistics> counters(m_scenes.size());
        parallelFor(path.size(), [&](std::size_t worker, std::size_t i) {
            auto& scene = *m_scenes[worker];
            values[i] = linearizeSignedPhi(scene, path[i], scene.jointBounds(), margin, horizon, step, counters[worker]);
        });
        for(std::size_t i = 0; i < path.size(); ++i) {
            rememberDistance(distanceKey(path[i], margin, horizon), values[i].sample);
        }
        for(const auto& counter : counters) { statistics.collisionQueries += counter.collisionQueries; }
        m_gradientSeconds += secondsSince(started); return values;
    }

    std::vector<StateValidationResult> CdfQueryBatch::motions(const std::vector<std::vector<double>>& path,
        const MotionValidationOptions& options, bool useCache)
    {
        const auto started = Clock::now();
        const auto count = path.empty() ? 0 : path.size() - 1;
        std::vector<StateValidationResult> values(count);
        if(options.cancelled && options.cancelled()) {
            std::fill(values.begin(),values.end(),StateValidationResult::failure("cancelled","Planning cancelled.")); return values;
        }
        std::vector<std::size_t> missing;
        // The legacy key only includes resolution and endpoints. Never reuse it
        // for explicit full-turn trajectories or a different sampling budget.
        const bool cacheThisRequest = useCache && m_cacheEnabled && !options.preserveJointTurns &&
            options.maxSamples == MotionValidationOptions{}.maxSamples;
        for(std::size_t i = 0; i < count; ++i) {
            const auto found = m_motions.find(motionKey(path[i], path[i + 1], options.maxJointStep));
            if(cacheThisRequest && found != m_motions.end()) { values[i] = found->second; ++m_motionHits; }
            else { missing.push_back(i); }
        }
        parallelFor(missing.size(), [&](std::size_t worker, std::size_t offset) {
            const auto i = missing[offset];
            values[i] = m_scenes[worker]->validateMotion(path[i], path[i + 1], options);
        });
        if(cacheThisRequest) {
            for(auto i : missing) {
                if(m_motions.size() >= kCacheEntries) { m_motions.clear(); }
                // Cache only reliable valid results, never a transient runtime failure.
                if(values[i].valid) { m_motions[motionKey(path[i], path[i + 1], options.maxJointStep)] = values[i]; }
            }
        }
        m_motionSeconds += secondsSince(started); return values;
    }

    bool CdfQueryBatch::pathValid(const std::vector<std::vector<double>>& path, const MotionValidationOptions& options)
    {
        // Used for small smoothing windows: stop remaining work once any edge is
        // invalid, preserving acceptance while avoiding unnecessary mesh queries.
        const auto started = Clock::now();
        const auto count = path.empty() ? 0 : path.size() - 1;
        std::vector<StateValidationResult> values(count);
        std::vector<std::size_t> missing;
        for(std::size_t i = 0; i < count; ++i) {
            const auto found = m_motions.find(motionKey(path[i], path[i + 1], options.maxJointStep));
            if(m_cacheEnabled && found != m_motions.end()) { ++m_motionHits; }
            else { missing.push_back(i); }
        }
        std::atomic<bool> valid{true};
        parallelFor(missing.size(), [&](std::size_t worker, std::size_t offset) {
            if(!valid.load()) { return; }
            const auto i = missing[offset];
            values[i] = m_scenes[worker]->validateMotion(path[i], path[i + 1], options);
            if(!values[i].valid) { valid.store(false); }
        });
        if(m_cacheEnabled) {
            for(auto i : missing) {
                if(m_motions.size() >= kCacheEntries) { m_motions.clear(); }
                if(values[i].valid) { m_motions[motionKey(path[i], path[i + 1], options.maxJointStep)] = values[i]; }
            }
        }
        m_motionSeconds += secondsSince(started); return valid.load();
    }

    std::string CdfQueryBatch::summary() const
    {
        std::ostringstream out;
        out << "Query workers=" << workerCount() << ", exact distance cache hits=" << m_distanceHits
            << ", exact motion cache hits=" << m_motionHits << ", batch distance seconds=" << m_distanceSeconds
            << ", gradient seconds=" << m_gradientSeconds << ", motion seconds=" << m_motionSeconds << ".";
        return out.str();
    }
}
