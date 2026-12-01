#pragma once
#include <Eigen/Dense>
#include <functional>
#include <vector>
#include <exception>
#include <stdexcept>
#include <algorithm>
#include <chrono>
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace rws_native_planning::detail {
// Bounded Windows cooperative IK scheduler. Cooperative stacks keep the existing sequential
// tracker intact; only numerical IK yields. No scene/FK runs on another thread.
class ReadyIkBatch {
public:
    using Roots=std::vector<std::vector<double>>;
    using Solver=std::function<Roots(const std::vector<Eigen::Matrix4d>&,const Roots&,int)>;
    struct Metrics {
        std::size_t submissions=0,batches=0,seeds=0,maxSeeds=0,maxRequests=0;
        double readyWaitSeconds=0,dispatchSeconds=0;
    } metrics;
    std::function<void()> beforeDispatch; // Optional scheduler fault-injection hook.
    explicit ReadyIkBatch(Solver solver,std::string& failure):solver_(std::move(solver)),failure_(failure){}
    Roots solve(const std::vector<Eigen::Matrix4d>& goals,const Roots& seeds,int iterations) {
        if(!current_)return solver_(goals,seeds,iterations);
        if(goals.size()!=seeds.size() || seeds.empty() || seeds.size()>32768)
            throw std::runtime_error("Invalid ready IK submission");
        auto& j=*current_;j.goals=goals;j.seeds=seeds;j.iterations=iterations;
        j.queued=Clock::now();j.waiting=true;yield(j);
        if(j.error)std::rethrow_exception(j.error);
        return std::move(j.roots);
    }
    void run(const std::vector<std::function<void()>>& tasks,std::size_t width=128) {
        if(root_ || width==0)throw std::runtime_error("Nested ready IK scheduler");
        const bool own=!IsThreadAFiber();
        root_=own?ConvertThreadToFiberEx(nullptr,FIBER_FLAG_FLOAT_SWITCH):GetCurrentFiber();
        if(!root_)throw std::runtime_error("Cannot enter ready IK scheduler");
        std::exception_ptr error;
        try {
            for(std::size_t first=0;first<tasks.size();first+=width) {
                std::vector<Job> jobs(std::min(width,tasks.size()-first));
                struct Cleanup {std::vector<Job>& jobs;~Cleanup(){for(auto& j:jobs)if(j.fiber)DeleteFiber(j.fiber);}} cleanup{jobs};
                for(std::size_t i=0;i<jobs.size();++i) {
                    auto& j=jobs[i];j.owner=this;j.body=tasks[first+i];
                    j.fiber=CreateFiberEx(64*1024,1024*1024,FIBER_FLAG_FLOAT_SWITCH,&entry,&j);
                    if(!j.fiber)throw std::runtime_error("Cannot allocate ready IK task");
                }
                try {
                while(std::any_of(jobs.begin(),jobs.end(),[](const auto& j){return !j.done;})) {
                    for(auto& j:jobs)if(!j.done && !j.waiting) {
                        current_=&j;failure_.swap(j.failure);SwitchToFiber(j.fiber);current_=nullptr;
                    }
                    // Drain all submissions in bounded groups. Different iteration
                    // budgets must never share a kernel invocation.
                    if(beforeDispatch)beforeDispatch();
                    for(auto& head:jobs)if(head.waiting) {
                        std::vector<Job*> group;std::vector<Eigen::Matrix4d> goals;Roots seeds;
                        for(auto& j:jobs)if(j.waiting && j.iterations==head.iterations && seeds.size()+j.seeds.size()<=32768) {
                            group.push_back(&j);goals.insert(goals.end(),j.goals.begin(),j.goals.end());
                            seeds.insert(seeds.end(),j.seeds.begin(),j.seeds.end());
                        }
                        const auto start=Clock::now();
                        for(auto* j:group)metrics.readyWaitSeconds+=std::chrono::duration<double>(start-j->queued).count();
                        ++metrics.batches;metrics.submissions+=group.size();metrics.seeds+=seeds.size();
                        metrics.maxSeeds=std::max(metrics.maxSeeds,seeds.size());metrics.maxRequests=std::max(metrics.maxRequests,group.size());
                        Roots roots;std::exception_ptr batchError;
                        try {roots=solver_(goals,seeds,head.iterations);if(roots.size()!=seeds.size())throw std::runtime_error("Incomplete ready IK batch");}
                        catch(...){batchError=std::current_exception();}
                        metrics.dispatchSeconds+=std::chrono::duration<double>(Clock::now()-start).count();
                        std::size_t offset=0;
                        for(auto* j:group) {
                            j->error=batchError;
                            if(!batchError)j->roots=Roots(roots.begin()+offset,roots.begin()+offset+j->seeds.size());
                            offset+=j->seeds.size();j->waiting=false;
                        }
                    }
                }
                }catch(...) {
                    // DeleteFiber does not unwind C++ stacks. Deliver infrastructure
                    // failures back into every started stack before deleting it.
                    const auto failure=std::current_exception();
                    for(auto& j:jobs)while(j.started && !j.done){
                        j.error=failure;j.waiting=false;current_=&j;failure_.swap(j.failure);
                        SwitchToFiber(j.fiber);current_=nullptr;
                    }
                    std::rethrow_exception(failure);
                }
                for(auto& j:jobs)if(j.error && !error)error=j.error;
                if(error)break;
            }
        }catch(...){error=std::current_exception();}
        current_=nullptr;root_=nullptr;
        if(own && !ConvertFiberToThread() && !error)error=std::make_exception_ptr(std::runtime_error("Cannot leave ready IK scheduler"));
        if(error)std::rethrow_exception(error);
    }
private:
    using Clock=std::chrono::steady_clock;
    struct Job {
        ReadyIkBatch* owner=nullptr;void* fiber=nullptr;std::function<void()> body;
        std::vector<Eigen::Matrix4d> goals;Roots seeds,roots;int iterations=0;
        bool waiting=false,done=false,started=false;std::string failure;std::exception_ptr error;Clock::time_point queued;
    };
    static VOID WINAPI entry(void* pointer) {
        auto& j=*static_cast<Job*>(pointer);
        j.started=true;
        try {j.body();}catch(...){j.error=std::current_exception();}
        j.done=true;j.owner->yield(j);
        std::terminate();
    }
    void yield(Job& j){j.failure.swap(failure_);SwitchToFiber(root_);}
    Solver solver_;std::string& failure_;void* root_=nullptr;Job* current_=nullptr;
};
}
