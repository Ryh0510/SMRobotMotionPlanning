#pragma once
#include <NativePlanning/ProjectMotionPlanning/ModelChainKinematics.h>
#include "CudaSeedKernel.h"
#include "CudaRuntimeDiscovery.h"
#include "CudaBatchCapacity.h"
#include <mutex>
#include <stdexcept>
#include <string>
#include <functional>
#include <cstdint>
#include <chrono>
#ifndef RWS_ENABLE_IK_DIAGNOSTICS
#define RWS_ENABLE_IK_DIAGNOSTICS 0
#endif
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace rws_native_planning::detail {
// This driver proposes numerical roots only. Native FK/limits/collision remain
// authoritative. A bounded, serialized device workspace is shared by callers.
class CudaSeedSolver {
public:
    struct IKDiagnostics { double initialPosErr=0,initialRotErr=0,bestPosErr=0,bestRotErr=0,finalPosErr=0,finalRotErr=0; int bestIter=0,clampMask=0,clampCount=0,tinyPivot=0,nanInf=0,finalWorse=0; };
    static std::vector<IKDiagnostics>& lastDiagnostics(){static thread_local std::vector<IKDiagnostics> d;return d;}
    struct Profile {std::size_t calls=0,seeds=0,maxBatch=0,constantUploads=0,eventSamples=0;double queue=0,upload=0,compute=0,download=0,kernelEvent=0;};
    static Profile*& activeProfile(){static thread_local Profile* p=nullptr;return p;}
    struct ProfileScope {Profile* old;ProfileScope(Profile& p):old(activeProfile()){activeProfile()=&p;}~ProfileScope(){activeProfile()=old;}};
    static std::vector<double> coordinatedForward(const std::vector<double>& entries,const std::vector<double>& base,
        int split,int dofs,const std::vector<double>& coordinates) {
#ifdef _WIN32
        static Driver driver;
        return driver.coordinatedForward(entries,base,split,dofs,coordinates);
#else
        throw std::runtime_error("Native CUDA FK unavailable on this platform");
#endif
    }
    static std::size_t batchSeedCapacity() {
        return cudaResourceSeedCapacity(RWS_ENABLE_IK_DIAGNOSTICS?sizeof(IKDiagnostics):0);
    }
    using Roots=std::vector<std::vector<double>>;
    static Roots solve(const ModelChainKinematics::DeviceDescription& model,
        const Eigen::Matrix4d& goal,const Roots& seeds,const std::vector<double>& lower,
        const std::vector<double>& upper,int iterations,const std::function<bool()>& stop,double posTolerance=1e-6,double rotTolerance=1e-6) {
#ifdef _WIN32
        static Driver driver;
        return driver.solve(model,std::vector<Eigen::Matrix4d>(seeds.size(),goal),seeds,lower,upper,iterations,stop,posTolerance,rotTolerance);
#else
        throw std::runtime_error("Native CUDA IK unavailable on this platform");
#endif
    }
    static Roots solveMany(const ModelChainKinematics::DeviceDescription& model,
        const std::vector<Eigen::Matrix4d>& goals,const Roots& seeds,const std::vector<double>& lower,
        const std::vector<double>& upper,int iterations,const std::function<bool()>& stop,double posTolerance,double rotTolerance) {
#ifdef _WIN32
        static Driver driver;
        return driver.solve(model,goals,seeds,lower,upper,iterations,stop,posTolerance,rotTolerance);
#else
        throw std::runtime_error("Native CUDA IK unavailable on this platform");
#endif
    }
private:
#ifdef _WIN32
    struct Driver {
        using Ptr=std::uint64_t;
        HMODULE cuda=nullptr,nvrtc=nullptr,nvrtcBuiltins=nullptr;
        void* context=nullptr;void* module=nullptr;void* kernel=nullptr;
        void* eventStart=nullptr;void* eventEnd=nullptr;
        using EventCreate=int(__stdcall*)(void**,unsigned);using EventDestroy=int(__stdcall*)(void*);
        using EventRecord=int(__stdcall*)(void*,void*);using EventElapsed=int(__stdcall*)(float*,void*,void*);
        EventRecord eventRecord=nullptr;EventElapsed eventElapsed=nullptr;
        std::mutex mutex;
        std::vector<Ptr> buffers;
        std::size_t capacity=0;
        std::vector<std::vector<double>> uploadedConstants;
        std::vector<int> uploadedMovable;
        using Init=int(__stdcall*)(unsigned);
        using DeviceGet=int(__stdcall*)(int*,int);
        using Retain=int(__stdcall*)(void**,int);
        using SetCurrent=int(__stdcall*)(void*);
        using ModuleLoad=int(__stdcall*)(void**,const void*);
        using FunctionGet=int(__stdcall*)(void**,void*,const char*);
        using Alloc=int(__stdcall*)(Ptr*,std::size_t);
        using Free=int(__stdcall*)(Ptr);
        using HtoD=int(__stdcall*)(Ptr,const void*,std::size_t);
        using DtoH=int(__stdcall*)(void*,Ptr,std::size_t);
        using Launch=int(__stdcall*)(void*,unsigned,unsigned,unsigned,unsigned,unsigned,unsigned,unsigned,void*,void**,void**);
        using Synchronize=int(__stdcall*)();
        using CreateProgram=int(*)(void**,const char*,const char*,int,const char*const*,const char*const*);
        using CompileProgram=int(*)(void*,int,const char*const*);
        using ProgramSize=int(*)(void*,std::size_t*);
        using ProgramText=int(*)(void*,char*);
        using DestroyProgram=int(*)(void**);
        SetCurrent setCurrent=nullptr;Alloc alloc=nullptr;Free freeDevice=nullptr;
        HtoD upload=nullptr;DtoH download=nullptr;Launch launch=nullptr;Synchronize sync=nullptr;
        template<class T>static T symbol(HMODULE h,const char* name){
            auto p=GetProcAddress(h,name);if(!p)throw std::runtime_error(std::string("Missing CUDA symbol: ")+name);
            return reinterpret_cast<T>(p);
        }
        static void check(int result,const char* op){if(result)throw std::runtime_error(std::string(op)+" failed: "+std::to_string(result));}
        Driver(){try{
            cuda=LoadLibraryExW(L"nvcuda.dll",nullptr,LOAD_LIBRARY_SEARCH_SYSTEM32);if(!cuda)throw std::runtime_error("NVIDIA driver unavailable");
            check(symbol<Init>(cuda,"cuInit")(0),"CUDA init");int device=0;
            check(symbol<DeviceGet>(cuda,"cuDeviceGet")(&device,0),"CUDA device");
            using DeviceAttribute=int(__stdcall*)(int*,int,int);
            auto attribute=symbol<DeviceAttribute>(cuda,"cuDeviceGetAttribute");
            int major=0,minor=0;
            check(attribute(&major,75,device),"CUDA compute capability major");
            check(attribute(&minor,76,device),"CUDA compute capability minor");
            const int capability=major*10+minor;
            int architecture=0;
            nvrtc=cuda_runtime::loadNvrtc(cuda_runtime::toolkitRoots(),nvrtcBuiltins,nullptr,capability,&architecture);
            auto create=symbol<CreateProgram>(nvrtc,"nvrtcCreateProgram");
            auto compile=symbol<CompileProgram>(nvrtc,"nvrtcCompileProgram");
            auto size=symbol<ProgramSize>(nvrtc,"nvrtcGetPTXSize");auto text=symbol<ProgramText>(nvrtc,"nvrtcGetPTX");
            auto destroy=symbol<DestroyProgram>(nvrtc,"nvrtcDestroyProgram");
            // A native cubin avoids requiring the display driver to JIT a newer Toolkit's PTX.
            auto cubinSize=reinterpret_cast<ProgramSize>(GetProcAddress(nvrtc,"nvrtcGetCUBINSize"));
            auto cubinText=reinterpret_cast<ProgramText>(GetProcAddress(nvrtc,"nvrtcGetCUBIN"));
            const bool cubin=cubinSize && cubinText && architecture/10==major;
            const std::string target=std::string("--gpu-architecture=")+(cubin?"sm_":"compute_")+std::to_string(architecture);
            void* program=nullptr;check(create(&program,cudaSeedKernel,"rws_actual_ik.cu",0,nullptr,nullptr),"NVRTC create");
            struct ProgramGuard {DestroyProgram destroy;void*& program;~ProgramGuard(){if(program)destroy(&program);}} guard{destroy,program};
            const char* options[]={"--std=c++11",target.c_str()};
            const auto compiled=compile(program,2,options);
            if(compiled){
                std::size_t length=0;std::string log;
                auto logSize=symbol<ProgramSize>(nvrtc,"nvrtcGetProgramLogSize");
                auto logText=symbol<ProgramText>(nvrtc,"nvrtcGetProgramLog");
                if(!logSize(program,&length) && length){log.resize(length);logText(program,log.data());}
                throw std::runtime_error("NVRTC compile failed ("+target+"): "+log);
            }
            if(cubin){size=cubinSize;text=cubinText;}
            std::size_t bytes=0;check(size(program,&bytes),"CUDA compiled code size");std::vector<char> ptx(bytes);
            check(text(program,ptx.data()),"CUDA compiled code read");destroy(&program);
            check(symbol<Retain>(cuda,"cuDevicePrimaryCtxRetain")(&context,device),"CUDA context");
            setCurrent=symbol<SetCurrent>(cuda,"cuCtxSetCurrent");
            using GetCurrent=int(__stdcall*)(void**);void* previous=nullptr;
            check(symbol<GetCurrent>(cuda,"cuCtxGetCurrent")(&previous),"CUDA previous context");
            struct Restore {SetCurrent set;void* previous;~Restore(){set(previous);}} restore{setCurrent,previous};
            check(setCurrent(context),"CUDA current");
            check(symbol<ModuleLoad>(cuda,"cuModuleLoadData")(&module,ptx.data()),"CUDA module");
            check(symbol<FunctionGet>(cuda,"cuModuleGetFunction")(&kernel,module,"seed_ik"),"CUDA kernel");
            alloc=symbol<Alloc>(cuda,"cuMemAlloc_v2");freeDevice=symbol<Free>(cuda,"cuMemFree_v2");
            upload=symbol<HtoD>(cuda,"cuMemcpyHtoD_v2");download=symbol<DtoH>(cuda,"cuMemcpyDtoH_v2");
            launch=symbol<Launch>(cuda,"cuLaunchKernel");sync=symbol<Synchronize>(cuda,"cuCtxSynchronize");
        }catch(...){cleanup();throw;}}
        void cleanup() noexcept {
            if(cuda){
                using GetCurrent=int(__stdcall*)(void**);void* previous=nullptr;
                auto getCurrent=reinterpret_cast<GetCurrent>(GetProcAddress(cuda,"cuCtxGetCurrent"));
                if(getCurrent)getCurrent(&previous);
                if(previous==context)previous=nullptr;
                if(setCurrent && context)setCurrent(context);
                auto eventDestroy=reinterpret_cast<EventDestroy>(GetProcAddress(cuda,"cuEventDestroy_v2"));
                if(eventDestroy){if(eventStart)eventDestroy(eventStart);if(eventEnd)eventDestroy(eventEnd);}eventStart=eventEnd=nullptr;
                for(auto p:buffers)if(p && freeDevice)freeDevice(p);buffers.clear();
                for(auto p:coordinatedBuffers)if(p && freeDevice)freeDevice(p);coordinatedBuffers.clear();
                if(coordinatedOutput && freeDevice)freeDevice(coordinatedOutput);coordinatedOutput=0;
                using Unload=int(__stdcall*)(void*);using Release=int(__stdcall*)(int);
                auto unload=reinterpret_cast<Unload>(GetProcAddress(cuda,"cuModuleUnload"));if(module && unload)unload(module);module=nullptr;
                auto release=reinterpret_cast<Release>(GetProcAddress(cuda,"cuDevicePrimaryCtxRelease_v2"));if(context && release)release(0);context=nullptr;
                if(setCurrent)setCurrent(previous);
            }
            if(nvrtc)FreeLibrary(nvrtc);nvrtc=nullptr;
            if(nvrtcBuiltins)FreeLibrary(nvrtcBuiltins);nvrtcBuiltins=nullptr;
            if(cuda)FreeLibrary(cuda);cuda=nullptr;
        }
        ~Driver(){cleanup();}
        std::vector<double> coordinatedForward(const std::vector<double>& entries,const std::vector<double>& base,
            int split,int dofs,const std::vector<double>& coordinates) {
            if(entries.empty() || entries.size()%37 || entries.size()/37>64 || base.size()!=16 ||
                split<1 || split>=int(entries.size()/37) || dofs<1 || dofs>16 || coordinates.empty() ||
                coordinates.size()%dofs || coordinates.size()/dofs>32768)
                throw std::runtime_error("Invalid coordinated CUDA batch");
            std::lock_guard<std::mutex> guard(mutex);
            using GetCurrent=int(__stdcall*)(void**);void* previous=nullptr;
            check(symbol<GetCurrent>(cuda,"cuCtxGetCurrent")(&previous),"CUDA previous context");
            struct Restore {SetCurrent set;void* previous;~Restore(){set(previous);}} restore{setCurrent,previous};
            check(setCurrent(context),"CUDA current");
            // Reuse device allocations across all continuation iterations.
            if(coordinatedBuffers.size()!=3) {
                for(auto p:coordinatedBuffers)if(p)check(freeDevice(p),"CUDA coordinated free");
                coordinatedBuffers.clear();
                for(auto bytes:{std::size_t(64*37*8),std::size_t(16*8),std::size_t(32768*16*8)}) {
                    Ptr p=0;check(alloc(&p,bytes),"CUDA coordinated workspace");coordinatedBuffers.push_back(p);
                }
            }
            if(entries!=coordinatedEntries || base!=coordinatedBase) {
                check(upload(coordinatedBuffers[0],entries.data(),entries.size()*sizeof(double)),"CUDA coordinated model");
                check(upload(coordinatedBuffers[1],base.data(),base.size()*sizeof(double)),"CUDA coordinated base");
                coordinatedEntries=entries;coordinatedBase=base;
            }
            check(upload(coordinatedBuffers[2],coordinates.data(),coordinates.size()*sizeof(double)),"CUDA coordinated coordinates");
            if(!coordinatedKernel)check(symbol<FunctionGet>(cuda,"cuModuleGetFunction")(&coordinatedKernel,module,"coordinated_fk"),"CUDA coordinated kernel");
            int links=int(entries.size()/37),count=int(coordinates.size()/dofs);
            const std::size_t bytes=std::size_t(count)*32*sizeof(double);
            if(coordinatedCapacity<bytes) {
                if(coordinatedOutput)check(freeDevice(coordinatedOutput),"CUDA coordinated free");
                coordinatedOutput=0;coordinatedCapacity=0;
                check(alloc(&coordinatedOutput,bytes),"CUDA coordinated alloc");coordinatedCapacity=bytes;
            }
            void* args[]={&coordinatedBuffers[0],&coordinatedBuffers[1],&split,&links,&dofs,&coordinatedBuffers[2],&count,&coordinatedOutput};
            check(launch(coordinatedKernel,(count+63)/64,1,1,64,1,1,0,nullptr,args,nullptr),"CUDA coordinated FK launch");
            // Synchronous device-to-host copy waits for this stream's kernel.
            std::vector<double> result(std::size_t(count)*32);
            check(download(result.data(),coordinatedOutput,bytes),"CUDA coordinated FK read");return result;
        }
        Ptr coordinatedOutput=0;
        std::size_t coordinatedCapacity=0;
        std::vector<Ptr> coordinatedBuffers;
        std::vector<double> coordinatedEntries,coordinatedBase;
        void* coordinatedKernel=nullptr;
        void workspace(std::size_t count){
            if(count>capacity){uploadedConstants.clear();uploadedMovable.clear();}

            if(capacity>=count)return;
            for(auto p:buffers)if(p)check(freeDevice(p),"CUDA free");buffers.clear();capacity=0;
            const std::size_t sizes[]={12*16*8,12*3*8,12*6*8,12*8,12*4,16*8,16*8,6*8,6*8,count*16*8,count*6*8,count*6*8,count*4
#if RWS_ENABLE_IK_DIAGNOSTICS
                ,count*sizeof(IKDiagnostics)
#endif
            };
            for(auto bytes:sizes){Ptr p=0;check(alloc(&p,bytes),"CUDA alloc");buffers.push_back(p);}capacity=count;
        }
        Roots solve(const ModelChainKinematics::DeviceDescription& d,const std::vector<Eigen::Matrix4d>& goals,
            const Roots& seeds,const std::vector<double>& lower,const std::vector<double>& upper,
            int iterations,const std::function<bool()>& stop,double posTolerance,double rotTolerance){
            if(seeds.empty())return {};
            if(seeds.size()>batchSeedCapacity() || lower.size()!=6 || upper.size()!=6 || d.movable.empty() || d.movable.size()>12 || d.fixed.size()!=d.movable.size()*16 || d.axes.size()!=d.movable.size()*3 || d.weights.size()!=d.movable.size()*6 || d.offsets.size()!=d.movable.size() || d.base.size()!=16 || d.tool.size()!=16 || (goals.size()!=seeds.size() || !std::all_of(goals.begin(),goals.end(),[](const auto& g){return g.allFinite();})) || !std::isfinite(posTolerance) || !std::isfinite(rotTolerance) || posTolerance<=0 || rotTolerance<=0 || iterations<1 || iterations>1000)
                throw std::runtime_error("Invalid native GPU batch");
            if(stop && stop())throw std::runtime_error("GPU IK cancelled");
            using Clock=std::chrono::steady_clock;const auto queued=Clock::now();
            std::lock_guard<std::mutex> guard(mutex);
            const auto acquired=Clock::now();auto* profile=activeProfile();
            if(profile){++profile->calls;profile->seeds+=seeds.size();profile->maxBatch=std::max(profile->maxBatch,seeds.size());profile->queue+=std::chrono::duration<double>(acquired-queued).count();}
            if(stop && stop())throw std::runtime_error("GPU IK cancelled");
            using GetCurrent=int(__stdcall*)(void**);void* previous=nullptr;
            check(symbol<GetCurrent>(cuda,"cuCtxGetCurrent")(&previous),"CUDA previous context");
            struct Restore {SetCurrent set;void* previous;~Restore(){set(previous);}} restore{setCurrent,previous};
            const auto uploadBegin=Clock::now();
            check(setCurrent(context),"CUDA current");workspace(seeds.size());
            static const bool cacheEnabled=[](){wchar_t value[8]={};return GetEnvironmentVariableW(L"RWS_EXPERIMENT_CONSTANT_CACHE",value,8)==0 || value[0]!=L'0';}();
            if(cacheEnabled) {
            const std::vector<std::vector<double>> constants={d.fixed,d.axes,d.weights,d.offsets,d.base,d.tool,lower,upper};
            if(uploadedConstants!=constants || uploadedMovable!=d.movable) {
                // Invalidate before upload: failed transfers must not leave a valid receipt.
                uploadedConstants.clear();uploadedMovable.clear();
                for(int i=0;i<4;++i)check(upload(buffers[i],constants[i].data(),constants[i].size()*8),"CUDA model upload");
                check(upload(buffers[4],d.movable.data(),d.movable.size()*4),"CUDA axes upload");
                for(int i=0;i<4;++i)check(upload(buffers[5+i],constants[4+i].data(),constants[4+i].size()*8),"CUDA frame upload");
                uploadedConstants=constants;uploadedMovable=d.movable;if(profile)++profile->constantUploads;
            }
            } else {
            if(profile)++profile->constantUploads;
            const std::vector<double>* constants[]={&d.fixed,&d.axes,&d.weights,&d.offsets};
            for(int i=0;i<4;++i)check(upload(buffers[i],constants[i]->data(),constants[i]->size()*8),"CUDA model upload");
            check(upload(buffers[4],d.movable.data(),d.movable.size()*4),"CUDA axes upload");
            const std::vector<double>* extra[]={&d.base,&d.tool,&lower,&upper};
            for(int i=0;i<4;++i)check(upload(buffers[5+i],extra[i]->data(),extra[i]->size()*8),"CUDA frame upload");
            }
            std::vector<double> targets,seedsFlat;targets.reserve(seeds.size()*16);seedsFlat.reserve(seeds.size()*6);
            for(std::size_t index=0;index<seeds.size();++index){
                const auto& q=seeds[index];const auto& goal=goals[index];
                if(q.size()!=6 || !std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);}))throw std::runtime_error("Invalid GPU seed");
                for(int i=0;i<4;++i)for(int j=0;j<4;++j)targets.push_back(goal(i,j));
                seedsFlat.insert(seedsFlat.end(),q.begin(),q.end());
            }
            check(upload(buffers[9],targets.data(),targets.size()*8),"CUDA goal upload");
            check(upload(buffers[10],seedsFlat.data(),seedsFlat.size()*8),"CUDA seed upload");
            int links=static_cast<int>(d.movable.size()),count=static_cast<int>(seeds.size());
            Ptr diagnostics=0;
#if RWS_ENABLE_IK_DIAGNOSTICS
            diagnostics=buffers[13];
#endif
            void* args[]={&buffers[0],&buffers[1],&buffers[2],&buffers[3],&buffers[4],&links,&buffers[5],&buffers[6],&buffers[7],&buffers[8],&buffers[9],&buffers[10],&count,&iterations,&posTolerance,&rotTolerance,&buffers[11],&buffers[12],&diagnostics};
            static const bool eventsEnabled=[](){wchar_t v[8]={};return GetEnvironmentVariableW(L"RWS_EXPERIMENT_CUDA_EVENTS",v,8)>0 && v[0]==L'1';}();
            if(profile && eventsEnabled && !eventStart){
                auto create=symbol<EventCreate>(cuda,"cuEventCreate");
                auto destroy=symbol<EventDestroy>(cuda,"cuEventDestroy_v2");
                auto record=symbol<EventRecord>(cuda,"cuEventRecord");auto elapsed=symbol<EventElapsed>(cuda,"cuEventElapsedTime");
                void* start=nullptr;void* end=nullptr;
                try {check(create(&start,0),"CUDA timer start");check(create(&end,0),"CUDA timer end");}
                catch(...){if(start)destroy(start);if(end)destroy(end);throw;}
                eventStart=start;eventEnd=end;eventRecord=record;eventElapsed=elapsed;
            }
            if(profile && eventsEnabled)check(eventRecord(eventStart,nullptr),"CUDA timer record start");
            const auto computeBegin=Clock::now();if(profile)profile->upload+=std::chrono::duration<double>(computeBegin-uploadBegin).count();
            check(launch(kernel,(count+63)/64,1,1,64,1,1,0,nullptr,args,nullptr),"CUDA IK launch");
            if(profile && eventsEnabled)check(eventRecord(eventEnd,nullptr),"CUDA timer record end");
            check(sync(),"CUDA IK synchronize");
            if(profile && eventsEnabled){float ms=0;check(eventElapsed(&ms,eventStart,eventEnd),"CUDA timer read");profile->kernelEvent+=ms*.001;++profile->eventSamples;}
            const auto downloadBegin=Clock::now();if(profile)profile->compute+=std::chrono::duration<double>(downloadBegin-computeBegin).count();
            std::vector<double> output(count*6);std::vector<int> good(count);
#if RWS_ENABLE_IK_DIAGNOSTICS
            lastDiagnostics().assign(count,IKDiagnostics{});
#endif
            check(download(output.data(),buffers[11],output.size()*8),"CUDA roots read");
            check(download(good.data(),buffers[12],good.size()*4),"CUDA mask read");
#if RWS_ENABLE_IK_DIAGNOSTICS
            check(download(lastDiagnostics().data(),buffers[13],lastDiagnostics().size()*sizeof(IKDiagnostics)),"CUDA diagnostics read");
#else
            lastDiagnostics().clear();
#endif
            if(profile)profile->download+=std::chrono::duration<double>(Clock::now()-downloadBegin).count();
            if(stop && stop())throw std::runtime_error("GPU IK cancelled");
            Roots roots(count);for(int i=0;i<count;++i)if(good[i])roots[i]=std::vector<double>(output.begin()+i*6,output.begin()+(i+1)*6);
            return roots;
        }
    };
#endif
};
}
