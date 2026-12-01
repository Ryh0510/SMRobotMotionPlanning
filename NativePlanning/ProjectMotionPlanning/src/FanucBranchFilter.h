#pragma once
#include <NativePlanning/ProjectMotionPlanning/FanucConfiguration.h>
#include <SimulationProject/ProjectDocument.h>
#include <SimulationProject/AssetResolver.h>
#include <filesystem>
#include <fstream>
#include <array>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <wincrypt.h>
#pragma comment(lib,"advapi32.lib")
#endif

namespace rws_native_planning {
inline std::string fanucContractSha256(const std::filesystem::path& path) {
#ifdef _WIN32
    std::ifstream in(path,std::ios::binary);if(!in)return {};
    HCRYPTPROV provider=0;HCRYPTHASH hash=0;
    if(!CryptAcquireContextW(&provider,nullptr,nullptr,PROV_RSA_AES,CRYPT_VERIFYCONTEXT))return {};
    if(!CryptCreateHash(provider,CALG_SHA_256,0,0,&hash)){CryptReleaseContext(provider,0);return {};}
    bool ok=true;std::array<char,65536> buffer;
    while(in){in.read(buffer.data(),buffer.size());const auto count=in.gcount();
        if(count && !CryptHashData(hash,reinterpret_cast<const BYTE*>(buffer.data()),static_cast<DWORD>(count),0)){ok=false;break;}}
    ok=ok&&!in.bad();BYTE value[32];DWORD size=32;
    ok=ok&&CryptGetHashParam(hash,HP_HASHVAL,value,&size,0)&&size==32;
    CryptDestroyHash(hash);CryptReleaseContext(provider,0);
    if(!ok)return {};
    const char* digits="0123456789abcdef";std::string result;
    for(BYTE b:value){result+=digits[b>>4];result+=digits[b&15];}return result;
#else
    // Unsupported contract verification fails closed; ordinary unfiltered callers remain supported.
    return {};
#endif
}
inline bool verifiedFanucBranchModel(const simulation_project::ProjectDocument& document,
        const std::filesystem::path& base,const std::string& robotId,const std::vector<std::string>& joints) {
    for(const auto& robot:document.robots)if(robot.id==robotId){
        const auto context=simulation_project::AssetResolver::makeProjectContext(base,document);
        const auto source=simulation_project::AssetResolver::resolveProjectPath(context,robot.sourcePath);
        const auto model=fanucContractSha256(source);
        const auto sidecar=fanucContractSha256(std::filesystem::path(source.wstring()+L".joint-coupling.json"));
        return (model=="61d1ca9169278b31bcd16ef155a307b9e57cab7322e3dd48e175dfc0a4d931a4" &&
                sidecar=="4fd9f9a306263816d3ff0752587b5d7e9784f590abadb9228d4e7b0babfd26bc" && joints==std::vector<std::string>{"J1","J2","J3","J4","J5","J6"}) ||
               (model=="4d7c2cdd15cbcd05ce2b9b7c406f710a965d6bf01598f23163a6b059e2a7738e" &&
                sidecar=="58df4d52bbfbdc2f4336c1e9986aae4923655aa9a0e79627ff51302f2a50602c" && joints==std::vector<std::string>{"joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"});
    }return false;
}
inline bool fanucBranchEligible(const std::vector<double>& q,const std::string& required) {
    if(required.empty())return true;
    try{return m710ControllerConfiguration(q).substr(0,5)==required;}catch(const std::exception&){return false;}
}
}
