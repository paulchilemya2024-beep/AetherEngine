#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <cuda.h>
#include <nvrtc.h>
#include "aether/particles.hpp"
#include <chrono>
#include <filesystem>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <cstring>
#include <cstdlib>
#include <vector>
using namespace aether;
namespace {
const char* source=R"CUDA(
struct Particle {float x,y,z,pad,vx,vy,vz,temperature;};
__device__ void bounce(float& p,float& v){
 if(p>12.f){p=12.f;v=-fabsf(v)*.85f;}
 if(p< -12.f){p=-12.f;v=fabsf(v)*.85f;}
}
extern "C" __global__ void advance(Particle* particles,int n,float dt){
 int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
 Particle v=particles[i];
 float ax=-.3f*v.x+.4f*v.z,ay=-.3f*v.y,az=-.3f*v.z-.4f*v.x;
 v.vx=(v.vx+ax*dt)*.999f;v.vy=(v.vy+ay*dt)*.999f;v.vz=(v.vz+az*dt)*.999f;
 v.x+=v.vx*dt;v.y+=v.vy*dt;v.z+=v.vz*dt;
 bounce(v.x,v.vx);bounce(v.y,v.vy);bounce(v.z,v.vz);particles[i]=v;
}
)CUDA";
struct Dll{
    HMODULE h{};
    explicit Dll(const wchar_t* p){h=LoadLibraryExW(p,nullptr,LOAD_WITH_ALTERED_SEARCH_PATH);if(!h)throw std::runtime_error("Cannot load CUDA/NVRTC DLL");}
    ~Dll(){if(h)FreeLibrary(h);}
    template<class T>T get(const char* n){auto p=GetProcAddress(h,n);if(!p)throw std::runtime_error(std::string("Missing entry: ")+n);T out{};static_assert(sizeof(out)==sizeof(p));std::memcpy(&out,&p,sizeof(p));return out;}
};
void ck(CUresult e,const char* msg){if(e!=CUDA_SUCCESS)throw std::runtime_error(std::string(msg)+": CUDA status "+std::to_string(e));}
void rtc(nvrtcResult e,const char* msg){if(e!=NVRTC_SUCCESS)throw std::runtime_error(std::string(msg)+": NVRTC status "+std::to_string(e));}
#define GET(d,fn,sym) auto fn##p=d.get<decltype(&fn)>(sym)
#define CK(fn,...) ck(fn##p(__VA_ARGS__),#fn)
#define RTC(fn,...) rtc(fn##p(__VA_ARGS__),#fn)
}
int main(int argc,char** argv){
 try{
    int count=argc>1?std::stoi(argv[1]):1000000,steps=argc>2?std::stoi(argv[2]):120;
    if(count<1||count>4000000||steps<1||steps>2000)throw std::invalid_argument("usage: aether_cuda_benchmark [count 1..4000000] [steps 1..2000]");
    wchar_t cuda[32768];DWORD n=GetEnvironmentVariableW(L"CUDA_PATH",cuda,32768);if(!n||n>=32768)throw std::runtime_error("CUDA_PATH not set");
    std::filesystem::path dir=std::filesystem::path(cuda)/L"bin"/L"x64",nv;
    for(const auto& p:std::filesystem::directory_iterator(dir)){
        auto name=p.path().filename().wstring();if(name.rfind(L"nvrtc64_",0)==0&&p.path().extension()==L".dll"){nv=p.path();break;}
    }
    if(nv.empty())throw std::runtime_error("NVRTC DLL not found under CUDA_PATH/bin/x64");
    Dll driver(L"nvcuda.dll"),compiler(nv.c_str());
    GET(driver,cuInit,"cuInit");GET(driver,cuDeviceGet,"cuDeviceGet");GET(driver,cuDeviceGetName,"cuDeviceGetName");GET(driver,cuDeviceGetAttribute,"cuDeviceGetAttribute");
    GET(driver,cuDevicePrimaryCtxRetain,"cuDevicePrimaryCtxRetain");GET(driver,cuDevicePrimaryCtxRelease,"cuDevicePrimaryCtxRelease_v2");GET(driver,cuCtxSetCurrent,"cuCtxSetCurrent");
    GET(driver,cuModuleLoadData,"cuModuleLoadData");GET(driver,cuModuleUnload,"cuModuleUnload");GET(driver,cuModuleGetFunction,"cuModuleGetFunction");
    GET(driver,cuMemAlloc,"cuMemAlloc_v2");GET(driver,cuMemFree,"cuMemFree_v2");GET(driver,cuMemcpyHtoD,"cuMemcpyHtoD_v2");GET(driver,cuMemcpyDtoH,"cuMemcpyDtoH_v2");
    GET(driver,cuLaunchKernel,"cuLaunchKernel");GET(driver,cuCtxSynchronize,"cuCtxSynchronize");
    GET(driver,cuEventCreate,"cuEventCreate");GET(driver,cuEventRecord,"cuEventRecord");GET(driver,cuEventSynchronize,"cuEventSynchronize");GET(driver,cuEventElapsedTime,"cuEventElapsedTime");GET(driver,cuEventDestroy,"cuEventDestroy_v2");
    GET(compiler,nvrtcCreateProgram,"nvrtcCreateProgram");GET(compiler,nvrtcCompileProgram,"nvrtcCompileProgram");GET(compiler,nvrtcGetProgramLogSize,"nvrtcGetProgramLogSize");GET(compiler,nvrtcGetProgramLog,"nvrtcGetProgramLog");GET(compiler,nvrtcGetPTXSize,"nvrtcGetPTXSize");GET(compiler,nvrtcGetPTX,"nvrtcGetPTX");GET(compiler,nvrtcDestroyProgram,"nvrtcDestroyProgram");
    CK(cuInit,0);CUdevice device;CK(cuDeviceGet,&device,0);char name[256]{};CK(cuDeviceGetName,name,sizeof(name),device);
    int major{},minor{};CK(cuDeviceGetAttribute,&major,CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR,device);CK(cuDeviceGetAttribute,&minor,CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR,device);
    std::string arch="--gpu-architecture=compute_"+std::to_string(major)+std::to_string(minor);
    nvrtcProgram prog{};RTC(nvrtcCreateProgram,&prog,source,"particles.cu",0,nullptr,nullptr);
    const char* options[]={arch.c_str(),"--fmad=false"};auto rc=nvrtcCompileProgramp(prog,2,options);
    size_t logs{};RTC(nvrtcGetProgramLogSize,prog,&logs);std::vector<char> log(logs?logs:1);RTC(nvrtcGetProgramLog,prog,log.data());if(logs>1)std::cerr<<log.data();rtc(rc,"kernel compile");
    size_t bytes{};RTC(nvrtcGetPTXSize,prog,&bytes);std::vector<char> ptx(bytes);RTC(nvrtcGetPTX,prog,ptx.data());RTC(nvrtcDestroyProgram,&prog);
    CUcontext context{};CK(cuDevicePrimaryCtxRetain,&context,device);CK(cuCtxSetCurrent,context);
    CUmodule module{};CK(cuModuleLoadData,&module,ptx.data());CUfunction kernel{};CK(cuModuleGetFunction,&kernel,module,"advance");
    auto initial=make_particles(count),cpu=initial,gpu=initial;size_t sz=initial.size()*sizeof(Particle);CUdeviceptr ptr{};CK(cuMemAlloc,&ptr,sz);
    float dt=1.f/120;void* args[]={&ptr,&count,&dt};int blocks=(count+255)/256;
    auto launch=[&](){CK(cuLaunchKernel,kernel,blocks,1,1,256,1,1,0,nullptr,args,nullptr);};
    CK(cuMemcpyHtoD,ptr,initial.data(),sz);launch();CK(cuCtxSynchronize);
    using clock=std::chrono::steady_clock;auto start=clock::now();for(int i=0;i<steps;++i)step_particles(cpu,dt);double cpu_ms=std::chrono::duration<double,std::milli>(clock::now()-start).count();
    CUevent e0{},e1{};CK(cuEventCreate,&e0,0);CK(cuEventCreate,&e1,0);
    start=clock::now();CK(cuMemcpyHtoD,ptr,initial.data(),sz);CK(cuEventRecord,e0,nullptr);
    for(int i=0;i<steps;++i){launch();}
    CK(cuEventRecord,e1,nullptr);CK(cuEventSynchronize,e1);float gpu_ms{};CK(cuEventElapsedTime,&gpu_ms,e0,e1);CK(cuMemcpyDtoH,gpu.data(),ptr,sz);
    double total=std::chrono::duration<double,std::milli>(clock::now()-start).count();float error=particle_max_error(cpu,gpu);
    std::cout<<"CUDA device: "<<name<<" (compute "<<major<<'.'<<minor<<")\n"<<std::fixed<<std::setprecision(5);
    std::cout<<"particles,steps,cpu_ms,gpu_kernel_ms,gpu_transfer_plus_kernel_ms,kernel_speedup,max_abs_error\n"<<count<<','<<steps<<','<<cpu_ms<<','<<gpu_ms<<','<<total<<','<<cpu_ms/gpu_ms<<','<<error<<'\n';
    CK(cuEventDestroy,e0);CK(cuEventDestroy,e1);CK(cuMemFree,ptr);CK(cuModuleUnload,module);CK(cuCtxSetCurrent,nullptr);CK(cuDevicePrimaryCtxRelease,device);
    if(error>.005f){std::cerr<<"FAIL CPU/GPU numerical agreement\n";return 2;}std::cout<<"PASS CPU/GPU numerical agreement\n";return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
