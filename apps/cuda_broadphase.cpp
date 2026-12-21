#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <cuda.h>
#include <nvrtc.h>
#include "aether/broadphase.hpp"
#include <algorithm>
#include <random>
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
struct Box {float lo[3],hi[3];};
struct Pair {unsigned a,b;};
__device__ int cell(float x){return min(31,max(0,(int)floorf((x+32.f)*.5f)));}
__device__ void coord(Box b,int& x,int& y,int& z){x=cell((b.lo[0]+b.hi[0])*.5f);y=cell((b.lo[1]+b.hi[1])*.5f);z=cell((b.lo[2]+b.hi[2])*.5f);}
__device__ int index(int x,int y,int z){return x+32*(y+32*z);}
extern "C" __global__ void clear_grid(int* heads,unsigned long long* count){
 int i=blockIdx.x*blockDim.x+threadIdx.x;if(i<32768)heads[i]=-1;if(i==0)*count=0;
}
extern "C" __global__ void bin(const Box* b,int n,int* heads,int* next){
 int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
 int x,y,z;coord(b[i],x,y,z);next[i]=atomicExch(&heads[index(x,y,z)],i);
}
extern "C" __global__ void find_pairs(const Box* b,int n,const int* heads,const int* next,Pair* pairs,unsigned long long* count,unsigned long long limit){
 int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
 Box a=b[i];int x,y,z;coord(a,x,y,z);
 for(int dz=-1;dz<=1;++dz)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
  int xx=x+dx,yy=y+dy,zz=z+dz;if(xx<0||yy<0||zz<0||xx>=32||yy>=32||zz>=32)continue;
  for(int j=heads[index(xx,yy,zz)];j!=-1;j=next[j]){
   if(j<=i)continue;Box q=b[j];bool hit=true;
   for(int k=0;k<3;++k)if(a.lo[k]>q.hi[k]||q.lo[k]>a.hi[k])hit=false;
   if(hit){auto k=atomicAdd(count,1ULL);if(k<limit){pairs[k].a=i;pairs[k].b=j;}}
  }
 }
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
    int count=argc>1?std::stoi(argv[1]):20000;bool dense=argc>2&&std::string(argv[2])=="dense";
    if(count<1||count>(dense?5000:100000))throw std::invalid_argument("usage: aether_cuda_broadphase [count 1..100000] [dense (max 5000)]");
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
    nvrtcProgram prog{};RTC(nvrtcCreateProgram,&prog,source,"broadphase.cu",0,nullptr,nullptr);
    const char* options[]={arch.c_str(),"--fmad=false"};auto rc=nvrtcCompileProgramp(prog,2,options);
    size_t logs{};RTC(nvrtcGetProgramLogSize,prog,&logs);std::vector<char> log(logs?logs:1);RTC(nvrtcGetProgramLog,prog,log.data());if(logs>1)std::cerr<<log.data();rtc(rc,"kernel compile");
    size_t bytes{};RTC(nvrtcGetPTXSize,prog,&bytes);std::vector<char> ptx(bytes);RTC(nvrtcGetPTX,prog,ptx.data());RTC(nvrtcDestroyProgram,&prog);
    CUcontext context{};CK(cuDevicePrimaryCtxRetain,&context,device);CK(cuCtxSetCurrent,context);
    CUmodule module{};CK(cuModuleLoadData,&module,ptx.data());
    struct Box{float lo[3],hi[3];};static_assert(sizeof(Box)==24);static_assert(sizeof(CandidatePair)==8);
    CUfunction clear{},bin{},find{};CK(cuModuleGetFunction,&clear,module,"clear_grid");CK(cuModuleGetFunction,&bin,module,"bin");CK(cuModuleGetFunction,&find,module,"find_pairs");
    std::mt19937 rng(42);std::uniform_int_distribution<int> pos(dense?-256:-1984,dense?256:1984),half(16,48);
    std::vector<Box> box(count);std::vector<Aabb> bounds;bounds.reserve(count);
    for(auto& b:box){for(int k=0;k<3;++k){float p=pos(rng)/64.f,h=half(rng)/64.f;b.lo[k]=p-h;b.hi[k]=p+h;}bounds.push_back({{b.lo[0],b.lo[1],b.lo[2]},{b.hi[0],b.hi[1],b.hi[2]}});}
    using clock=std::chrono::steady_clock;auto start=clock::now();auto cpu=sweep_candidates(bounds);double cpu_ms=std::chrono::duration<double,std::milli>(clock::now()-start).count();
    unsigned long long capacity=std::min<unsigned long long>(8000000,std::max<unsigned long long>(1024,count*128ULL));
    CUdeviceptr input{},heads{},next{},pairs{},counter{};
    CK(cuMemAlloc,&input,box.size()*sizeof(Box));CK(cuMemAlloc,&heads,32768*sizeof(int));CK(cuMemAlloc,&next,count*sizeof(int));CK(cuMemAlloc,&pairs,capacity*sizeof(CandidatePair));CK(cuMemAlloc,&counter,sizeof(unsigned long long));
    void* clear_args[]={&heads,&counter};void* bin_args[]={&input,&count,&heads,&next};void* pair_args[]={&input,&count,&heads,&next,&pairs,&counter,&capacity};
    auto launch=[&](){CK(cuLaunchKernel,clear,128,1,1,256,1,1,0,nullptr,clear_args,nullptr);CK(cuLaunchKernel,bin,(count+255)/256,1,1,256,1,1,0,nullptr,bin_args,nullptr);CK(cuLaunchKernel,find,(count+255)/256,1,1,256,1,1,0,nullptr,pair_args,nullptr);};
    CK(cuMemcpyHtoD,input,box.data(),box.size()*sizeof(Box));launch();CK(cuCtxSynchronize);
    CUevent e0{},e1{};CK(cuEventCreate,&e0,0);CK(cuEventCreate,&e1,0);
    start=clock::now();CK(cuMemcpyHtoD,input,box.data(),box.size()*sizeof(Box));CK(cuEventRecord,e0,nullptr);launch();CK(cuEventRecord,e1,nullptr);CK(cuEventSynchronize,e1);
    float gpu_ms{};CK(cuEventElapsedTime,&gpu_ms,e0,e1);unsigned long long actual{};CK(cuMemcpyDtoH,&actual,counter,sizeof(actual));
    if(actual>capacity)throw std::runtime_error("candidate output overflow; no partial results accepted");
    std::vector<CandidatePair> gpu(static_cast<std::size_t>(actual));if(actual)CK(cuMemcpyDtoH,gpu.data(),pairs,gpu.size()*sizeof(CandidatePair));std::sort(gpu.begin(),gpu.end());
    double total=std::chrono::duration<double,std::milli>(clock::now()-start).count();
    std::cout<<"CUDA device: "<<name<<" (compute "<<major<<'.'<<minor<<")\n"<<std::fixed<<std::setprecision(5);
    std::cout<<"boxes,scenario,candidates,cpu_sweep_ms,gpu_grid_kernel_ms,gpu_transfer_sort_ms,kernel_speedup\n"<<count<<','<<(dense?"dense":"sparse")<<','<<actual<<','<<cpu_ms<<','<<gpu_ms<<','<<total<<','<<cpu_ms/gpu_ms<<'\n';
    CK(cuEventDestroy,e0);CK(cuEventDestroy,e1);for(auto ptr:{input,heads,next,pairs,counter})CK(cuMemFree,ptr);CK(cuModuleUnload,module);CK(cuCtxSetCurrent,nullptr);CK(cuDevicePrimaryCtxRelease,device);
    if(cpu!=gpu){std::cerr<<"FAIL complete candidate pair equality: CPU "<<cpu.size()<<" GPU "<<gpu.size()<<'\n';return 2;}std::cout<<"PASS complete GPU/CPU candidate pair equality\n";return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
