#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <cuda.h>
#include <nvrtc.h>
#include "aether/cuda_broadphase.hpp"
#include <numeric>
#include <cmath>
#include <limits>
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
struct Box {double lo[3],hi[3];int x,y,z,pad;};
struct Pair {unsigned a,b;};
__device__ void coord(Box b,int& x,int& y,int& z){x=b.x;y=b.y;z=b.z;}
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
namespace {
std::filesystem::path nvrtc_path(){
    wchar_t cuda[32768];DWORD n=GetEnvironmentVariableW(L"CUDA_PATH",cuda,32768);
    if(!n||n>=32768)throw std::runtime_error("CUDA_PATH unavailable");
    for(auto dir:{std::filesystem::path(cuda)/L"bin"/L"x64",std::filesystem::path(cuda)/L"bin"}){
        if(!std::filesystem::exists(dir))continue;
        for(const auto& p:std::filesystem::directory_iterator(dir)){
            auto name=p.path().filename().wstring();
            if(name.rfind(L"nvrtc64_",0)==0&&p.path().extension()==L".dll")return p.path();
        }
    }
    throw std::runtime_error("NVRTC DLL not found");
}
struct Box{double lo[3],hi[3];int x,y,z,pad;};
static_assert(sizeof(Box)==64);static_assert(sizeof(CandidatePair)==8);
}
struct aether::CudaBroadphase::Impl{
 Dll driver{L"nvcuda.dll"},compiler{nvrtc_path().c_str()};
 decltype(&cuInit) cuInitp=driver.get<decltype(&cuInit)>("cuInit");
 decltype(&cuDeviceGet) cuDeviceGetp=driver.get<decltype(&cuDeviceGet)>("cuDeviceGet");
 decltype(&cuDeviceGetName) cuDeviceGetNamep=driver.get<decltype(&cuDeviceGetName)>("cuDeviceGetName");
 decltype(&cuDeviceGetAttribute) cuDeviceGetAttributep=driver.get<decltype(&cuDeviceGetAttribute)>("cuDeviceGetAttribute");
 decltype(&cuDevicePrimaryCtxRetain) cuDevicePrimaryCtxRetainp=driver.get<decltype(&cuDevicePrimaryCtxRetain)>("cuDevicePrimaryCtxRetain");
 decltype(&cuDevicePrimaryCtxRelease) cuDevicePrimaryCtxReleasep=driver.get<decltype(&cuDevicePrimaryCtxRelease)>("cuDevicePrimaryCtxRelease_v2");
 decltype(&cuCtxPushCurrent) cuCtxPushCurrentp=driver.get<decltype(&cuCtxPushCurrent)>("cuCtxPushCurrent_v2");
 decltype(&cuCtxPopCurrent) cuCtxPopCurrentp=driver.get<decltype(&cuCtxPopCurrent)>("cuCtxPopCurrent_v2");
 decltype(&cuModuleLoadData) cuModuleLoadDatap=driver.get<decltype(&cuModuleLoadData)>("cuModuleLoadData");
 decltype(&cuModuleUnload) cuModuleUnloadp=driver.get<decltype(&cuModuleUnload)>("cuModuleUnload");
 decltype(&cuModuleGetFunction) cuModuleGetFunctionp=driver.get<decltype(&cuModuleGetFunction)>("cuModuleGetFunction");
 decltype(&cuMemAlloc) cuMemAllocp=driver.get<decltype(&cuMemAlloc)>("cuMemAlloc_v2");
 decltype(&cuMemFree) cuMemFreep=driver.get<decltype(&cuMemFree)>("cuMemFree_v2");
 decltype(&cuMemcpyHtoD) cuMemcpyHtoDp=driver.get<decltype(&cuMemcpyHtoD)>("cuMemcpyHtoD_v2");
 decltype(&cuMemcpyDtoH) cuMemcpyDtoHp=driver.get<decltype(&cuMemcpyDtoH)>("cuMemcpyDtoH_v2");
 decltype(&cuLaunchKernel) cuLaunchKernelp=driver.get<decltype(&cuLaunchKernel)>("cuLaunchKernel");
 decltype(&cuCtxSynchronize) cuCtxSynchronizep=driver.get<decltype(&cuCtxSynchronize)>("cuCtxSynchronize");
 decltype(&nvrtcCreateProgram) nvrtcCreateProgramp=compiler.get<decltype(&nvrtcCreateProgram)>("nvrtcCreateProgram");
 decltype(&nvrtcCompileProgram) nvrtcCompileProgramp=compiler.get<decltype(&nvrtcCompileProgram)>("nvrtcCompileProgram");
 decltype(&nvrtcGetProgramLogSize) nvrtcGetProgramLogSizep=compiler.get<decltype(&nvrtcGetProgramLogSize)>("nvrtcGetProgramLogSize");
 decltype(&nvrtcGetProgramLog) nvrtcGetProgramLogp=compiler.get<decltype(&nvrtcGetProgramLog)>("nvrtcGetProgramLog");
 decltype(&nvrtcGetPTXSize) nvrtcGetPTXSizep=compiler.get<decltype(&nvrtcGetPTXSize)>("nvrtcGetPTXSize");
 decltype(&nvrtcGetPTX) nvrtcGetPTXp=compiler.get<decltype(&nvrtcGetPTX)>("nvrtcGetPTX");
 decltype(&nvrtcDestroyProgram) nvrtcDestroyProgramp=compiler.get<decltype(&nvrtcDestroyProgram)>("nvrtcDestroyProgram");

 CUdevice device{};CUcontext context{};CUmodule module{};CUfunction clear{},bin{},find{};
 CUdeviceptr input{},heads{},next{},pairs{},counter{};
 std::size_t body_capacity{},pair_capacity{},max_pairs;std::string name;
 struct Guard{Impl& d;explicit Guard(Impl& p):d(p){ck(d.cuCtxPushCurrentp(d.context),"push context");}~Guard(){CUcontext c{};d.cuCtxPopCurrentp(&c);}};
 explicit Impl(std::size_t limit):max_pairs(limit){
  if(!limit||limit>8000000)throw std::invalid_argument("CUDA pair limit must be 1..8000000");
  try{
   CK(cuInit,0);CK(cuDeviceGet,&device,0);char label[256]{};CK(cuDeviceGetName,label,sizeof(label),device);name=label;
   int major{},minor{};CK(cuDeviceGetAttribute,&major,CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR,device);CK(cuDeviceGetAttribute,&minor,CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR,device);
   std::string arch="--gpu-architecture=compute_"+std::to_string(major)+std::to_string(minor);
   nvrtcProgram prog{};RTC(nvrtcCreateProgram,&prog,source,"aether_grid.cu",0,nullptr,nullptr);
   std::vector<char> ptx;
   try{
     const char* opts[]={arch.c_str(),"--fmad=false"};
     auto result=nvrtcCompileProgramp(prog,2,opts);
     if(result!=NVRTC_SUCCESS){size_t n{};RTC(nvrtcGetProgramLogSize,prog,&n);std::vector<char> log(n+1);RTC(nvrtcGetProgramLog,prog,log.data());throw std::runtime_error(log.data());}
     size_t n{};RTC(nvrtcGetPTXSize,prog,&n);ptx.resize(n);RTC(nvrtcGetPTX,prog,ptx.data());
   }catch(...){nvrtcDestroyProgramp(&prog);throw;}
   RTC(nvrtcDestroyProgram,&prog);
   CK(cuDevicePrimaryCtxRetain,&context,device);Guard guard(*this);
   CK(cuModuleLoadData,&module,ptx.data());CK(cuModuleGetFunction,&clear,module,"clear_grid");CK(cuModuleGetFunction,&bin,module,"bin");CK(cuModuleGetFunction,&find,module,"find_pairs");
   CK(cuMemAlloc,&heads,32768*sizeof(int));CK(cuMemAlloc,&counter,sizeof(unsigned long long));
  }catch(...){cleanup();throw;}
 }
 void cleanup()noexcept{
  if(!context)return;
  if(cuCtxPushCurrentp(context)==CUDA_SUCCESS){for(auto ptr:{input,heads,next,pairs,counter})if(ptr)cuMemFreep(ptr);if(module)cuModuleUnloadp(module);CUcontext old{};cuCtxPopCurrentp(&old);}
  cuDevicePrimaryCtxReleasep(device);context=nullptr;
 }
 ~Impl(){cleanup();}
 void free_buffer(CUdeviceptr& p){if(p){CK(cuMemFree,p);p=0;}}
 std::vector<CandidatePair> run(const std::vector<Aabb>& b){
  if(b.size()<2)return {};
  if(b.size()>100000)throw std::runtime_error("CUDA box limit exceeded");
  double low[3]={INFINITY,INFINITY,INFINITY},high[3]={-INFINITY,-INFINITY,-INFINITY},width=1e-9;
  std::vector<Box> data(b.size());
  for(std::size_t i=0;i<b.size();++i){
   auto& x=data[i];x.lo[0]=b[i].min.x;x.lo[1]=b[i].min.y;x.lo[2]=b[i].min.z;x.hi[0]=b[i].max.x;x.hi[1]=b[i].max.y;x.hi[2]=b[i].max.z;
   for(int k=0;k<3;++k){if(!std::isfinite(x.lo[k])||!std::isfinite(x.hi[k])||x.lo[k]>x.hi[k])throw std::runtime_error("invalid CUDA AABB");double c=std::midpoint(x.lo[k],x.hi[k]);low[k]=std::min(low[k],c);high[k]=std::max(high[k],c);width=std::max(width,x.hi[k]-x.lo[k]);}
  }
  for(int k=0;k<3;++k)width=std::max(width,(high[k]-low[k])/30);
  width*=1.01;if(!std::isfinite(width))throw std::runtime_error("CUDA domain too large");
  for(auto& x:data){int cells[3]{};for(int k=0;k<3;++k){double q=(std::midpoint(x.lo[k],x.hi[k])-low[k])/width;if(!std::isfinite(q)||q<0||q>31)throw std::runtime_error("CUDA cell out of range");cells[k]=int(q);}x.x=cells[0];x.y=cells[1];x.z=cells[2];}
  Guard guard(*this);
  if(b.size()>body_capacity){body_capacity=0;free_buffer(input);free_buffer(next);CK(cuMemAlloc,&input,b.size()*sizeof(Box));CK(cuMemAlloc,&next,b.size()*sizeof(int));body_capacity=b.size();}
  unsigned long long limit=std::min(max_pairs,std::max<std::size_t>(1024,b.size()*128));
  if(limit>pair_capacity){pair_capacity=0;free_buffer(pairs);CK(cuMemAlloc,&pairs,limit*sizeof(CandidatePair));pair_capacity=limit;}
  int count=int(b.size());CK(cuMemcpyHtoD,input,data.data(),data.size()*sizeof(Box));
  void* clear_args[]={&heads,&counter};void* bin_args[]={&input,&count,&heads,&next};void* pair_args[]={&input,&count,&heads,&next,&pairs,&counter,&limit};
  CK(cuLaunchKernel,clear,128,1,1,256,1,1,0,nullptr,clear_args,nullptr);
  CK(cuLaunchKernel,bin,(count+255)/256,1,1,256,1,1,0,nullptr,bin_args,nullptr);
  CK(cuLaunchKernel,find,(count+255)/256,1,1,256,1,1,0,nullptr,pair_args,nullptr);
  CK(cuCtxSynchronize);unsigned long long actual{};CK(cuMemcpyDtoH,&actual,counter,sizeof(actual));
  if(actual>limit)throw std::runtime_error("CUDA candidate overflow; discarded complete result");
  std::vector<CandidatePair> result(static_cast<std::size_t>(actual));if(actual)CK(cuMemcpyDtoH,result.data(),pairs,result.size()*sizeof(CandidatePair));
  std::sort(result.begin(),result.end());return result;
 }
};
aether::CudaBroadphase::CudaBroadphase(std::size_t limit):impl_(std::make_unique<Impl>(limit)){}
aether::CudaBroadphase::~CudaBroadphase()=default;
std::vector<aether::CandidatePair> aether::CudaBroadphase::candidates(const std::vector<Aabb>& b){return impl_->run(b);}
std::string aether::CudaBroadphase::device_name()const{return impl_->name;}
