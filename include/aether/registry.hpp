#pragma once
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <typeindex>
#include <unordered_map>
#include <map>
#include <utility>
#include <vector>
namespace aether {
// Type-erased sparse component stores; IDs are unique within a Registry.
class Registry {
public:
 using Id=std::uint64_t;
 Id create(){if(next_==std::numeric_limits<Id>::max())throw std::overflow_error("entity limit");alive_.emplace(next_,true);return next_++;}
 bool alive(Id id)const{return alive_.contains(id);}
 void destroy(Id id){require(id);for(auto& [key,store]:stores_)store->erase(id);alive_.erase(id);}
 std::size_t size()const{return alive_.size();}
 template<class T,class... Args>T& emplace(Id id,Args&&... args){
    require(id);auto& s=storage<T>();auto [it,inserted]=s.values.try_emplace(id,std::forward<Args>(args)...);
    if(!inserted)throw std::invalid_argument("component already exists");
    return it->second;
 }
 template<class T>bool has(Id id)const{auto it=stores_.find(typeid(T));return alive(id)&&it!=stores_.end()&&static_cast<const Store<T>*>(it->second.get())->values.contains(id);}
 template<class T>T& get(Id id){require(id);return storage<T>().values.at(id);}
 template<class T>const T& get(Id id)const{require(id);return static_cast<const Store<T>*>(stores_.at(typeid(T)).get())->values.at(id);}
 template<class T>void remove(Id id){require(id);auto it=stores_.find(typeid(T));if(it!=stores_.end())it->second->erase(id);}
 template<class... C>std::vector<Id> view()const{std::vector<Id> out;for(auto [id,v]:alive_)if((has<C>(id)&&...))out.push_back(id);return out;}
private:
 struct Base{virtual ~Base()=default;virtual void erase(Id)=0;};
 template<class T>struct Store:Base{std::unordered_map<Id,T> values;void erase(Id id)override{values.erase(id);}};
 template<class T>Store<T>& storage(){auto it=stores_.find(typeid(T));if(it==stores_.end())it=stores_.emplace(typeid(T),std::make_unique<Store<T>>()).first;return *static_cast<Store<T>*>(it->second.get());}
 void require(Id id)const{if(!alive(id))throw std::out_of_range("unknown entity");}
 Id next_{1};std::map<Id,bool> alive_;std::unordered_map<std::type_index,std::unique_ptr<Base>> stores_;
};
}
