#pragma once
#include "aether/scene.hpp"
#include <deque>
#include <utility>
#include <stdexcept>
namespace aether {
// Snapshot history of editor transactions, not simulation time. Restoring invalidates references.
class SceneHistory {
public:
 explicit SceneHistory(std::size_t max_snapshots=32):limit_(max_snapshots){if(!limit_)throw std::invalid_argument("zero history limit");}
 void commit(Scene& current,Scene next){push(undo_,current);current=std::move(next);redo_.clear();}
 bool undo(Scene& current){if(undo_.empty())return false;push(redo_,current);current=std::move(undo_.back());undo_.pop_back();return true;}
 bool redo(Scene& current){if(redo_.empty())return false;push(undo_,current);current=std::move(redo_.back());redo_.pop_back();return true;}
 void clear(){undo_.clear();redo_.clear();}
 std::size_t undo_count()const{return undo_.size();}
 std::size_t redo_count()const{return redo_.size();}
private:
 std::size_t limit_;std::deque<Scene> undo_,redo_;
 void push(std::deque<Scene>& q,const Scene& scene){q.push_back(scene);if(q.size()>limit_)q.pop_front();}
};
}
