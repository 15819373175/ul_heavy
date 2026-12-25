#pragma once
#include <nlohmann/json.hpp>
#include <chrono>
#include <vector>
#include <atomic>
namespace pd {
using J=nlohmann::json;
using Clock=std::chrono::steady_clock;
inline long long ns(Clock::time_point t=Clock::now()){
 return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}
inline thread_local bool active=false;
inline thread_local J row;
inline std::atomic<long long> latest{0};
template<class V> J vec(const V& v){
 J a=J::array(); for(int i=0;i<v.size();++i)a.push_back(v(i));return a;
}
template<class A> J det(const A& a){
 J pts=J::array();for(auto p:a.points)pts.push_back({p.x,p.y});
 return {{"corners_px",pts},{"confidence",a.confidence},{"name",int(a.name)},{"type",int(a.type)},{"color",int(a.color)}};
}
}
