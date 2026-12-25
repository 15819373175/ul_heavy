#pragma once
#include "tools/pitch_diag.hpp"
#include <opencv2/opencv.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <deque>
#include <thread>
#include <mutex>
#include <condition_variable>
namespace pd {
// Writer is independent of planner and ROS callbacks. Prefer metadata over images on overload.
class VisionSink {
  struct Item { J meta; cv::Mat image; };
  std::filesystem::path root;
  std::ofstream log, times;
  cv::VideoWriter avi;
  std::mutex mu;
  std::condition_variable ready;
  std::deque<Item> queue;
  bool stopping=false, video;
  long long index=0, dropped=0, skipped=0, origin=0;
  std::thread worker;
  void write(Item& item) {
    auto& m=item.meta;
    m["video_index"]=nullptr;
    if(video && !item.image.empty()){
      try {
        if(!avi.isOpened() && !avi.open((root/"video.avi").string(),
          cv::VideoWriter::fourcc('M','J','P','G'),30,item.image.size(),item.image.channels()!=1))
          throw std::runtime_error("MJPEG open failed");
        avi.write(item.image);
        auto t=m.at("t_mono_ns").get<long long>();
        if(!index) origin=t;
        times<<(t-origin)*1e-9;
        for(auto& v:m.at("q_wxyz")) times<<" "<<v;
        times<<"\n";
        m["video_index"]=index++;
        if(index%30==0)times.flush();
        if(!times)throw std::runtime_error("video.txt unavailable");
      }catch(const std::exception& e){
        video=false; std::cerr<<"[vision] video disabled: "<<e.what()<<std::endl;
      }
    }
    m["write_done_ns"]=ns();
    log<<m.dump()<<'\n';
    if(m.at("seq").get<long long>()%30==0)log.flush();
    if(!log)throw std::runtime_error("cannot write vision_diag.jsonl");
  }
  void loop(){
    for(;;){
      Item item;
      {
        std::unique_lock<std::mutex> lock(mu);
        ready.wait(lock,[&]{return stopping||!queue.empty();});
        if(queue.empty())return;
        item=std::move(queue.front());queue.pop_front();
      }
      try{write(item);}catch(const std::exception& e){
        std::cerr<<"[vision] writer error: "<<e.what()<<std::endl;
        if(!log)return;
      }
    }
  }
 public:
  VisionSink(std::filesystem::path path,bool enabled):root(path),log(path/"logs/vision_diag.jsonl"),video(enabled){
    if(!log)throw std::runtime_error("vision log open failed");
    if(video){ times.open(root/"video.txt");times.precision(16);if(!times)throw std::runtime_error("video.txt open failed"); }
    worker=std::thread(&VisionSink::loop,this);
  }
  void push(J&& m,cv::Mat image){
    std::lock_guard<std::mutex> lock(mu);
    if(queue.size()>=256){if(++dropped==1)std::cerr<<"[vision] metadata backlog\n";return;}
    if(queue.size()>=8&&!image.empty()){image.release();++skipped;}
    m["dropped_rows"]=dropped;m["skipped_video"]=skipped;
    queue.push_back({std::move(m),std::move(image)});
    ready.notify_one();
  }
  ~VisionSink(){
    {std::lock_guard<std::mutex> lock(mu);stopping=true;}
    ready.notify_one();worker.join();avi.release();
    std::cerr<<"[vision] video frames="<<index<<" skipped="<<skipped<<" dropped rows="<<dropped<<std::endl;
  }
};
}
