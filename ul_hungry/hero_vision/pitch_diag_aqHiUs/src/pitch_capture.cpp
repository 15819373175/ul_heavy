#include "tools/pitch_diag.hpp"
#include "tools/ul_run_logger.hpp"
#include "tools/exiter.hpp"
#include "io/camera.hpp"
#include "io/gimbal/gimbal_bridge_client.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <iomanip>
#include <memory>

int main(int argc,char**argv) try {
 if(argc!=3){std::cerr<<"usage: pitch_capture <label> <seconds>\n";return 2;}
 std::string label=argv[1];
 bool test=label=="selftest";
 int seconds=std::stoi(argv[2]);
 if(seconds<1||seconds>300||label.empty()||label.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_-")!=std::string::npos)return 2;
 tools::Exiter exit_signal;
 tools::RunOptions opt;
 opt.output_root=test?"pitch_diag_aqHiUs/selftest":"pitch_runs/"+label;
 opt.config_path="configs/standard3.yaml";
 opt.ul_config_path="configs/ul_bridge_client.yaml";
 opt.record_video=true;
 opt.invocation="pitch_capture "+label+" "+argv[2];
 tools::RunLogger run(opt);
 auto dir=run.run_dir();
 std::cout<<"CAPTURE "<<dir<<"  video=ON  control=OFF"<<std::endl;
 std::ofstream idx(dir/"video.txt");
 idx.exceptions(std::ios::badbit|std::ios::failbit);
 idx<<"video_index camera_frame_id camera_mono_ns qw qx qy qz\n";
 cv::VideoWriter video;
 auto_aim::Solver solver(opt.config_path);
 auto_aim::Tracker tracker(opt.config_path,solver);
 std::unique_ptr<io::GimbalBridgeClient> bridge;
 std::unique_ptr<io::Camera> cam;
 std::unique_ptr<auto_aim::YOLO> yolo;
 if(!test){
   bridge=std::make_unique<io::GimbalBridgeClient>(opt.ul_config_path);
   bridge->set_comm_callbacks({{},[&](const tools::ul::FeedbackRxSample& s){run.log_feedback_rx(s);},{}});
   yolo=std::make_unique<auto_aim::YOLO>(opt.config_path,false);
   cam=std::make_unique<io::Camera>(opt.config_path);
 }
 auto begin=pd::Clock::now();
 int n=0,detected=0,pn=0,updates=0,synced=0;
 while(!exit_signal.exit() && (test?n<12:(n==0||pd::Clock::now()-begin<std::chrono::seconds(seconds)))){
   cv::Mat img;
   uint64_t id=n;
   auto t=begin+std::chrono::milliseconds(33*n);
   pd::row=pd::J::object();
   if(test) img=cv::Mat::zeros(480,640,CV_8UC3);
   else cam->read(img,t,&id);
   if(img.empty())continue;
   if(n==0)begin=pd::Clock::now();
   auto &j=pd::row;
   j.update(pd::J{{"video_index",n},{"camera_frame_id",id},{"t_mono_ns",pd::ns(t)},{"read_ns",pd::ns()},
      {"q_source",test?"synthetic":"identity"},{"detections",pd::J::array()},
      {"pnp",pd::J::array()},{"updates",pd::J::array()},{"diverged",false}});
   Eigen::Quaterniond q=Eigen::Quaterniond::Identity();
   if(!test){
     bridge->set_current_frame_id(id);
     q=bridge->q(t);
     long long rx=pd::latest.load();
     j["online"]=bridge->is_gimbal_alive();
     if(rx){j["latest_rx_ns"]=rx;j["image_minus_rx_ms"]=(pd::ns(t)-rx)*1e-6;}
     if(rx && bridge->is_gimbal_alive())++synced;
   }
   j["q_wxyz"]={q.w(),q.x(),q.y(),q.z()};j["q_done_ns"]=pd::ns();
   solver.set_R_gimbal2world(q);
   std::list<auto_aim::Armor> a;
   if(test){
      std::vector<cv::Point2f> pts={{730,600},{863,601},{864,657},{730,656}};
      a.emplace_back(0,3,0.99f,cv::Rect(730,600,134,57),pts);
      a.back().priority=static_cast<auto_aim::ArmorPriority>(0);
   }else a=yolo->detect(img);
   j["detect_done_ns"]=pd::ns();
   if(!a.empty())++detected;
   for(const auto& item:a)j["detections"].push_back(pd::det(item));
   auto targets=tracker.track(a,t);
   j["track_done_ns"]=pd::ns();
   j["state"]=tracker.state();
   if(!targets.empty())j["track_x"]=pd::vec(targets.front().ekf_x());
   pn+=j["pnp"].size(); updates+=j["updates"].size();
   if(!video.isOpened()&&!video.open((dir/"video.avi").string(),cv::VideoWriter::fourcc('M','J','P','G'),30,img.size(),img.channels()!=1))throw std::runtime_error("video open failed");
   video.write(img);
   idx<<n<<" "<<id<<" "<<pd::ns(t)<<" "<<std::setprecision(16)<<q.w()<<" "<<q.x()<<" "<<q.y()<<" "<<q.z()<<"\n";
   j["write_done_ns"]=pd::ns();run.log_telemetry(j);
   if(++n%30==0||n==1){
     idx.flush();
     std::cout<<"frames="<<n<<" detected="<<detected<<" pnp="<<pn<<" updates="<<updates<<" online_frames="<<synced<<" state="<<tracker.state()<<std::endl;
     if(std::filesystem::space(dir).available<2000000000ULL)throw std::runtime_error("low disk");
   }
 }
 video.release();idx.close();
 std::cout<<"FINISHED frames="<<n<<" pnp="<<pn<<" updates="<<updates<<" online_frames="<<synced<<" "<<dir<<std::endl;
 return n?0:1;
}catch(const std::exception &e){std::cerr<<e.what()<<std::endl;return 1;}
