from pathlib import Path
def sub(file,a,b):
 p=Path(file);s=p.read_text();assert a in s,a;p.write_text(s.replace(a,b,1))
sub("io/hikrobot/hikrobot.hpp","std::uint64_t frame_id{0};","std::uint64_t frame_id{0}, device_ticks{0}; std::int64_t host_raw{0}; float exp_us{0};")
f="io/hikrobot/hikrobot.cpp"
sub(f,'#include "hikrobot.hpp"','#include "hikrobot.hpp"\n#include "tools/pitch_diag.hpp"')
sub(f,'  img = data.img;', '''  pd::row["camera_ticks"]=data.device_ticks;
  pd::row["sdk_host_raw"]=data.host_raw;
  pd::row["exposure_us"]=data.exp_us;
  img = data.img;''')
sub(f,'queue_.push({img, timestamp, static_cast<std::uint64_t>(raw.stFrameInfo.nFrameNum)});','''const auto &fi=raw.stFrameInfo;
      if(img.data==raw.pBufAddr) img=img.clone();
      queue_.push({img, timestamp, static_cast<std::uint64_t>(fi.nFrameNum),
                   (std::uint64_t(fi.nDevTimeStampHigh)<<32)|fi.nDevTimeStampLow,
                   fi.nHostTimeStamp,fi.fExposureTime});''')
f='src/pitch_capture.cpp'
sub(f,'   if(test) img=', '   pd::row=pd::J::object();\n   if(test) img=')
sub(f,'   j={{"video_index"', '   j.update(pd::J{{"video_index"')
sub(f,'{"diverged",false}};', '{"diverged",false}});')
sub(f,'opt.output_root=test?"pitch_diag_aqHiUs/selftest"', 'opt.output_root=test?"pitch_diag_aqHiUs/selftest"')
sub('tools/ul_comm.hpp','struct FeedbackRxSample\n{','struct FeedbackRxSample\n{\n  std::int64_t ros_stamp_ns{0},ros_received_ns{0};')
sub('io/gimbal/gimbal_bridge_client.cpp','      sample.seq = ++rx23_seq_;','''      sample.ros_stamp_ns=rclcpp::Time(message.stamp).nanoseconds();
      sample.ros_received_ns=node_->now().nanoseconds();
      sample.seq = ++rx23_seq_;''')
sub('tools/ul_run_logger.cpp','  auto value = base_event_locked("0x23_rx", sample.mono_ns);','''  auto value = base_event_locked("0x23_rx", sample.mono_ns);
  value["ros_stamp_ns"]=sample.ros_stamp_ns;
  value["ros_received_ns"]=sample.ros_received_ns;''')
