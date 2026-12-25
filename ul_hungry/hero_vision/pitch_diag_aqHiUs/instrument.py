from pathlib import Path
def edit(name, changes):
 p=Path(name)
 s='#include "tools/pitch_diag.hpp"\n'+p.read_text()
 for a,b in changes:
  assert a in s,a
  s=s.replace(a,b,1)
 p.write_text(s)
edit('io/gimbal/gimbal_bridge_client.cpp',[
('  orientation_queue_.push({(yaw_angle','  pd::latest.store(pd::ns(receive_time));\n  orientation_queue_.push({(yaw_angle'),
('    const auto [q_a, t_a] = orientation_queue_.pop();','''    const auto [q_a, t_a] = orientation_queue_.pop();
    pd::row["rx_a_ns"]=pd::ns(t_a);
    pd::row["rx_b_ns"]=nullptr;
    pd::row["q_source"]="single";'''),
('    if (t <= t_a) {','''    pd::row["rx_b_ns"]=pd::ns(t_b);
    if (t <= t_a) {
      pd::row["q_source"]="before";'''),
('      return q_a.slerp','''      pd::row["q_source"]="bracket";
      pd::row["ratio_used"]=ratio;
      pd::row["ratio_time"]=t_b>t_a ? double(pd::ns(t)-pd::ns(t_a))/(pd::ns(t_b)-pd::ns(t_a)) : 0.;
      return q_a.slerp''')])
edit('tasks/auto_aim/solver.cpp',[
('  cv::solvePnP(','  const bool solved=cv::solvePnP('),
('  // 平衡不做yaw','''  auto obs=pd::det(armor);
  obs["ok"]=solved;
  if(solved){
    obs["rvec"]= {rvec[0],rvec[1],rvec[2]};
    obs["camera_m"]=pd::vec(xyz_in_camera);
    obs["gimbal_m"]=pd::vec(armor.xyz_in_gimbal);
    obs["world_m"]=pd::vec(armor.xyz_in_world);
    obs["raw_ypr"]=pd::vec(armor.ypr_in_world);
    std::vector<cv::Point2f> pixels;
    cv::projectPoints(object_points,rvec,tvec,camera_matrix_,distort_coeffs_,pixels);
    double sq=0, peak=0;
    for(size_t k=0;k<pixels.size();++k){
      const auto diff=armor.points.at(k)-pixels[k];
      const double err=cv::norm(diff);
      obs["reprojected_px"].push_back({pixels[k].x,pixels[k].y});
      obs["error_px"].push_back(err);
      sq+=err*err; peak=std::max(peak,err);
    }
    obs["rms_px"]=std::sqrt(sq/pixels.size());obs["max_px"]=peak;
  }
  pd::row["pnp"].push_back(obs);
  // 平衡不做yaw''')])
edit('tasks/auto_aim/tracker.cpp',[
('  mark_observation(t);','  pd::row["init_x"]=pd::vec(target_.ekf_x());\n  mark_observation(t);'),
('  target_.predict(t);','  target_.predict(t);\n  pd::row["predict_x"]=pd::vec(target_.ekf_x());'),
('    tools::logger()->debug("[Tracker] Target diverged!");','    pd::row["diverged"]=true;\n    tools::logger()->debug("[Tracker] Target diverged!");')])
edit('tasks/auto_aim/target.cpp',[
('  ekf_.update(z, H, R, h, z_subtract);','''  pd::J u;
  u["plate_index"]=id; u["pnp_index"]=pd::row["pnp"].size()-1;
  u["prior_x"]=pd::vec(ekf_.x);u["prior_var"]=pd::vec(ekf_.P.diagonal());
  const Eigen::VectorXd pred=h(ekf_.x),nu=z_subtract(z,pred);
  const Eigen::MatrixXd S=H*ekf_.P*H.transpose()+R;
  u["measurement"]=pd::vec(z); u["predicted_measurement"]=pd::vec(pred);
  u["innovation"]=pd::vec(nu); u["R_diag"]=pd::vec(R_dig);
  for(int i=0;i<4;++i)u["S"].push_back(pd::vec(S.row(i)));
  u["nis_prior"]=nu.dot(S.ldlt().solve(nu));
  ekf_.update(z, H, R, h, z_subtract);
  u["post_x"]=pd::vec(ekf_.x); u["post_var"]=pd::vec(ekf_.P.diagonal());
  u["post_residual"]=pd::vec(z_subtract(z,h(ekf_.x)));
  u["nis_existing_post"]=ekf_.data.at("nis");
  pd::row["updates"].push_back(u);''')])
