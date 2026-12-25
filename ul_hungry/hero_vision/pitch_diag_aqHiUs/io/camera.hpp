#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <chrono>
#include <cstdint>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>

namespace io
{
class CameraBase
{
public:
  virtual ~CameraBase() = default;
  virtual void read(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp,
    std::uint64_t * frame_id = nullptr) = 0;
};

class Camera
{
public:
  Camera(const std::string & config_path);
  void read(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp,
    std::uint64_t * frame_id = nullptr);

private:
  std::unique_ptr<CameraBase> camera_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP