// Copyright [2015] Takashi Ogura<t.ogura@gmail.com>

#include "cv_camera/capture.h"
#include <sstream>
#include <string>

namespace cv_camera
{

namespace enc = sensor_msgs::image_encodings;

Capture::Capture(ros::NodeHandle &node, const std::string &topic_name,
                 int32_t buffer_size, const std::string &frame_id,
                 const std::string& camera_name)
    : node_(node),
      it_(node_),
      topic_name_(topic_name),
      buffer_size_(buffer_size),
      frame_id_(frame_id),
      device_path_(""),
      device_error_(false),
      info_manager_(node_, camera_name),
      capture_delay_(ros::Duration(node_.param("capture_delay", 0.0))),
      min_age_ms_(std::numeric_limits<double>::max())
{
}

void Capture::loadCameraInfo()
{
  std::string url;
  if (node_.getParam("camera_info_url", url))
  {
    if (info_manager_.validateURL(url))
    {
      info_manager_.loadCameraInfo(url);
    }
  }

  rescale_camera_info_ = node_.param<bool>("rescale_camera_info", false);

  for (int i = 0;; ++i)
  {
    int code = 0;
    double value = 0.0;
    std::stringstream stream;
    stream << "property_" << i << "_code";
    const std::string param_for_code = stream.str();
    stream.str("");
    stream << "property_" << i << "_value";
    const std::string param_for_value = stream.str();
    if (!node_.getParam(param_for_code, code) || !node_.getParam(param_for_value, value))
    {
      break;
    }
    if (!cap_.set(code, value))
    {
      ROS_ERROR_STREAM("Setting with code " << code << " and value " << value << " failed"
                                            << std::endl);
    }
  }
}

void Capture::rescaleCameraInfo(int width, int height)
{
  double width_coeff = static_cast<double>(width) / info_.width;
  double height_coeff = static_cast<double>(height) / info_.height;
  info_.width = width;
  info_.height = height;

  // See http://docs.ros.org/api/sensor_msgs/html/msg/CameraInfo.html for clarification
  info_.K[0] *= width_coeff;
  info_.K[2] *= width_coeff;
  info_.K[4] *= height_coeff;
  info_.K[5] *= height_coeff;

  info_.P[0] *= width_coeff;
  info_.P[2] *= width_coeff;
  info_.P[5] *= height_coeff;
  info_.P[6] *= height_coeff;
}

void Capture::open(int32_t device_id)
{
  cap_.open(device_id);
  if (!cap_.isOpened())
  {
    std::stringstream stream;
    stream << "device_id" << device_id << " cannot be opened";
    throw DeviceError(stream.str());
  }
  pub_ = it_.advertiseCamera(topic_name_, buffer_size_);

  loadCameraInfo();
}

void Capture::open(const std::string &device_path)
{
  device_path_ = device_path;
  pub_ = it_.advertiseCamera(topic_name_, buffer_size_);
  info_pub_ = node_.advertise<sensor_msgs::CameraInfo>("camera_info", 1, true);

  loadCameraInfo();
  info_ = info_manager_.getCameraInfo();
  info_.header.frame_id = frame_id_;
  info_pub_.publish(info_);
}

void Capture::open()
{
  open(0);
}

void Capture::openFile(const std::string &file_path)
{
  cap_.open(file_path);
  if (!cap_.isOpened())
  {
    std::stringstream stream;
    stream << "file " << file_path << " cannot be opened";
    throw DeviceError(stream.str());
  }
  pub_ = it_.advertiseCamera(topic_name_, buffer_size_);

  std::string url;
  if (node_.getParam("camera_info_url", url))
  {
    if (info_manager_.validateURL(url))
    {
      info_manager_.loadCameraInfo(url);
    }
  }
}

bool Capture::capture()
{
  if (device_path_.size())
  {
    if (!pub_.getNumSubscribers())
    {
      if (cap_.isOpened())
      {
        cap_.release();
        info_pub_ = node_.advertise<sensor_msgs::CameraInfo>("camera_info", 1, true);
        info_pub_.publish(info_);
      }
      return false;
    }
    else if (!cap_.isOpened())
    {
      if (!cap_.open(device_path_, cv::CAP_V4L))
      {
        if (!device_error_)
        {
          device_error_ = true;
          ROS_ERROR("device_path %s cannot be opened", device_path_.c_str());
        }
        return false;
      }
      setWidth(info_.width);
      setHeight(info_.height);
      setPropertiesFromParams();
      min_age_ms_ = std::numeric_limits<double>::max();  // latency depends on format and exposure
      info_pub_.shutdown();
      device_error_ = false;
    }
  }

  // V4L never overwrites a filled buffer, so even with 1 buffer it holds a frame from just after the last read;
  // drain it to wait for a fresh one. Video files report 0 and are read in order.
  const bool got_frame = cap_.get(cv::CAP_PROP_BUFFERSIZE) > 0 ? grabLatest() && cap_.retrieve(bridge_.image)
                                                               : cap_.read(bridge_.image);
  if (got_frame)
  {
    ros::Time stamp = ros::Time::now() - capture_delay_;
    bridge_.encoding = bridge_.image.channels() == 3 ? enc::BGR8 : enc::MONO8;
    bridge_.header.stamp = stamp;
    bridge_.header.frame_id = frame_id_;

    info_ = info_manager_.getCameraInfo();
    if (info_.height == 0 && info_.width == 0)
    {
      info_.height = bridge_.image.rows;
      info_.width = bridge_.image.cols;
    }
    else if (info_.height != bridge_.image.rows || info_.width != bridge_.image.cols)
    {
      if (rescale_camera_info_)
      {
        int old_width = info_.width;
        int old_height = info_.height;
        rescaleCameraInfo(bridge_.image.cols, bridge_.image.rows);
        ROS_INFO_ONCE("Camera calibration automatically rescaled from %dx%d to %dx%d",
                      old_width, old_height, bridge_.image.cols, bridge_.image.rows);
      }
      else
      {
        ROS_WARN_ONCE("Calibration resolution %dx%d does not match camera resolution %dx%d. "
                      "Use rescale_camera_info param for rescaling",
                      info_.width, info_.height, bridge_.image.cols, bridge_.image.rows);

        if (device_path_.size())
        {
          cap_.release();
          return false;
        }
      }
    }
    info_.header.stamp = stamp;
    info_.header.frame_id = frame_id_;

    return true;
  }
  cap_.release();
  return false;
}

void Capture::publish()
{
  pub_.publish(*getImageMsgPtr(), info_);
}

bool Capture::setPropertyFromParam(int property_id, const std::string &param_name)
{
  if (cap_.isOpened())
  {
    double value = 0.0;
    if (node_.getParam(param_name, value))
    {
      ROS_INFO("setting property %s = %lf", param_name.c_str(), value);
      return cap_.set(property_id, value);
    }
  }
  return true;
}

bool Capture::grabLatest()
{
  // after the queued frames are drained, the next grab waits for a new one, so this many grabs always ends fresh
  const int max_grabs = static_cast<int>(cap_.get(cv::CAP_PROP_BUFFERSIZE)) + 1;
  const double fps = cap_.get(cv::CAP_PROP_FPS);
  // shortcut: nominal period, so a frame slowed by auto-exposure can be dropped when the loop is late;
  // measure it from consecutive timestamps if that shows up
  // FPS is -1 if the driver can't report it; assume 30 rather than treating every frame as stale
  const double period_ms = 1000.0 / (fps > 0 ? fps : 30.0);
  for (int i = 0; i < max_grabs; ++i)
  {
    if (!cap_.grab())
    {
      return false;
    }
    // V4L2 buffer timestamp (CLOCK_MONOTONIC, same clock as SteadyTime). uvcvideo stamps the start of exposure, so even
    // a just-arrived frame is exposure + transfer old; the smallest recent age is that latency
    const double age_ms = ros::SteadyTime::now().toSec() * 1000.0 - cap_.get(cv::CAP_PROP_POS_MSEC);
    if (std::abs(age_ms) > 1000.0)
    {
      ROS_WARN_ONCE("Camera frame timestamp is %.0f ms from now: not on the monotonic clock?", age_ms);
    }
    // creep up 0.1 ms per grab so a longer exposure (dark scene) raises it; a fresh frame pulls it straight back down
    min_age_ms_ = std::min(min_age_ms_ + 0.1, age_ms);
    // queued for less than a period past that latency means no newer frame exists
    if (age_ms < min_age_ms_ + period_ms)
    {
      break;
    }
  }
  return true;
}

void Capture::setPropertiesFromParams()
{
  setPropertyFromParam(cv::CAP_PROP_POS_MSEC, "cv_cap_prop_pos_msec");
  setPropertyFromParam(cv::CAP_PROP_POS_AVI_RATIO, "cv_cap_prop_pos_avi_ratio");
  setPropertyFromParam(cv::CAP_PROP_FRAME_WIDTH, "cv_cap_prop_frame_width");
  setPropertyFromParam(cv::CAP_PROP_FRAME_HEIGHT, "cv_cap_prop_frame_height");
  setPropertyFromParam(cv::CAP_PROP_FPS, "cv_cap_prop_fps");
  setPropertyFromParam(cv::CAP_PROP_FOURCC, "cv_cap_prop_fourcc");
  setPropertyFromParam(cv::CAP_PROP_FRAME_COUNT, "cv_cap_prop_frame_count");
  setPropertyFromParam(cv::CAP_PROP_FORMAT, "cv_cap_prop_format");
  setPropertyFromParam(cv::CAP_PROP_MODE, "cv_cap_prop_mode");
  setPropertyFromParam(cv::CAP_PROP_BRIGHTNESS, "cv_cap_prop_brightness");
  setPropertyFromParam(cv::CAP_PROP_CONTRAST, "cv_cap_prop_contrast");
  setPropertyFromParam(cv::CAP_PROP_SATURATION, "cv_cap_prop_saturation");
  setPropertyFromParam(cv::CAP_PROP_HUE, "cv_cap_prop_hue");
  setPropertyFromParam(cv::CAP_PROP_GAIN, "cv_cap_prop_gain");
  setPropertyFromParam(cv::CAP_PROP_EXPOSURE, "cv_cap_prop_exposure");
  setPropertyFromParam(cv::CAP_PROP_CONVERT_RGB, "cv_cap_prop_convert_rgb");

  setPropertyFromParam(cv::CAP_PROP_RECTIFICATION, "cv_cap_prop_rectification");
  setPropertyFromParam(cv::CAP_PROP_ISO_SPEED, "cv_cap_prop_iso_speed");
  setPropertyFromParam(cv::CAP_PROP_WHITE_BALANCE_BLUE_U, "cv_cap_prop_white_balance_u");
  setPropertyFromParam(cv::CAP_PROP_WHITE_BALANCE_RED_V, "cv_cap_prop_white_balance_v");
  setPropertyFromParam(cv::CAP_PROP_BUFFERSIZE, "cv_cap_prop_buffersize");
}

} // namespace cv_camera
