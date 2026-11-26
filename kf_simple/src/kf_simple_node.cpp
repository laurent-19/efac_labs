// kf_simple - a minimal Kalman filter on the AD-3DSMARTCAM1 (ROS 1 Melodic)
//
// Tracks the DISTANCE to whatever is in the centre of the view.
//   depth image -> measurement z = median depth of the centre patch [m]
//   Kalman filter, state x = [d, v] (distance [m], speed [m/s]), constant velocity
//   /kf_simple/image (1280x360), two views side by side:
//     left:  RGB image with the centre box and the KF result
//     right: plot of the last 30 s: measurements, estimate, 2-sigma band
//   (the raw camera streams are shown in RViz)
//
// No cv_bridge: on the Jetson the apt cv_bridge is built for OpenCV 3.2 but the
// system OpenCV is 4.1, so the image data is wrapped in a cv::Mat by hand.

#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

static cv::KalmanFilter kf(2, 1, 0, CV_32F);  // 2 states [d, v], 1 measurement [d]
static double accel_noise, meas_noise;        // sigma_a [m/s^2] -> Q, sigma_m [m] -> R
static bool initialized = false;
static ros::Time last_stamp;
static sensor_msgs::ImageConstPtr last_rgb;
static ros::Publisher pub;

struct Sample { float z; bool valid; float d, sigma; };
static std::deque<Sample> history;  // last N filter steps, for the plot
static const size_t N = 60;         // 60 frames at ~2 Hz = ~30 s

// RGB: just keep the latest frame, it is only used for display
void rgbCallback(const sensor_msgs::ImageConstPtr &msg) { last_rgb = msg; }

// Measurement: median of the valid pixels in the centre 40x40 patch, in metres
bool measure(const sensor_msgs::Image &msg, float &z)
{
  cv::Mat depth(msg.height, msg.width, CV_16UC1, const_cast<uint8_t *>(msg.data.data()), msg.step);
  cv::Mat patch = depth(cv::Rect(msg.width / 2 - 20, msg.height / 2 - 20, 40, 40));

  std::vector<uint16_t> v;
  for (int r = 0; r < patch.rows; ++r)
    for (int c = 0; c < patch.cols; ++c)
      if (patch.at<uint16_t>(r, c) > 0) v.push_back(patch.at<uint16_t>(r, c));  // 0 = no depth

  if (v.size() < 400) return false;  // fewer than 25% valid pixels: no measurement
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  z = v[v.size() / 2] / 1000.0f;  // mm -> m
  return true;
}

// Left view: RGB image + centre box (the RGB and depth sensors point the same way,
// so the centre of the RGB image is roughly where the depth patch looks)
void drawCamera(cv::Mat out, bool valid)
{
  if (!last_rgb || last_rgb->encoding != "rgb8") {
    cv::putText(out, "waiting for RGB ...", cv::Point(200, 180), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(200, 200, 200), 1);
    return;
  }
  cv::Mat rgb(last_rgb->height, last_rgb->width, CV_8UC3,
              const_cast<uint8_t *>(last_rgb->data.data()), last_rgb->step);
  cv::resize(rgb, out, out.size(), 0, 0, cv::INTER_AREA);  // writes into the left half

  const Sample &s = history.back();
  cv::Scalar color = valid ? cv::Scalar(0, 255, 0) : cv::Scalar(255, 160, 0);
  cv::rectangle(out, cv::Rect(out.cols / 2 - 25, out.rows / 2 - 25, 50, 50), color, 2);
  char buf[64];
  snprintf(buf, sizeof(buf), "KF %.2f m", s.d);
  cv::putText(out, buf, cv::Point(out.cols / 2 - 40, out.rows / 2 + 50), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 0), 3);
  cv::putText(out, buf, cv::Point(out.cols / 2 - 40, out.rows / 2 + 50), cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 1);
}

// Right view: grey band = estimate +-2 sigma, blue line = estimate, red dots = measurements
void drawPlot(cv::Mat out, float v, const char *step, bool valid)
{
  const int W = out.cols, H = out.rows, x0 = 60, x1 = W - 15, y0 = 70, y1 = H - 30;

  // vertical range: fit all values, at least 10 cm
  float lo = 1e9f, hi = -1e9f;
  for (const Sample &s : history) {
    lo = std::min(lo, s.d - 2 * s.sigma); hi = std::max(hi, s.d + 2 * s.sigma);
    if (s.valid) { lo = std::min(lo, s.z); hi = std::max(hi, s.z); }
  }
  float mid = (lo + hi) / 2, half = std::max((hi - lo) / 2 * 1.1f, 0.05f);
  lo = mid - half; hi = mid + half;

  auto px = [&](size_t i) { return x0 + int(i * (x1 - x0) / (N - 1)); };
  auto py = [&](float m) { return y1 - int((m - lo) / (hi - lo) * (y1 - y0)); };

  // axes and labels
  cv::rectangle(out, cv::Point(x0, y0), cv::Point(x1, y1), cv::Scalar(90, 90, 90), 1);
  char buf[96];
  snprintf(buf, sizeof(buf), "%.2f m", hi);
  cv::putText(out, buf, cv::Point(2, y0 + 5), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(200, 200, 200), 1);
  snprintf(buf, sizeof(buf), "%.2f m", lo);
  cv::putText(out, buf, cv::Point(2, y1), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(200, 200, 200), 1);
  cv::putText(out, "-30 s", cv::Point(x0, H - 10), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(200, 200, 200), 1);
  cv::putText(out, "now", cv::Point(x1 - 25, H - 10), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(200, 200, 200), 1);

  // the newest sample is at the right edge
  size_t off = N - history.size();
  std::vector<cv::Point> band, line;
  for (size_t i = 0; i < history.size(); ++i) band.push_back(cv::Point(px(off + i), py(history[i].d + 2 * history[i].sigma)));
  for (size_t i = history.size(); i-- > 0;) band.push_back(cv::Point(px(off + i), py(history[i].d - 2 * history[i].sigma)));
  for (size_t i = 0; i < history.size(); ++i) line.push_back(cv::Point(px(off + i), py(history[i].d)));

  cv::fillPoly(out, std::vector<std::vector<cv::Point>>{band}, cv::Scalar(70, 70, 100));    // +-2 sigma
  cv::polylines(out, line, false, cv::Scalar(80, 160, 255), 2);                              // estimate
  for (size_t i = 0; i < history.size(); ++i)
    if (history[i].valid)
      cv::circle(out, cv::Point(px(off + i), py(history[i].z)), 3, cv::Scalar(255, 60, 60), -1);  // measurement

  // status text
  const Sample &s = history.back();
  cv::Scalar color = valid ? cv::Scalar(0, 220, 0) : cv::Scalar(255, 160, 0);
  snprintf(buf, sizeof(buf), "meas %.3f m | KF %.3f m +-%.3f | v %+.2f m/s", valid ? s.z : 0.f, s.d, s.sigma, v);
  cv::putText(out, buf, cv::Point(10, 25), cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 1);
  cv::putText(out, step, cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 1);
  cv::putText(out, "red: measurement  blue: KF  band: 2 sigma", cv::Point(W - 330, 50),
              cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(200, 200, 200), 1);
}

// Both views side by side in one image
void publishImage(const std_msgs::Header &header, float v, const char *step, bool valid)
{
  cv::Mat out(360, 1280, CV_8UC3, cv::Scalar(30, 30, 30));  // rgb8
  drawCamera(out(cv::Rect(0, 0, 640, 360)), valid);
  drawPlot(out(cv::Rect(640, 0, 640, 360)), v, step, valid);

  sensor_msgs::Image img;
  img.header = header;
  img.height = out.rows;
  img.width = out.cols;
  img.encoding = "rgb8";
  img.step = out.cols * 3;
  img.data.assign(out.data, out.data + out.total() * 3);
  pub.publish(img);
}

// One Kalman step per depth frame
void depthCallback(const sensor_msgs::ImageConstPtr &msg)
{
  if (msg->encoding != "mono16") {
    ROS_WARN_THROTTLE(5, "depth is '%s', start the camera with depth_data_format=0", msg->encoding.c_str());
    return;
  }

  float z = 0.f;
  bool valid = measure(*msg, z);

  // time step between two frames (~0.5 s at 2 Hz)
  float dt = initialized ? (msg->header.stamp - last_stamp).toSec() : 0.5f;
  if (dt <= 0.f || dt > 2.f) dt = 0.5f;
  last_stamp = msg->header.stamp;

  if (!initialized) {
    if (!valid) return;
    kf.statePost = (cv::Mat_<float>(2, 1) << z, 0.f);  // start at the first measurement
    initialized = true;
  }

  // Motion model:  A = |1 dt|    Q = sigma_a^2 * |dt^4/4 dt^3/2|
  //                    |0  1|                    |dt^3/2 dt^2  |
  kf.transitionMatrix.at<float>(0, 1) = dt;
  float q = accel_noise * accel_noise;
  kf.processNoiseCov = (cv::Mat_<float>(2, 2) << dt * dt * dt * dt / 4, dt * dt * dt / 2,
                                                 dt * dt * dt / 2,      dt * dt) * q;

  // 1) PREDICT  2) CORRECT (only when there is a measurement)
  cv::Mat x = kf.predict();
  if (valid) x = kf.correct((cv::Mat_<float>(1, 1) << z));

  float d = x.at<float>(0), v = x.at<float>(1);
  float sigma = std::sqrt(kf.errorCovPost.at<float>(0, 0));
  const char *step = valid ? "predict + correct" : "predict only";
  ROS_INFO("z=%.3f m  kf=%.3f m  v=%+.2f m/s  sigma=%.3f m  %s", z, d, v, sigma, step);

  history.push_back({z, valid, d, sigma});
  if (history.size() > N) history.pop_front();
  publishImage(msg->header, v, step, valid);
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "kf_simple");
  ros::NodeHandle nh, pnh("~");
  pnh.param("accel_noise", accel_noise, 0.1);  // sigma_a [m/s^2]
  pnh.param("meas_noise", meas_noise, 0.02);   // sigma_m [m]

  cv::setIdentity(kf.transitionMatrix);                                         // A (dt set per frame)
  kf.measurementMatrix = (cv::Mat_<float>(1, 2) << 1, 0);                       // H: we measure d only
  kf.measurementNoiseCov = (cv::Mat_<float>(1, 1) << meas_noise * meas_noise);  // R
  cv::setIdentity(kf.errorCovPost, cv::Scalar::all(1.0));                       // P0

  ros::Subscriber s1 = nh.subscribe("/aditof_roscpp/aditof_rgb", 1, rgbCallback);
  ros::Subscriber s2 = nh.subscribe("/aditof_roscpp/aditof_depth", 1, depthCallback);
  pub = nh.advertise<sensor_msgs::Image>("kf_simple/image", 1);

  ROS_INFO("kf_simple: accel_noise=%.2f m/s^2, meas_noise=%.3f m", accel_noise, meas_noise);
  ros::spin();
  return 0;
}
