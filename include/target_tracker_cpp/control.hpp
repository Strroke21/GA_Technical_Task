#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>
#include <utility>
namespace target_tracker {
inline int cmdToRc(double v) { return static_cast<int>(1500 + 500 * std::clamp(v, -1.0, 1.0)); }
inline int yawController(double x, double kp=350) {
  if (std::abs(x) < 0.03) return 1500;
  return static_cast<int>(std::clamp(1500 + kp*x, 1100.0, 1900.0));
}
inline std::pair<int,int> landingController(double distance, double altitude, double startDistance, double startAltitude) {
  double ratio=std::clamp(distance/std::max(startDistance,1.0),0.0,1.0);
  return {std::clamp(static_cast<int>(1050+150*ratio),1050,1200),
          std::clamp(static_cast<int>(1500-15*(altitude-startAltitude*ratio)),1050,1500)};
}
class RollPid {
  double kp_,ki_,kd_,limit_,iLimit_,alpha_,integral_=0,previous_=0,derivative_=0;
  std::optional<double> time_;
public:
  RollPid(double kp,double ki,double kd,double limit,double iLimit,double alpha):
    kp_(kp),ki_(ki),kd_(kd),limit_(limit),iLimit_(iLimit),alpha_(alpha) {}
  double update(double error,double now) {
    double dt=time_ ? std::max(0.0,now-*time_) : 0.0; time_=now;
    integral_=std::clamp(integral_+error*dt,-iLimit_,iLimit_);
    derivative_=alpha_*(dt>0 ? (error-previous_)/dt : 0)+(1-alpha_)*derivative_;
    previous_=error;
    return std::clamp(kp_*error+ki_*integral_+kd_*derivative_,-limit_,limit_);
  }
};
class RateEstimator {
  double alpha_,rate_=0; std::optional<double> previous_,time_;
public:
  explicit RateEstimator(double alpha=0.5):alpha_(alpha){}
  double update(double value,double now) {
    if (!previous_) {previous_=value;time_=now;return 0;}
    double dt=now-*time_; if(dt<=0) return rate_;
    rate_=alpha_*(value-*previous_)/dt+(1-alpha_)*rate_;
    previous_=value;time_=now;return rate_;
  }
};
class DistanceFilter {
  std::deque<double> history_;
public:
  double update(double distance) {
    history_.push_back(distance); if(history_.size()>5) history_.pop_front();
    if(history_.size()<5) return distance;
    auto sorted=history_;std::sort(sorted.begin(),sorted.end());
    return std::abs(distance-sorted[2])>0.5 ? sorted[2] : distance;
  }
};
inline std::optional<double> horizontalDistance(double alt,double xAngle,double theta) {
  if(!std::isfinite(alt)||alt<0||!std::isfinite(xAngle)||!std::isfinite(theta)||std::sin(theta)<=0.01) return {};
  double slant=alt*std::sqrt(1+std::pow(std::tan(xAngle),2))/std::sin(theta);
  double horizontal=slant*std::cos(theta);
  if(!std::isfinite(horizontal)||horizontal<0) return {};
  return horizontal;
}
}
