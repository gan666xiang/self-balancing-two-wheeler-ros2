#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>

// ROS/Gazebo-independent, ENU world and FLU body. Only measured sensor data enter.
namespace sensor_vy {
using V3=Eigen::Vector3d;
using Q=Eigen::Quaterniond;
struct Config {
  double gravity=9.81, radius_front=.2335, radius_rear=.2335;
  double caster=.456381224563177;
  V3 imu_position{-.0598008362826156,-.000404247231989618,.1917};
  V3 rear_center{-.664322796813696,-.000404247231989396,.0628223862614459};
  V3 steering_origin{.327411091552539,.000113928587051948,.740127157603367};
  V3 front_offset{.0344245076097259,-.000518175819041566,-.765635654400993};
  // Fixed nominal roll-model reference; not the moving physical aggregate CG.
  V3 output_point{-.048104403265625935,-.0008066758474003857,.15407270869179523};
  double accel_density=.15, bias_density=.005;
  double wheel_std=.08, lateral_std=.05, vertical_std=.10;
  double alpha_tau=.04, max_gap=.05, wheel_timeout=.05;
  double disagreement_limit=.40, max_roll=.3490658503988659;
  double steering_rate_limit=8., bias_limit=.5;
};
struct Imu {double time; Q orientation; V3 omega, specific_force;};
// Actual encoder angle, physical steering joint radians; wheel spin rad/s.
struct Wheel {double time, front, rear, steering;};
struct Output {
  double time=-1, wheel_time=-1, disagreement=0, nis=0, vy_std=1e9;
  V3 velocity_world=V3::Zero(), velocity_body=V3::Zero();
  V3 velocity_heading=V3::Zero(), bias=V3::Zero();
  bool valid=false, degraded=true;
  unsigned accepted=0, duplicates=0, out_of_order=0, gaps=0;
  unsigned wheel_used=0, wheel_rejected=0, invalid_input=0;
};
class Estimator {
  Config c;
  Eigen::Matrix<double,6,1> x=Eigen::Matrix<double,6,1>::Zero();
  Eigen::Matrix<double,6,6> P=Eigen::Matrix<double,6,6>::Identity();
  Imu previous{ -1,Q::Identity(),V3::Zero(),V3::Zero() };
  V3 alpha=V3::Zero(), previous_a=V3::Zero();
  std::deque<Wheel> queue;
  double last_clock=-1, last_queued=-1, start=-1, fault_until=-1;
  double previous_steering=0, previous_wheel=-1;
  bool initialized=false;
  Output out;
  static Eigen::Matrix3d skew(const V3& v) {
    Eigen::Matrix3d s; s<<0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;return s;
  }
  V3 acceleration(const Imu& m,const V3& a) const {
    const V3 r=-c.imu_position;
    return m.orientation*(m.specific_force+a.cross(r)+m.omega.cross(m.omega.cross(r)))
           -V3(0,0,c.gravity);
  }
  void predict(double dt,const Q& q,const V3& a) {
    if(dt<=0)return;
    const auto R=q.toRotationMatrix();
    x.head<3>()+=dt*(a-R*x.tail<3>());
    Eigen::Matrix<double,6,6> F=Eigen::Matrix<double,6,6>::Identity();
    F.topRightCorner<3,3>()=-dt*R;
    Eigen::Matrix<double,6,6> noise=Eigen::Matrix<double,6,6>::Zero();
    // Continuous acceleration/bias random walk, including integrated bias noise.
    const double qa=c.accel_density*c.accel_density, qb=c.bias_density*c.bias_density;
    noise.topLeftCorner<3,3>().diagonal().array()=qa*dt+qb*dt*dt*dt/3;
    noise.bottomRightCorner<3,3>().diagonal().array()=qb*dt;
    noise.topRightCorner<3,3>()=-R*(qb*dt*dt/2);
    noise.bottomLeftCorner<3,3>()=noise.topRightCorner<3,3>().transpose();
    P=(F*P*F.transpose()).eval()+noise;
  }
  V3 contact_velocity(const Wheel& s,const Q& q,const V3& w,bool front,double rate) const {
    const Eigen::Matrix3d R=q.toRotationMatrix();
    const Eigen::Matrix3d C=Eigen::AngleAxisd(-c.caster,V3::UnitY()).toRotationMatrix();
    const Eigen::Matrix3d S=Eigen::AngleAxisd(-s.steering,V3::UnitZ()).toRotationMatrix();
    const V3 axis=front?(C*S*V3::UnitY()).eval():V3::UnitY();
    const V3 steer_axis=C*(-V3::UnitZ());
    const V3 center=front?(c.steering_origin+C*S*c.front_offset).eval():c.rear_center;
    const V3 rel=front?(steer_axis.cross(center-c.steering_origin)*rate).eval():V3::Zero();
    const V3 axle=R*axis, up=V3::UnitZ();
    // Circular wheel contact geometry on locally level ground, retaining bank/caster.
    const V3 rho=-(front?c.radius_front:c.radius_rear)*(up-axle*axle.dot(up)).normalized();
    const V3 spin=w+axis*(front?s.front:s.rear)+(front?(steer_axis*rate).eval():V3::Zero());
    return -R*(w.cross(center)+rel)-(R*spin).cross(rho);
  }
  void correct(const Wheel& s,const Q& q,const V3& w) {
    const double dt=previous_wheel<0?0:s.time-previous_wheel;
    double rate=dt>1e-6?(s.steering-previous_steering)/dt:0;
    previous_steering=s.steering;previous_wheel=s.time;
    if(std::abs(rate)>c.steering_rate_limit){++out.wheel_rejected;out.degraded=true;return;}
    const V3 rear=contact_velocity(s,q,w,false,rate), front=contact_velocity(s,q,w,true,rate);
    const Eigen::Matrix3d R=q.toRotationMatrix();
    const double yaw=std::atan2(R(1,0),R(0,0));
    const Eigen::Matrix3d W=Eigen::AngleAxisd(-yaw,V3::UnitZ()).toRotationMatrix();
    out.disagreement=(W*(front-rear)).head<2>().norm();
    if(!rear.allFinite()||!front.allFinite()||out.disagreement>c.disagreement_limit){
      ++out.wheel_rejected;out.degraded=true;return;
    }
    // One fused pseudo-measurement, not two independent IMU-derived observations.
    V3 z=W*rear; z.x()=.65*z.x()+.35*(W*front).x();
    Eigen::Matrix3d N=Eigen::Matrix3d::Zero();
    N.diagonal()<<c.wheel_std*c.wheel_std,c.lateral_std*c.lateral_std,c.vertical_std*c.vertical_std;
    N.diagonal().array()+=.25*out.disagreement*out.disagreement;
    Eigen::Matrix<double,3,6> H=Eigen::Matrix<double,3,6>::Zero();H.leftCols<3>()=W;
    const V3 innovation=z-H*x;
    const Eigen::Matrix3d innovation_P=H*P*H.transpose()+N;
    out.nis=innovation.dot(innovation_P.ldlt().solve(innovation));
    if(initialized && out.nis>25){++out.wheel_rejected;out.degraded=true;return;}
    const Eigen::Matrix<double,6,3> K=P*H.transpose()*innovation_P.ldlt().solve(Eigen::Matrix3d::Identity());
    x+=K*innovation;
    const Eigen::Matrix<double,6,6> J=Eigen::Matrix<double,6,6>::Identity()-K*H;
    P=(J*P*J.transpose()+K*N*K.transpose()).eval();P=(.5*(P+P.transpose())).eval();
    // Bias estimates only have meaning while the ground/no-slip assumptions hold.
    if(x.tail<3>().cwiseAbs().maxCoeff()>c.bias_limit)fault_until=s.time+.5;
    for(int i=3;i<6;++i)x[i]=std::clamp(x[i],-c.bias_limit,c.bias_limit);
    initialized=true;out.wheel_time=s.time;out.degraded=false;++out.wheel_used;
  }
public:
  explicit Estimator(Config config={}):c(config) {P.bottomRightCorner<3,3>()*=.01;}
  void reset() {const Config copy=c;*this=Estimator(copy);}
  void clock(double now) {if(last_clock>=0 && now<last_clock-1e-6)reset();last_clock=now;}
  void wheel(const Wheel& s,double arrival) {
    clock(arrival);
    if(!std::isfinite(s.time+s.front+s.rear+s.steering)||s.time>arrival+.02){++out.invalid_input;return;}
    if(s.time<=last_queued||s.time<=previous.time-1e-9){++out.wheel_rejected;return;}
    last_queued=s.time;queue.push_back(s);
    if(queue.size()>100){queue.pop_front();++out.wheel_rejected;}
  }
  bool imu(Imu m,double arrival) {
    clock(arrival);
    if(!std::isfinite(m.time)||!m.orientation.coeffs().allFinite()||!m.omega.allFinite()||
       !m.specific_force.allFinite()||m.orientation.norm()<.5||m.time>arrival+.02){++out.invalid_input;return false;}
    if(previous.time>=0&&m.time<=previous.time+1e-9){
      if(std::abs(m.time-previous.time)<1e-9)++out.duplicates;else ++out.out_of_order;return false;
    }
    m.orientation.normalize();double dt=previous.time<0?0:m.time-previous.time;
    const bool continuous=previous.time>=0&&dt<=c.max_gap;
    if(start<0)start=m.time;
    if(continuous)alpha+=(1-std::exp(-dt/c.alpha_tau))*((m.omega-previous.omega)/dt-alpha);
    else {alpha.setZero();if(previous.time>=0){++out.gaps;P.topLeftCorner<3,3>()+=Eigen::Matrix3d::Identity();fault_until=m.time+.5;}}
    const V3 a=acceleration(m,alpha);double cursor=continuous?previous.time:m.time;
    auto interpolate=[&](double time){return continuous?std::clamp((time-previous.time)/dt,0.,1.):1.;};
    auto advance=[&](double end){if(end<=cursor)return;double f=interpolate(.5*(cursor+end));
      predict(end-cursor,previous.orientation.slerp(f,m.orientation),(1-f)*previous_a+f*a);cursor=end;};
    while(!queue.empty()&&queue.front().time<=m.time+1e-9){
      auto s=queue.front();queue.pop_front();
      if(s.time<cursor-1e-9||m.time-s.time>c.max_gap){++out.wheel_rejected;continue;}
      advance(s.time);double f=interpolate(s.time);
      correct(s,previous.orientation.slerp(f,m.orientation),(1-f)*previous.omega+f*m.omega);
    }
    advance(m.time);previous=m;previous_a=a;++out.accepted;
    out.time=m.time;out.velocity_world=x.head<3>();out.bias=x.tail<3>();
    out.velocity_body=m.orientation.conjugate()*out.velocity_world;
    const auto R=m.orientation.toRotationMatrix();const double yaw=std::atan2(R(1,0),R(0,0));
    const Eigen::Matrix3d W=Eigen::AngleAxisd(-yaw,V3::UnitZ()).toRotationMatrix();
    out.velocity_heading=W*(out.velocity_world+R*m.omega.cross(c.output_point));
    const auto Ph=(W*P.topLeftCorner<3,3>()*W.transpose()).eval();
    // Floor describes no-slip model error; statistical consistency is scored separately.
    out.vy_std=std::sqrt(std::max(0.,Ph(1,1))+c.lateral_std*c.lateral_std);
    const double roll=std::atan2(R(2,1),R(2,2));
    out.valid=initialized&&m.time-start>=.5&&m.time-out.wheel_time<=c.wheel_timeout&&
      m.time>=fault_until&&std::abs(roll)<=c.max_roll&&out.vy_std<=.2;
    out.degraded=out.degraded||!out.valid;return true;
  }
  Output output(double now) const {Output o=out;if(now-o.time>c.max_gap||now-o.wheel_time>c.wheel_timeout){o.valid=false;o.degraded=true;}return o;}
};
}
