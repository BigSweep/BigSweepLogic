#include "right_wall_follow/core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>
class Controller: public rclcpp::Node {
 using Scan=sensor_msgs::msg::LaserScan;
 tf2_ros::Buffer tf_; tf2_ros::TransformListener listener_;
 rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
 rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
 rclcpp::TimerBase::SharedPtr timer_;
 rw::Wall wall_; double stamp_=0,last_wall_=0,front_=0;
 bool valid_=false,tracked_=false; int reliable_=0;
 double freshness_,target_,latency_,braking_,margin_,speed_,gap_,recovery_;
 bool configured_; std::string frame_;
 void scan(const Scan::SharedPtr m){
  valid_=false;
  double t=rclcpp::Time(m->header.stamp).seconds();
  if(t<=stamp_ || !rw::fresh(now().seconds()-t,freshness_) || m->header.frame_id.empty() ||
     !std::isfinite(m->angle_increment) || m->angle_increment==0 || m->ranges.size()>20000) return;
  stamp_=t; front_=10; wall_={};
  geometry_msgs::msg::TransformStamped transform;
  try{transform=tf_.lookupTransform(frame_,m->header.frame_id,m->header.stamp);}catch(const tf2::TransformException&){return;}
  std::vector<rw::Point> segment; rw::Point previous{}; bool have=false;
  auto flush=[&](){auto w=rw::fit(segment);if(w.confidence>wall_.confidence)wall_=w;segment.clear();have=false;};
  size_t known=0;
  for(size_t i=0;i<m->ranges.size();++i){
   double r=m->ranges[i];
   // Infinity is NOT evidence of free space until actual driver convention is verified.
   if(!std::isfinite(r)||r<m->range_min||r>m->range_max){flush();continue;}
   ++known;double a=m->angle_min+i*m->angle_increment;
   geometry_msgs::msg::PointStamped q,out;q.point.x=r*std::cos(a);q.point.y=r*std::sin(a);
   tf2::doTransform(q,out,transform);rw::Point p{out.point.x,out.point.y};
   // Conservative rigid AABB in base_footprint, includes caster and rear wheels.
   if(p.x>1.04 && std::abs(p.y)<0.36) front_=std::min(front_,p.x-1.04);
   if(p.x>=-0.25 && p.x<=1.04 && std::abs(p.y)<0.32) return;
   if(p.y>=-0.32||p.y < -1.5||p.x<0||p.x>1.8){flush();continue;}
   if(have&&std::hypot(p.x-previous.x,p.y-previous.y)>0.18)flush();
   segment.push_back(p);previous=p;have=true;
  }
  flush();
  // Conservative: require predominantly finite measurements; no inference from unknown beams.
  valid_=known>m->ranges.size()*0.9;
  if(wall_.confidence>0.7){++reliable_;last_wall_=t;if(reliable_>=3)tracked_=true;}else reliable_=0;
 }
 void tick(){
  geometry_msgs::msg::Twist c;std_msgs::msg::String s;s.data="STOP";
  double age=now().seconds()-stamp_;
  if(configured_&&valid_&&rw::fresh(age,freshness_)){
   double stop=speed_*latency_+speed_*speed_/(2*braking_)+margin_;
   if(front_<stop){s.data="BLOCKED";}
   else if(reliable_>=3){s.data="FOLLOW";c.angular.z=rw::steering(wall_.distance,wall_.heading,target_);
    c.linear.x=speed_*wall_.confidence*(1-0.8*std::abs(c.angular.z)/0.5)*std::clamp((front_-stop)/0.5,0.0,1.0);
   }else if(tracked_&&now().seconds()-last_wall_<gap_){s.data="GAP_OR_OUTER_CORNER";c.linear.x=0.1;}
   else if(tracked_&&now().seconds()-last_wall_>recovery_){s.data="BLOCKED";}
   else{s.data="ACQUIRE";} // No blind turn: remain stopped pending verified swept-envelope acquisition.
  }
  cmd_->publish(c);status_->publish(s);
 }
 public:Controller():Node("right_wall_controller"),tf_(get_clock()),listener_(tf_){
 frame_=declare_parameter<std::string>("control_frame","base_footprint");
 configured_=declare_parameter<bool>("commissioning_validated",false);
 freshness_=declare_parameter("scan_timeout",0.4);target_=declare_parameter("target_distance",0.425);
 speed_=declare_parameter("speed",0.25);latency_=declare_parameter("total_latency",0.0);
 braking_=declare_parameter("measured_braking_deceleration",0.0);margin_=declare_parameter("uncertainty_margin",0.1);
 gap_=declare_parameter("gap_hold_seconds",0.5);recovery_=declare_parameter("recovery_timeout",3.0);
 configured_=configured_&&braking_>0&&latency_>0&&speed_>0&&speed_<=0.25&&target_>=0.36;
 cmd_=create_publisher<geometry_msgs::msg::Twist>("wall_cmd",1);
 status_=create_publisher<std_msgs::msg::String>("wall_state",1);
 scan_sub_=create_subscription<Scan>("scan",rclcpp::SensorDataQoS(),std::bind(&Controller::scan,this,std::placeholders::_1));
 timer_=create_wall_timer(std::chrono::milliseconds(50),std::bind(&Controller::tick,this));
 }};
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Controller>());rclcpp::shutdown();}
