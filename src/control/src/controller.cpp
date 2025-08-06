#include <ros/ros.h>
#include <tf/transform_datatypes.h>
#include <simulation/VehicleControl.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <msgs/TrajectoryArray.h>
#include <msgs/Trajectory.h>
#include <msgs/BehaviorCommand.h>

#include "math.h"

// Define global variable <<<
constexpr float loop_interval = 0.05;
std::vector<msgs::Trajectory> waypoints;  // global variable for trajectory
geometry_msgs::PoseStamped position;      // global variable for position
geometry_msgs::TwistStamped velocity;     // global variable for velocity
msgs::BehaviorCommand behavior;           // global variable for BehaviorCommand (e.g. stop)
bool traj_received = false;               // whether the desired trajectory is received
// Define global variable >>>

// Callback function for subscribers <<<
void trajectoryCallback(const msgs::TrajectoryArray::ConstPtr& msg)
{
  waypoints.clear();
  for(const auto& traj : msg->targetpoints){
    waypoints.push_back(traj);
  }
  traj_received = true;
}

void BehaviorCommandCallback(const msgs::BehaviorCommand::ConstPtr& msg)
{
  behavior.command = msg->command;
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
  position.pose = msg->pose;
}

void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg)
{
  velocity.twist = msg->twist;
}
// Callback function for subscribers >>>

// normalize angele between -pi and +pi
float normalizeAngle(float angle) {
  while (angle > M_PI) angle -= 2.0f * M_PI;
  while (angle < -M_PI) angle += 2.0f * M_PI;
  return angle;
}

// get the index of the closest waypoint from vehicle
int getClosestIndex(float x, float y) {
  float min_dist = 1e9;
  int closest_idx = 0;
  for (size_t i = 0; i < waypoints.size(); ++i) {
    float dx = waypoints[i].x - x;
    float dy = waypoints[i].y - y;
    float dist = std::hypot(dx, dy);
    if (dist < min_dist) {
      min_dist = dist;
      closest_idx = i;
    }
  }
  return closest_idx;
}

// find the index of the first waypoint, which has a distance with current position of vehicle larger than Lookahead distance
int getLookaheadIndex(float x, float y, float yaw, float lookahead_distance) {
  int lookahead_idx = waypoints.size() - 1; // default last point
  for (size_t i = 0; i < waypoints.size(); ++i) {
    float dx = waypoints[i].x - x;
    float dy = waypoints[i].y - y;
    float dist = std::hypot(dx, dy);

    float angle_to_point = std::atan2(dy, dx);
    float angle_diff = normalizeAngle(angle_to_point - yaw);

    if ((dist >= lookahead_distance) && (std::abs(angle_diff) < M_PI_2)) {
      lookahead_idx = i;
      break;
    }
  }

  return lookahead_idx;
}

// lateral control
float stanleyControl(float x, float y, float yaw, float v, int closest_idx, int next_idx)
{
  float k_e = 5.0f;   // gain for the cross track error
  float k_v = 1.0f;   // constant for avoiding divided by 0, when the speed is zero

  msgs::Trajectory closest_point = waypoints[closest_idx];
  msgs::Trajectory next_point = waypoints[next_idx];

  // Compute yaw_path from closest to next point
  float yaw_path = next_point.yaw;

  // Heading error
  float yaw_diff = normalizeAngle(yaw - yaw_path);

  // Cross track error
  float dx = x - closest_point.x;
  float dy = y - closest_point.y;
  float crosstrack_error = std::hypot(dx, dy);

  // Determine sign using cross product
  float path_dx = next_point.x - closest_point.x;
  float path_dy = next_point.y - closest_point.y;
  float cross = path_dx * dy - path_dy * dx;
  if (cross > 0){
    crosstrack_error = std::abs(crosstrack_error); // vehicle on the left side of desired trajectory -> turn right
  }
  else{
    crosstrack_error = -std::abs(crosstrack_error); // vehicle on the right side of desired trajectory
  }
    
  // Stanley control law
  float yaw_diff_crosstrack = std::atan2(k_e * crosstrack_error, k_v + v);
  float steering_angle = normalizeAngle(yaw_diff + yaw_diff_crosstrack);

  // Clamp steering angle [-1, +1]
  steering_angle = std::max(-1.0f, std::min(1.0f, steering_angle));

  return steering_angle;
}

// longitudinal control
void pidLongitudinalControl(simulation::VehicleControl& msg, float target_speed, float current_speed,
                              float& integral, float& prev_error,
                              float dt)
{
  float Kp = 0.3; 
  float Ki = 0; 
  float Kd = 0;
  msg.Brake = 0;

  float error = target_speed - current_speed;
  integral += error * dt;
  float derivative = (error - prev_error) / dt;
  prev_error = error;

  float output = Kp * error + Ki * integral + Kd * derivative;

  // Clamp output for throttle/brake [-1.0, +1.0]
  msg.Throttle = std::max(-1.0f, std::min(1.0f, output));
  if ((target_speed < 1e-5) && (current_speed < 1e-5)){
    msg.Brake = 1;
  }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "controller_node");
    ros::NodeHandle nh;
    ros::Publisher pub = nh.advertise<simulation::VehicleControl>("car_command", 1);
    ros::Subscriber sub_trajectory = nh.subscribe("/traj_planner/planned_trajectory", 1, trajectoryCallback);
    ros::Subscriber sub_pose = nh.subscribe("Unity_ROS_message_Rx/OurCar/CoM/pose", 1, poseCallback);
    ros::Subscriber sub_twist = nh.subscribe("Unity_ROS_message_Rx/OurCar/CoM/twist", 1, twistCallback);
    ros::Subscriber sub_behavior = nh.subscribe("/behavior_cmd", 1, BehaviorCommandCallback);
    ros::Rate loop_rate(1 / loop_interval);
    float integral = 0.0f;
    float prev_error = 0.0f;
    float velocity_abs = 0.0f;
    float yaw = 0.0f;

    while (ros::ok())
    {
        ros::spinOnce();
        simulation::VehicleControl msg;
        msg.Throttle = 0; // Throttle value from -1 to 1, this is the torque applied to the motors
        msg.Steering = 0; //Steering value from -1 to 1, in which: positive value <=> turning right
        msg.Brake = 1; // Brake value from 0 to 1, this will apply brake torque to stop the car
        msg.Reserved = 0.0f; // Not used!
        
        // current velocity of vehicle
        velocity_abs = sqrt(pow(velocity.twist.linear.x,2)+pow(velocity.twist.linear.y,2)+pow(velocity.twist.linear.z,2));
        // current heading angle of vehicle (yaw)
        tf::Quaternion q(
              position.pose.orientation.x,
              position.pose.orientation.y,
              position.pose.orientation.z,
              position.pose.orientation.w
              );
        yaw = tf::getYaw(q);

        if (traj_received){ // when the desired trajectory is received
          int closest_idx = getClosestIndex(position.pose.position.x, position.pose.position.y);
          float lookahead_distance = 2; // 
          int next_idx = getLookaheadIndex(position.pose.position.x, position.pose.position.y, yaw, lookahead_distance);

          msg.Steering = stanleyControl(position.pose.position.x, position.pose.position.y, yaw, velocity_abs, closest_idx, next_idx); // stanley COntroller for lateral control
          pidLongitudinalControl(msg, waypoints[next_idx].v, velocity_abs, integral, prev_error, loop_interval); // pid controller for longitudinal control
          if(behavior.command == 2){ // traffic light become red -> stop
            msg.Throttle = 0;
            msg.Brake = 1;
          }
        }
        else{
          //ROS_INFO("no desired trajectory");
        }

        pub.publish(msg);
        loop_rate.sleep();

    }

    return 0;
}