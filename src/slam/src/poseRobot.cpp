#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
const double x_threshold = 0.01; // m
const double y_threshold = 0.01; // m
const double theta_threshold = 0.01; // rad
struct poseDelta
{
    double dx;
    double dy;
    double theta;
};

poseDelta computePoseDelta(const nav_msgs::Odometry::ConstPtr& prev_odom, const nav_msgs::Odometry::ConstPtr& curr_odom)
{
    poseDelta delta;
    
    // Extract previous position and orientation
    double x1 = prev_odom->pose.pose.position.x;
    double y1 = prev_odom->pose.pose.position.y;
    double z1 = prev_odom->pose.pose.position.z;
    
    double qx1 = prev_odom->pose.pose.orientation.x;
    double qy1 = prev_odom->pose.pose.orientation.y;
    double qz1 = prev_odom->pose.pose.orientation.z;
    double qw1 = prev_odom->pose.pose.orientation.w;
    
    // Extract current position and orientation
    double x2 = curr_odom->pose.pose.position.x;
    double y2 = curr_odom->pose.pose.position.y;
    double z2 = curr_odom->pose.pose.position.z;
    
    double qx2 = curr_odom->pose.pose.orientation.x;
    double qy2 = curr_odom->pose.pose.orientation.y;
    double qz2 = curr_odom->pose.pose.orientation.z;
    double qw2 = curr_odom->pose.pose.orientation.w;
    
    // Compute differences
    delta.dx = x2 - x1;
    delta.dy = y2 - y1;
    
    // Convert quaternions to yaw angles
    double yaw1 = atan2(2.0 * (qy1 * qz1 + qw1 * qx1), qw1 * qw1 - qx1 * qx1 - qy1 * qy1 + qz1 * qz1);
    double yaw2 = atan2(2.0 * (qy2 * qz2 + qw2 * qx2), qw2 * qw2 - qx2 * qx2 - qy2 * qy2 + qz2 * qz2);
    
    delta.theta = yaw2 - yaw1;
    
    return delta;
}
class OdomSubscriber {
private:
    ros::NodeHandle nh;
    ros::Subscriber odom_sub;
    
public:
    OdomSubscriber() {
        // Subscribe to /odom topic
        odom_sub = nh.subscribe("/odom", 10, &OdomSubscriber::odomCallback, this);
    }
    
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        // Get position data
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        double z = msg->pose.pose.position.z;
        
        // Get orientation (quaternion)
        double qx = msg->pose.pose.orientation.x;
        double qy = msg->pose.pose.orientation.y;
        double qz = msg->pose.pose.orientation.z;
        double qw = msg->pose.pose.orientation.w;
        
        // Get linear velocity
        double vx = msg->twist.twist.linear.x;
        double vy = msg->twist.twist.linear.y;
        double vz = msg->twist.twist.linear.z;
        
        // Get angular velocity
        double wx = msg->twist.twist.angular.x;
        double wy = msg->twist.twist.angular.y;
        double wz = msg->twist.twist.angular.z;
        
        ROS_INFO("Position: x=%.2f, y=%.2f, z=%.2f", x, y, z);
        ROS_INFO("Velocity: vx=%.2f, vy=%.2f, vz=%.2f", vx, vy, vz);
    }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "odom_subscriber");
    
    OdomSubscriber subscriber;
    
    ros::spin();
    
    return 0;
}