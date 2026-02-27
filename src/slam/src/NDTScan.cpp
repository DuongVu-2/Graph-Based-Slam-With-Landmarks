// // NDT Scan Matching Node for ROS1 (Scan-to-Scan with Keyframe Logic)
// // Fixes: NodeHandle namespace issue and Drift when stationary.

// #include <ros/ros.h>
// #include <sensor_msgs/LaserScan.h>
// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>
// #include <pcl/kdtree/kdtree_flann.h>
// #include <tf/transform_broadcaster.h>
// #include <Eigen/Dense>
// #include <vector>
// #include <cmath>
// #include <limits>

// // Define Point type
// typedef pcl::PointXY PointType;
// typedef pcl::PointCloud<PointType> PointCloud;

// // --- Helper Functions (Math & NDT) ---

// // Compute mean and covariance for a set of points
// void compute_mean_and_covariance(const PointCloud& points, const std::vector<int>& indices, 
//                                  Eigen::Vector2f& mean, Eigen::Matrix2f& cov) {
//   mean = Eigen::Vector2f::Zero();
//   int num = indices.size();
//   if (num < 3) { // Require minimum points for covariance
//       cov = Eigen::Matrix2f::Identity() * 0.05; // Fallback
//       return;
//   }

//   for (int idx : indices) {
//     mean[0] += points[idx].x;
//     mean[1] += points[idx].y;
//   }
//   mean /= static_cast<float>(num);

//   float vxx = 0.0, vxy = 0.0, vyy = 0.0;
//   for (int idx : indices) {
//     float dx = points[idx].x - mean[0];
//     float dy = points[idx].y - mean[1];
//     vxx += dx * dx;
//     vxy += dx * dy;
//     vyy += dy * dy;
//   }
  
//   cov << vxx / num, vxy / num,
//          vxy / num, vyy / num;
         
//   // Regularization to prevent singular matrices
//   if (cov.determinant() < 1e-5) {
//       cov += Eigen::Matrix2f::Identity() * 0.01;
//   }
// }

// // Compute NDT distributions for the target cloud
// void compute_ndt_points(PointCloud& points, std::vector<Eigen::Matrix2f>& covs) {
//   int N = 10; // Neighbors
//   pcl::KdTreeFLANN<PointType> tree;
//   tree.setInputCloud(points.makeShared());
//   covs.clear();
//   covs.reserve(points.size());
  
//   for (size_t i = 0; i < points.size(); ++i) {
//     PointType query_pt = points[i];
//     std::vector<int> indices;
//     std::vector<float> dists;
//     tree.nearestKSearch(query_pt, N, indices, dists);

//     Eigen::Vector2f mean;
//     Eigen::Matrix2f cov;
//     compute_mean_and_covariance(points, indices, mean, cov);

//     // Update point to mean (Smooth the target surface)
//     points[i].x = mean[0];
//     points[i].y = mean[1];
//     covs.push_back(cov);
//   }
// }

// // Skew symmetric matrix 2D
// Eigen::Vector2f skewd(const PointType& v) {
//   return Eigen::Vector2f(v.y, -v.x);
// }

// // Exponential Map for SE(2)
// Eigen::Matrix3f expmap(const Eigen::Vector3f& v) {
//   float t = v[2];
//   float c = std::cos(t);
//   float s = std::sin(t);
//   Eigen::Matrix2f V;
//   if (std::abs(t) < 1e-5) {
//     V = Eigen::Matrix2f::Identity();
//   } else {
//     float a = (1.0f - c) / t;
//     V << s / t, -a,
//          a,     s / t;
//   }
//   Eigen::Matrix2f R;
//   R << c, -s,
//        s,  c;
//   Eigen::Vector2f u(v[0], v[1]);
//   Eigen::Vector2f trans = V * u;
//   Eigen::Matrix3f T = Eigen::Matrix3f::Identity();
//   T.block<2,2>(0,0) = R;
//   T(0,2) = trans[0];
//   T(1,2) = trans[1];
//   return T;
// }

// // NDT Scan Matching Algorithm
// Eigen::Matrix3f ndt_scan_matching(Eigen::Matrix3f trans_mat, const PointCloud& source_points, 
//                                   const PointCloud& target_points, const std::vector<Eigen::Matrix2f>& target_covs) {
//   int max_iter_num = 30;
//   int scan_step = 3; // Reduced step for better accuracy (was 5)
//   float max_dist = 0.5f; // Reduced threshold (was 1.5)
//   float epsilon = 1e-4f;
  
//   pcl::KdTreeFLANN<PointType> kdtree;
//   kdtree.setInputCloud(target_points.makeShared());

//   for (int iter_num = 0; iter_num < max_iter_num; ++iter_num) {
//     Eigen::Matrix3f H = Eigen::Matrix3f::Zero();
//     Eigen::Vector3f b = Eigen::Vector3f::Zero();
//     Eigen::Matrix2f R = trans_mat.block<2,2>(0,0);
//     int corresponding_points_num = 0;
    
//     for (size_t i = 0; i < source_points.size(); i += scan_step) {
//       Eigen::Vector3f point(source_points[i].x, source_points[i].y, 1.0f);
//       Eigen::Vector3f transformed = trans_mat * point;
      
//       PointType query_pt;
//       query_pt.x = transformed[0];
//       query_pt.y = transformed[1];
      
//       std::vector<int> idx;
//       std::vector<float> dist;
//       if (kdtree.nearestKSearch(query_pt, 1, idx, dist) > 0) {
//           if (dist[0] > max_dist) continue;

//           PointType target = target_points[idx[0]];
          
//           Eigen::Matrix3f C = Eigen::Matrix3f::Identity();
//           C.block<2,2>(0,0) = target_covs[idx[0]];
//           Eigen::Matrix3f IM = C.inverse(); 
          
//           Eigen::Vector3f error(target.x - transformed[0], target.y - transformed[1], 0.0f);
          
//           Eigen::Vector2f skew = skewd(source_points[i]);
//           Eigen::Vector2f v = R * skew;
          
//           Eigen::Matrix3f J = Eigen::Matrix3f::Zero();
//           J.block<2,2>(0,0) = -R; 
//           J(0,2) = v[0];          
//           J(1,2) = v[1];

//           H += J.transpose() * (IM * J);
//           b += J.transpose() * (IM * error);
//           corresponding_points_num++;
//       }
//     }

//     if (corresponding_points_num < 10) {
//         // Not enough points to match
//         break;
//     }

//     // Solve with check for NaN
//     Eigen::Vector3f delta = H.ldlt().solve(-b); 
    
//     if (std::isnan(delta[0]) || std::isnan(delta[1]) || std::isnan(delta[2])) {
//         break;
//     }

//     // Stability check: if movement is tiny, ignore to reduce jitter
//     if (delta.norm() < 1e-5) break;

//     trans_mat = trans_mat * expmap(delta);

//     if (delta.norm() < epsilon) {
//       break;
//     }
//   }
//   return trans_mat;
// }

// // --- Main Node Class ---

// class NDTNode {
// public:
//   NDTNode() : nh_(), is_first_scan_(true) { // nh_() uses public namespace, fixes topic issue
//     // Subscribe to raw lidar data
//     // Ensure this matches your lidar topic (e.g., /scan or /scan_1)
//     scan_sub_ = nh_.subscribe("/scan_1", 10, &NDTNode::scanCallback, this);
    
//     global_pose_ = Eigen::Matrix3f::Identity();
//     last_keyframe_pose_ = Eigen::Matrix3f::Identity(); // Init keyframe
    
//     ROS_INFO("NDT Node Started. Listening on /scan_1");
//   }

//   void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
//     // 1. Convert LaserScan to PointCloud (Source)
//     PointCloud source_points;
//     source_points.reserve(msg->ranges.size());
    
//     for (size_t i = 0; i < msg->ranges.size(); ++i) {
//       float r = msg->ranges[i];
//       if (r < msg->range_min || r > msg->range_max || std::isinf(r) || std::isnan(r)) 
//           continue;
          
//       float angle = msg->angle_min + i * msg->angle_increment;
//       PointType pt;
//       pt.x = r * std::cos(angle);
//       pt.y = r * std::sin(angle);
//       source_points.push_back(pt);
//     }

//     if (source_points.empty()) return;

//     // 2. Initialization (Khởi tạo lần đầu)
//     if (is_first_scan_) {
//       target_points_ = source_points;
//       compute_ndt_points(target_points_, target_covs_);
      
//       // Đặt pose ban đầu là Identity
//       global_pose_ = Eigen::Matrix3f::Identity();
//       last_keyframe_pose_ = global_pose_; // Lưu lại vị trí gốc của map hiện tại
      
//       is_first_scan_ = false;
//       ROS_INFO("Map Initialized at (0,0).");
//       return; 
//     }

//     // 3. NDT Matching
//     // Chúng ta so sánh Source hiện tại với Target (Keyframe)
//     // Guess nên là khoảng cách ước lượng từ Keyframe đến robot hiện tại
//     // (Lần trước tính ra bao nhiêu thì giờ lấy làm guess)
//     Eigen::Matrix3f guess = last_keyframe_pose_.inverse() * global_pose_;
    
//     // delta_trans là transform từ Source -> Target (Keyframe)
//     Eigen::Matrix3f delta_trans = ndt_scan_matching(guess, source_points, target_points_, target_covs_);

//     // 4. Update Global Pose (SỬA LỖI TẠI ĐÂY)
//     // Thay vì: global_pose_ = global_pose_ * delta; (Sai vì cộng dồn sai số)
//     // Sửa thành:
//     global_pose_ = last_keyframe_pose_ * delta_trans;

//     // 5. Publish TF
//     publishTF(global_pose_, msg->header.stamp);

//     // Print pose để debug
//     double gx = global_pose_(0,2);
//     double gy = global_pose_(1,2);
//     double gyaw = std::atan2(global_pose_(1,0), global_pose_(0,0));
//     // Dùng throttle để log không bị trôi quá nhanh
//     ROS_INFO_THROTTLE(1.0, "Pose: x=%.3f y=%.3f yaw=%.3f", gx, gy, gyaw);

//     // 6. Keyframe Update Check
//     // Tính xem robot đã đi xa khỏi Keyframe gốc bao nhiêu rồi
//     Eigen::Matrix3f delta_from_key = last_keyframe_pose_.inverse() * global_pose_;
    
//     float dx = delta_from_key(0, 2);
//     float dy = delta_from_key(1, 2);
//     float dist_sq = dx*dx + dy*dy;
//     float yaw_diff = std::atan2(delta_from_key(1, 0), delta_from_key(0, 0));

//     // Ngưỡng cập nhật: 20cm hoặc xoay 10 độ (0.2 rad)
//     if (dist_sq > (0.2 * 0.2) || std::abs(yaw_diff) > 0.2) {
//         // Cập nhật Target map mới
//         target_points_ = source_points;
//         compute_ndt_points(target_points_, target_covs_);
        
//         // Cập nhật vị trí mốc mới
//         last_keyframe_pose_ = global_pose_;
        
//         ROS_INFO("Keyframe Updated! New anchor set at x=%.2f y=%.2f", gx, gy);
//     }
//     // Nếu chưa vượt ngưỡng, KHÔNG LÀM GÌ CẢ. 
//     // Target giữ nguyên, last_keyframe_pose_ giữ nguyên.
//     // Kết quả tính ra sẽ dao động quanh 1 giá trị chứ không tăng dần.
//   }

//   void publishTF(const Eigen::Matrix3f& pose, const ros::Time& timestamp) {
//     tf::Transform transform;
//     transform.setOrigin(tf::Vector3(pose(0,2), pose(1,2), 0.0));
    
//     double theta = std::atan2(pose(1,0), pose(0,0));
//     tf::Quaternion q;
//     q.setRPY(0, 0, theta);
//     transform.setRotation(q);

//     br_.sendTransform(tf::StampedTransform(transform, timestamp, "odom", "base_link"));
//   }

// private:
//   ros::NodeHandle nh_;
//   ros::Subscriber scan_sub_;
//   tf::TransformBroadcaster br_;
  
//   PointCloud target_points_;
//   std::vector<Eigen::Matrix2f> target_covs_;
  
//   bool is_first_scan_;
//   Eigen::Matrix3f global_pose_;
//   Eigen::Matrix3f last_keyframe_pose_; // Store pose of the current target map
// };

// int main(int argc, char** argv) {
//   ros::init(argc, argv, "ndt_lidar_node");
//   NDTNode node;
//   ros::spin();
//   return 0;
// }

// NDT Scan Matching Node for ROS1
// Version: Parameterized + Stable + Motion Gating

#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <tf/transform_broadcaster.h>
#include <Eigen/Dense>
#include <vector>
#include <cmath>

typedef pcl::PointXY PointType;
typedef pcl::PointCloud<PointType> PointCloud;

// ======================== Helper ========================

void compute_mean_and_covariance(
    const PointCloud& points,
    const std::vector<int>& indices,
    Eigen::Vector2f& mean,
    Eigen::Matrix2f& cov,
    double regularization)
{
    mean = Eigen::Vector2f::Zero();
    int num = indices.size();

    if (num < 3) {
        cov = Eigen::Matrix2f::Identity() * regularization;
        return;
    }

    for (int idx : indices) {
        mean[0] += points[idx].x;
        mean[1] += points[idx].y;
    }
    mean /= static_cast<float>(num);

    float vxx = 0.0, vxy = 0.0, vyy = 0.0;
    for (int idx : indices) {
        float dx = points[idx].x - mean[0];
        float dy = points[idx].y - mean[1];
        vxx += dx * dx;
        vxy += dx * dy;
        vyy += dy * dy;
    }

    cov << vxx / num, vxy / num,
           vxy / num, vyy / num;

    cov += Eigen::Matrix2f::Identity() * regularization;
}

Eigen::Vector2f skewd(const PointType& v) {
    return Eigen::Vector2f(v.y, -v.x);
}

Eigen::Matrix3f expmap(const Eigen::Vector3f& v) {
    float t = v[2];
    float c = std::cos(t);
    float s = std::sin(t);

    Eigen::Matrix2f R;
    R << c, -s,
         s,  c;

    Eigen::Matrix2f V;
    if (std::abs(t) < 1e-5)
        V = Eigen::Matrix2f::Identity();
    else {
        float a = (1.0f - c) / t;
        V << s/t, -a,
             a,    s/t;
    }

    Eigen::Vector2f trans = V * Eigen::Vector2f(v[0], v[1]);

    Eigen::Matrix3f T = Eigen::Matrix3f::Identity();
    T.block<2,2>(0,0) = R;
    T(0,2) = trans[0];
    T(1,2) = trans[1];
    return T;
}

// ======================== NDT ========================

Eigen::Matrix3f ndt_scan_matching(
    Eigen::Matrix3f trans_mat,
    const PointCloud& source_points,
    const PointCloud& target_points,
    const std::vector<Eigen::Matrix2f>& target_covs,
    int max_iter_num,
    int scan_step,
    float max_dist,
    float epsilon,
    float damping)
{
    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(target_points.makeShared());

    for (int iter = 0; iter < max_iter_num; ++iter) {

        Eigen::Matrix3f H = Eigen::Matrix3f::Zero();
        Eigen::Vector3f b = Eigen::Vector3f::Zero();
        Eigen::Matrix2f R = trans_mat.block<2,2>(0,0);

        int valid_points = 0;

        for (size_t i = 0; i < source_points.size(); i += scan_step) {

            Eigen::Vector3f pt(source_points[i].x,
                               source_points[i].y, 1.0f);

            Eigen::Vector3f transformed = trans_mat * pt;

            PointType query;
            query.x = transformed[0];
            query.y = transformed[1];

            std::vector<int> idx;
            std::vector<float> dist;

            if (kdtree.nearestKSearch(query, 1, idx, dist) > 0) {

                if (dist[0] > max_dist) continue;

                const PointType& target = target_points[idx[0]];

                Eigen::Matrix3f C = Eigen::Matrix3f::Identity();
                C.block<2,2>(0,0) = target_covs[idx[0]];
                Eigen::Matrix3f IM = C.inverse();

                Eigen::Vector3f error(target.x - transformed[0],
                                      target.y - transformed[1], 0.0f);

                Eigen::Vector2f skew = skewd(source_points[i]);
                Eigen::Vector2f v = R * skew;

                Eigen::Matrix3f J = Eigen::Matrix3f::Zero();
                J.block<2,2>(0,0) = -R;
                J(0,2) = v[0];
                J(1,2) = v[1];

                H += J.transpose() * IM * J;
                b += J.transpose() * IM * error;
                valid_points++;
            }
        }

        if (valid_points < 10)
            break;

        // Damping (Levenberg style)
        H += Eigen::Matrix3f::Identity() * damping;

        Eigen::Vector3f delta = H.ldlt().solve(-b);

        if (!delta.allFinite())
            break;

        if (delta.norm() < epsilon)
            break;

        trans_mat = trans_mat * expmap(delta);
    }

    return trans_mat;
}

// ======================== Node ========================

class NDTNode {
public:
    NDTNode() : nh_("~"), is_first_scan_(true) {

        // ===== Load Parameters =====
        nh_.param("max_iter_num", max_iter_num_, 25);
        nh_.param("scan_step", scan_step_, 5);
        nh_.param("max_dist", max_dist_, 0.5);
        nh_.param("epsilon", epsilon_, 1e-3);
        nh_.param("cov_regularization", cov_regularization_, 0.05);
        nh_.param("motion_trans_thresh", motion_trans_thresh_, 0.003);
        nh_.param("motion_rot_thresh", motion_rot_thresh_, 0.002);
        nh_.param("damping", damping_, 0.01);

        scan_sub_ = nh_.subscribe("/scan_1", 10,
                                  &NDTNode::scanCallback, this);

        global_pose_ = Eigen::Matrix3f::Identity();
        last_keyframe_pose_ = Eigen::Matrix3f::Identity();

        ROS_INFO("NDT Node Started (Parameterized Version)");
    }

private:

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {

        PointCloud source_points;

        for (size_t i = 0; i < msg->ranges.size(); ++i) {

            float r = msg->ranges[i];
            if (r < msg->range_min || r > msg->range_max ||
                std::isinf(r) || std::isnan(r))
                continue;

            float angle = msg->angle_min +
                          i * msg->angle_increment;

            PointType pt;
            pt.x = r * std::cos(angle);
            pt.y = r * std::sin(angle);
            source_points.push_back(pt);
        }

        if (source_points.empty())
            return;

        if (is_first_scan_) {
            target_points_ = source_points;
            computeNDTMap();
            is_first_scan_ = false;
            return;
        }

        Eigen::Matrix3f guess =
            last_keyframe_pose_.inverse() * global_pose_;

        Eigen::Matrix3f delta_trans =
            ndt_scan_matching(
                guess,
                source_points,
                target_points_,
                target_covs_,
                max_iter_num_,
                scan_step_,
                max_dist_,
                epsilon_,
                damping_);

        // ===== Motion Gating =====
        float dx = delta_trans(0,2);
        float dy = delta_trans(1,2);
        float dyaw =
            std::atan2(delta_trans(1,0), delta_trans(0,0));

        if (std::abs(dx) < motion_trans_thresh_ &&
            std::abs(dy) < motion_trans_thresh_ &&
            std::abs(dyaw) < motion_rot_thresh_) {
            return;
        }

        global_pose_ =
            last_keyframe_pose_ * delta_trans;

        publishTF(global_pose_, msg->header.stamp);

        checkKeyframe(source_points);
    }

    void computeNDTMap() {

        target_covs_.clear();
        target_covs_.reserve(target_points_.size());

        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(target_points_.makeShared());

        int N = 10;

        for (size_t i = 0; i < target_points_.size(); ++i) {

            std::vector<int> idx;
            std::vector<float> dist;

            tree.nearestKSearch(target_points_[i],
                                N, idx, dist);

            Eigen::Vector2f mean;
            Eigen::Matrix2f cov;

            compute_mean_and_covariance(
                target_points_,
                idx,
                mean,
                cov,
                cov_regularization_);

            target_points_[i].x = mean[0];
            target_points_[i].y = mean[1];

            target_covs_.push_back(cov);
        }
    }

    void checkKeyframe(const PointCloud& source_points) {

        Eigen::Matrix3f delta =
            last_keyframe_pose_.inverse() *
            global_pose_;

        float dx = delta(0,2);
        float dy = delta(1,2);
        float dist_sq = dx*dx + dy*dy;

        float yaw =
            std::atan2(delta(1,0), delta(0,0));

        if (dist_sq > 0.04 || std::abs(yaw) > 0.2) {

            target_points_ = source_points;
            computeNDTMap();
            last_keyframe_pose_ = global_pose_;

            ROS_INFO("Keyframe Updated");
        }
    }

    void publishTF(const Eigen::Matrix3f& pose,
                   const ros::Time& stamp) {

        tf::Transform transform;

        transform.setOrigin(
            tf::Vector3(pose(0,2),
                        pose(1,2), 0.0));

        double yaw =
            std::atan2(pose(1,0), pose(0,0));

        tf::Quaternion q;
        q.setRPY(0,0,yaw);

        transform.setRotation(q);

        br_.sendTransform(
            tf::StampedTransform(
                transform, stamp,
                "odom", "base_link"));
    }

    ros::NodeHandle nh_;
    ros::Subscriber scan_sub_;
    tf::TransformBroadcaster br_;

    PointCloud target_points_;
    std::vector<Eigen::Matrix2f> target_covs_;

    Eigen::Matrix3f global_pose_;
    Eigen::Matrix3f last_keyframe_pose_;

    bool is_first_scan_;

    // Parameters
    int max_iter_num_;
    int scan_step_;
    double max_dist_;
    double epsilon_;
    double cov_regularization_;
    double motion_trans_thresh_;
    double motion_rot_thresh_;
    double damping_;
};

// ======================== main ========================

int main(int argc, char** argv) {
    ros::init(argc, argv, "ndt_lidar_node");
    NDTNode node;
    ros::spin();
    return 0;
}