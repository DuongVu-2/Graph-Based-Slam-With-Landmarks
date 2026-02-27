// #include <ros/ros.h>
// #include <sensor_msgs/LaserScan.h>
// #include <visualization_msgs/MarkerArray.h>
// #include <nav_msgs/Odometry.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <cmath>
// #include <vector>
// #include <limits>
// #include <algorithm>

// // Thêm các thư viện TF2 để xử lý tọa độ
// #include <tf2_ros/transform_listener.h>
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
// #include <geometry_msgs/PointStamped.h>
// #include <geometry_msgs/TransformStamped.h>

// // --- CẤU HÌNH ---
// const int MIN_PTS = 8;             
// const float EPSILON = 0.8f;        
// const float CLUSTER_THRESHOLD = 0.5f; 
// const float INTENSITY_THRESHOLD = 20000.0f; 
// const float ASSOCIATION_THRESHOLD = 1.0f; 

// struct Point {
//     int id;
//     float x;
//     float y;
//     float intensity;
//     float core_dist;        
//     float reach_dist;       
//     bool processed;         
    
//     Point() : id(-1), x(0), y(0), intensity(0), 
//               core_dist(std::numeric_limits<float>::infinity()), 
//               reach_dist(std::numeric_limits<float>::infinity()), 
//               processed(false) {}
// };

// class LandmarkExtractor {
// public:
//     LandmarkExtractor() : tf_listener_(tf_buffer_) {
//         // Lấy tên global frame từ parameter server, mặc định là "odom"
//         nh_.param<std::string>("global_frame", global_frame_, "odom_rf2o");

//         scan_sub_ = nh_.subscribe("/scan_1", 10, &LandmarkExtractor::scanCallback, this);
//         odom_sub_ = nh_.subscribe("/odom_rf2o", 10, &LandmarkExtractor::odomCallback, this);
//         marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/landmark_markers", 10);
//         global_landmark_id_counter_ = 0;
        
//         ROS_INFO("OPTICS Landmark Extractor with TF (Global Frame: %s) Started.", global_frame_.c_str());
//     }

// private:
//     ros::NodeHandle nh_;
//     ros::Subscriber scan_sub_;
//     ros::Publisher marker_pub_;
//     ros::Subscriber odom_sub_;

//     // --- BỘ NHỚ LƯU TRỮ TRÊN GLOBAL FRAME ---
//     std::vector<Point> global_landmarks_;
//     int global_landmark_id_counter_;

//     // --- LƯU TRỮ POSES CỦA ROBOT ---
//     std::vector<geometry_msgs::PoseStamped> poses_;
//     geometry_msgs::PoseStamped current_pose_;

//     // --- TF2 ĐỂ BIẾN ĐỔI TỌA ĐỘ ---
//     tf2_ros::Buffer tf_buffer_;
//     tf2_ros::TransformListener tf_listener_;
//     std::string global_frame_;

//     float distSq(const Point& a, const Point& b) {
//         return (a.x - b.x)*(a.x - b.x) + (a.y - b.y)*(a.y - b.y);
//     }

//     std::vector<int> getNeighbors(const std::vector<Point>& points, int target_idx) {
//         std::vector<int> neighbors;
//         for (size_t i = 0; i < points.size(); ++i) {
//             if (i == target_idx) continue;
//             if (distSq(points[target_idx], points[i]) <= EPSILON * EPSILON) {
//                 neighbors.push_back(i);
//             }
//         }
//         return neighbors;
//     }

//     void updateCoreDistance(std::vector<Point>& points, int idx, const std::vector<int>& neighbors) {
//         if (neighbors.size() < MIN_PTS - 1) { 
//             points[idx].core_dist = std::numeric_limits<float>::infinity();
//         } else {
//             std::vector<float> dists;
//             for (int n_idx : neighbors) {
//                 dists.push_back(distSq(points[idx], points[n_idx]));
//             }
//             std::sort(dists.begin(), dists.end());
//             points[idx].core_dist = std::sqrt(dists[MIN_PTS - 2]); 
//         }
//     }

//     void runOPTICS(std::vector<Point>& points, std::vector<int>& ordered_list) {
//         std::vector<std::vector<int>> all_neighbors(points.size());
        
//         for(size_t i=0; i<points.size(); ++i) {
//             all_neighbors[i] = getNeighbors(points, i);
//             updateCoreDistance(points, i, all_neighbors[i]);
//         }

//         for (size_t i = 0; i < points.size(); ++i) {
//             if (points[i].processed || std::isinf(points[i].core_dist)) continue;

//             std::vector<int> seeds;
//             update(points, i, all_neighbors[i], seeds); 

//             while (!seeds.empty()) {
//                 auto it = std::min_element(seeds.begin(), seeds.end(), 
//                     [&points](int a, int b) { return points[a].reach_dist < points[b].reach_dist; });
                
//                 int curr_idx = *it;
//                 seeds.erase(it);

//                 if(points[curr_idx].processed) continue;

//                 update(points, curr_idx, all_neighbors[curr_idx], seeds);
//             }
//         }
//     }
    
//     void update(std::vector<Point>& points, int idx, const std::vector<int>& neighbors, std::vector<int>& seeds) {
//         points[idx].processed = true;
//         if (std::isinf(points[idx].core_dist)) return;

//         for (int n_idx : neighbors) {
//             if (points[n_idx].processed) continue;

//             float dist = std::sqrt(distSq(points[idx], points[n_idx]));
//             float new_reach_dist = std::max(points[idx].core_dist, dist);

//             if (std::isinf(points[n_idx].reach_dist)) {
//                 points[n_idx].reach_dist = new_reach_dist;
//                 seeds.push_back(n_idx);
//             } else if (new_reach_dist < points[n_idx].reach_dist) {
//                 points[n_idx].reach_dist = new_reach_dist;
//             }
//         }
//     }

//     void processAndInitializeLandmarks(const std::vector<std::vector<Point>>& clusters, const std_msgs::Header& scan_header) {
//         std::vector<Point> global_centroids;

//         // Lấy TF từ Laser Frame sang Global Frame (odom/map)
//         geometry_msgs::TransformStamped transformStamped;
//         try {
//             // Chờ tối đa 0.1s để lấy Transform tại đúng thời điểm quét Lidar
//             transformStamped = tf_buffer_.lookupTransform(global_frame_, scan_header.frame_id, scan_header.stamp, ros::Duration(0.1));
//         } catch (tf2::TransformException &ex) {
//             ROS_WARN_THROTTLE(2.0, "Could not transform from %s to %s: %s", scan_header.frame_id.c_str(), global_frame_.c_str(), ex.what());
//             return; // Nếu không có TF, bỏ qua frame này để tránh sai số
//         }

//         // 1. Tính tâm cụm ở Local Frame, sau đó chuyển sang Global Frame
//         for (const auto& cluster : clusters) {
//             float sum_x = 0, sum_y = 0;
//             for (const auto& p : cluster) {
//                 sum_x += p.x;
//                 sum_y += p.y;
//             }
            
//             // Tâm ở tọa độ Lidar (Local)
//             geometry_msgs::PointStamped pt_local;
//             pt_local.point.x = sum_x / cluster.size();
//             pt_local.point.y = sum_y / cluster.size();
//             pt_local.point.z = 0.0;

//             // Chuyển đổi sang Global Frame
//             geometry_msgs::PointStamped pt_global;
//             tf2::doTransform(pt_local, pt_global, transformStamped);

//             Point centroid_global;
//             centroid_global.x = pt_global.point.x;
//             centroid_global.y = pt_global.point.y;
//             global_centroids.push_back(centroid_global);
//         }

//         // 2. Data Association TRÊN TỌA ĐỘ GLOBAL
//         for (const auto& detected_centroid : global_centroids) {
//             bool is_new_landmark = true;

//             if (!global_landmarks_.empty()) {
//                 float min_dist_sq = std::numeric_limits<float>::infinity();
//                 int matched_idx = -1;

//                 for (size_t i = 0; i < global_landmarks_.size(); ++i) {
//                     float d_sq = distSq(detected_centroid, global_landmarks_[i]);
//                     if (d_sq < min_dist_sq) {
//                         min_dist_sq = d_sq;
//                         matched_idx = i;
//                     }
//                 }

//                 if (min_dist_sq <= ASSOCIATION_THRESHOLD * ASSOCIATION_THRESHOLD) {
//                     is_new_landmark = false;
//                     // Bật dòng dưới nếu bạn muốn làm mịn vị trí landmark cũ
//                     // global_landmarks_[matched_idx].x = 0.8 * global_landmarks_[matched_idx].x + 0.2 * detected_centroid.x;
//                     // global_landmarks_[matched_idx].y = 0.8 * global_landmarks_[matched_idx].y + 0.2 * detected_centroid.y;
//                 }
//             }

//             // 3. Khởi tạo Landmark Mới
//             if (is_new_landmark) {
//                 Point new_landmark;
//                 new_landmark.id = global_landmark_id_counter_++;
//                 new_landmark.x = detected_centroid.x;
//                 new_landmark.y = detected_centroid.y;
                
//                 global_landmarks_.push_back(new_landmark);
//                 ROS_INFO("[INIT] New Landmark ID: %d | X(global): %.2f | Y(global): %.2f", 
//                          new_landmark.id, new_landmark.x, new_landmark.y);
//             }
//         }
//     }

//     void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
//         std::vector<Point> raw_points;
//         int id_counter = 0;

//         for (size_t i = 0; i < msg->ranges.size(); ++i) {
//             float r = msg->ranges[i];
//             if (std::isinf(r) || r < msg->range_min || r > msg->range_max) continue;
//             if (msg->intensities[i] <= INTENSITY_THRESHOLD) continue;

//             float angle = msg->angle_min + i * msg->angle_increment;
//             Point p;
//             p.id = id_counter++;
//             p.x = r * std::cos(angle);
//             p.y = r * std::sin(angle);
//             p.intensity = msg->intensities[i];
//             raw_points.push_back(p);
//         }

//         if (raw_points.empty()) return;

//         std::vector<int> ordered_output; 
//         runOPTICS(raw_points, ordered_output);

//         std::vector<std::vector<Point>> clusters;
//         std::vector<bool> visited(raw_points.size(), false);
//         for(size_t i=0; i<raw_points.size(); ++i) {
//             if (visited[i] || std::isinf(raw_points[i].core_dist)) continue; 

//             std::vector<Point> cluster;
//             std::vector<int> queue;
//             queue.push_back(i);
//             visited[i] = true;

//             while(!queue.empty()) {
//                 int curr = queue.back();
//                 queue.pop_back();
//                 cluster.push_back(raw_points[curr]);

//                 std::vector<int> nbs = getNeighbors(raw_points, curr);
//                 for(int nb : nbs) {
//                     if (!visited[nb]) {
//                         if (raw_points[curr].core_dist != std::numeric_limits<float>::infinity()) {
//                              visited[nb] = true;
//                              queue.push_back(nb);
//                         }
//                     }
//                 }
//             }
//             if (cluster.size() >= MIN_PTS) {
//                 clusters.push_back(cluster);
//             }
//         }

//         // Truyền thêm msg->header để lấy thông tin timestamp và frame_id của Lidar
//         processAndInitializeLandmarks(clusters, msg->header);

//         // Hiển thị Marker lên Rviz
//         publishGlobalLandmarks();
//     }

//     void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
//         geometry_msgs::PoseStamped pose;
//         pose.header = msg->header;
//         pose.pose = msg->pose.pose;
//         poses_.push_back(pose);
//         current_pose_ = pose;
//         ROS_INFO("Received odometry: x=%.2f, y=%.2f", pose.pose.position.x, pose.pose.position.y);
//     }

//     void publishGlobalLandmarks() {
//         visualization_msgs::MarkerArray marker_array;

//         visualization_msgs::Marker delete_marker;
//         delete_marker.action = visualization_msgs::Marker::DELETEALL;
//         marker_array.markers.push_back(delete_marker);

//         for (const auto& landmark : global_landmarks_) {
//             visualization_msgs::Marker marker;
//             marker.header.frame_id = global_frame_; // Bắt buộc phải vẽ trên Global Frame (odom)
//             marker.header.stamp = ros::Time::now();
//             marker.ns = "global_landmarks";
//             marker.id = landmark.id * 2; 
//             marker.type = visualization_msgs::Marker::SPHERE;
//             marker.action = visualization_msgs::Marker::ADD;
//             marker.pose.position.x = landmark.x;
//             marker.pose.position.y = landmark.y;
//             marker.pose.position.z = 0.0;
//             marker.pose.orientation.w = 1.0;
//             marker.scale.x = 0.2; marker.scale.y = 0.2; marker.scale.z = 0.2;
//             marker.color.a = 1.0; marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0; 

//             marker_array.markers.push_back(marker);
            
//             visualization_msgs::Marker text_marker = marker;
//             text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
//             text_marker.id = (landmark.id * 2) + 1; 
//             text_marker.text = "LM " + std::to_string(landmark.id);
//             text_marker.pose.position.z = 0.3;
//             text_marker.scale.z = 0.15; 
//             text_marker.color.r = 1.0; text_marker.color.g = 1.0; text_marker.color.b = 1.0;
//             marker_array.markers.push_back(text_marker);
//         }
//         marker_pub_.publish(marker_array);
//     }
// };

// int main(int argc, char** argv) {
//     ros::init(argc, argv, "optics_extractor");
//     LandmarkExtractor node;
//     ros::spin();
//     return 0;
// }


// #include <ros/ros.h>
// #include <sensor_msgs/LaserScan.h>
// #include <visualization_msgs/MarkerArray.h>
// #include <nav_msgs/Odometry.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <cmath>
// #include <vector>
// #include <limits>
// #include <algorithm>

// // Thêm các thư viện TF2
// #include <tf2_ros/transform_listener.h>
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
// #include <geometry_msgs/PointStamped.h>
// #include <geometry_msgs/TransformStamped.h>
// #include <tf2/utils.h>
// #include <tf2_ros/transform_broadcaster.h>

// // --- THƯ VIỆN GTSAM ---
// #include <gtsam/geometry/Pose2.h>
// #include <gtsam/geometry/Point2.h>
// #include <gtsam/nonlinear/NonlinearFactorGraph.h>
// #include <gtsam/nonlinear/Values.h>
// #include <gtsam/nonlinear/ISAM2.h>
// #include <gtsam/slam/BetweenFactor.h>
// #include <gtsam/slam/BearingRangeFactor.h>
// #include <gtsam/slam/PriorFactor.h>
// #include <gtsam/inference/Symbol.h>

// using namespace gtsam;

// // --- CẤU HÌNH ---
// const int MIN_PTS = 8;             
// const float EPSILON = 0.8f;        
// const float CLUSTER_THRESHOLD = 0.5f; 
// const float INTENSITY_THRESHOLD = 20000.0f; 
// const float ASSOCIATION_THRESHOLD = 1.0f; 

// struct Point {
//     int id;
//     float x;
//     float y;
//     float intensity;
//     float core_dist;        
//     float reach_dist;       
//     bool processed;         
    
//     Point() : id(-1), x(0), y(0), intensity(0), 
//               core_dist(std::numeric_limits<float>::infinity()), 
//               reach_dist(std::numeric_limits<float>::infinity()), 
//               processed(false) {}
// };

// class LandmarkExtractor {
// public:
//     LandmarkExtractor() : tf_listener_(tf_buffer_) {
//         // nh_.param<std::string>("global_frame", global_frame_, "odom_rf2o");
//         nh_.param<std::string>("global_frame", global_frame_, "map");
//         scan_sub_ = nh_.subscribe("/scan_1", 10, &LandmarkExtractor::scanCallback, this);
//         odom_sub_ = nh_.subscribe("/odom_rf2o", 50, &LandmarkExtractor::odomCallback, this);
//         marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/landmark_markers", 10);
        
//         global_landmark_id_counter_ = 0;
//         pose_idx_ = 0;
//         odom_initialized_ = false;

//         // --- KHỞI TẠO GTSAM & iSAM2 ---
//         ISAM2Params parameters;
//         parameters.relinearizeThreshold = 0.1;
//         parameters.relinearizeSkip = 1;
//         isam2_ = new ISAM2(parameters);

//         // Khai báo mô hình nhiễu (Covariance Matrix)
//         prior_noise_ = noiseModel::Diagonal::Sigmas(Vector3(0.01, 0.01, 0.01)); // Gốc tọa độ rất chắc chắn
//         odom_noise_  = noiseModel::Diagonal::Sigmas(Vector3(0.05, 0.05, 0.02)); // Nhiễu tịnh tiến và góc xoay
//         meas_noise_  = noiseModel::Diagonal::Sigmas(Vector2(0.05, 0.1));        // Nhiễu Lidar: góc (bearing) và khoảng cách (range)
        
//         ROS_INFO("OPTICS Landmark Extractor with GTSAM Started. Waiting for Odometry...");
//     }

//     ~LandmarkExtractor() {
//         delete isam2_;
//     }

// private:
//     ros::NodeHandle nh_;
//     ros::Subscriber scan_sub_;
//     ros::Publisher marker_pub_;
//     ros::Subscriber odom_sub_;
//     tf2_ros::TransformBroadcaster tf_broadcaster_;
//     std::vector<Point> global_landmarks_;
//     int global_landmark_id_counter_;

//     // GTSAM Variables
//     ISAM2* isam2_;
//     NonlinearFactorGraph graph_;
//     Values initial_estimates_;
    
//     noiseModel::Diagonal::shared_ptr prior_noise_;
//     noiseModel::Diagonal::shared_ptr odom_noise_;
//     noiseModel::Diagonal::shared_ptr meas_noise_;

//     int pose_idx_;
//     bool odom_initialized_;
//     Pose2 current_odom_pose_;    // Tọa độ Odometry thô nhận được liên tục
//     Pose2 last_odom_pose_;       // Tọa độ Odometry ở step trước
//     Pose2 last_optimized_pose_;  // Tọa độ đã được GTSAM nắn lại ở step trước

//     tf2_ros::Buffer tf_buffer_;
//     tf2_ros::TransformListener tf_listener_;
//     std::string global_frame_;

//     float distSq(const Point& a, const Point& b) {
//         return (a.x - b.x)*(a.x - b.x) + (a.y - b.y)*(a.y - b.y);
//     }

//     std::vector<int> getNeighbors(const std::vector<Point>& points, int target_idx) {
//         std::vector<int> neighbors;
//         for (size_t i = 0; i < points.size(); ++i) {
//             if (i == target_idx) continue;
//             if (distSq(points[target_idx], points[i]) <= EPSILON * EPSILON) {
//                 neighbors.push_back(i);
//             }
//         }
//         return neighbors;
//     }

//     void updateCoreDistance(std::vector<Point>& points, int idx, const std::vector<int>& neighbors) {
//         if (neighbors.size() < MIN_PTS - 1) { 
//             points[idx].core_dist = std::numeric_limits<float>::infinity();
//         } else {
//             std::vector<float> dists;
//             for (int n_idx : neighbors) {
//                 dists.push_back(distSq(points[idx], points[n_idx]));
//             }
//             std::sort(dists.begin(), dists.end());
//             points[idx].core_dist = std::sqrt(dists[MIN_PTS - 2]); 
//         }
//     }

//     void runOPTICS(std::vector<Point>& points, std::vector<int>& ordered_list) {
//         std::vector<std::vector<int>> all_neighbors(points.size());
//         for(size_t i=0; i<points.size(); ++i) {
//             all_neighbors[i] = getNeighbors(points, i);
//             updateCoreDistance(points, i, all_neighbors[i]);
//         }
//         for (size_t i = 0; i < points.size(); ++i) {
//             if (points[i].processed || std::isinf(points[i].core_dist)) continue;
//             std::vector<int> seeds;
//             update(points, i, all_neighbors[i], seeds); 
//             while (!seeds.empty()) {
//                 auto it = std::min_element(seeds.begin(), seeds.end(), 
//                     [&points](int a, int b) { return points[a].reach_dist < points[b].reach_dist; });
//                 int curr_idx = *it;
//                 seeds.erase(it);
//                 if(points[curr_idx].processed) continue;
//                 update(points, curr_idx, all_neighbors[curr_idx], seeds);
//             }
//         }
//     }
    
//     void update(std::vector<Point>& points, int idx, const std::vector<int>& neighbors, std::vector<int>& seeds) {
//         points[idx].processed = true;
//         if (std::isinf(points[idx].core_dist)) return;
//         for (int n_idx : neighbors) {
//             if (points[n_idx].processed) continue;
//             float dist = std::sqrt(distSq(points[idx], points[n_idx]));
//             float new_reach_dist = std::max(points[idx].core_dist, dist);
//             if (std::isinf(points[n_idx].reach_dist)) {
//                 points[n_idx].reach_dist = new_reach_dist;
//                 seeds.push_back(n_idx);
//             } else if (new_reach_dist < points[n_idx].reach_dist) {
//                 points[n_idx].reach_dist = new_reach_dist;
//             }
//         }
//     }

//     void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
//         double yaw = tf2::getYaw(msg->pose.pose.orientation);
//         current_odom_pose_ = Pose2(msg->pose.pose.position.x, msg->pose.pose.position.y, yaw);
//         odom_initialized_ = true;
//     }

//     void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
//         if (!odom_initialized_) return;

//         std::vector<Point> raw_points;
//         int id_counter = 0;
//         bool has_intensities = (msg->intensities.size() == msg->ranges.size());

//         for (size_t i = 0; i < msg->ranges.size(); ++i) {
//             float r = msg->ranges[i];
            
//             // Bảo vệ chống tràn RAM do Lidar sinh ra NaN / Inf
//             if (std::isnan(r) || std::isinf(r) || r <= msg->range_min || r >= msg->range_max) continue;
//             if (has_intensities && msg->intensities[i] <= INTENSITY_THRESHOLD) continue;

//             float angle = msg->angle_min + i * msg->angle_increment;
//             Point p;
//             p.id = id_counter++;
//             p.x = r * std::cos(angle);
//             p.y = r * std::sin(angle);
//             p.intensity = has_intensities ? msg->intensities[i] : 0.0f;
//             raw_points.push_back(p);
//         }

//         if (raw_points.empty()) return;

//         std::vector<int> ordered_output; 
//         runOPTICS(raw_points, ordered_output);

//         std::vector<std::vector<Point>> clusters;
//         std::vector<bool> visited(raw_points.size(), false);
//         for(size_t i=0; i<raw_points.size(); ++i) {
//             if (visited[i] || std::isinf(raw_points[i].core_dist)) continue; 
//             std::vector<Point> cluster;
//             std::vector<int> queue;
//             queue.push_back(i);
//             visited[i] = true;
//             while(!queue.empty()) {
//                 int curr = queue.back();
//                 queue.pop_back();
//                 cluster.push_back(raw_points[curr]);
//                 std::vector<int> nbs = getNeighbors(raw_points, curr);
//                 for(int nb : nbs) {
//                     if (!visited[nb]) {
//                         if (raw_points[curr].core_dist != std::numeric_limits<float>::infinity()) {
//                              visited[nb] = true;
//                              queue.push_back(nb);
//                         }
//                     }
//                 }
//             }
//             if (cluster.size() >= MIN_PTS) {
//                 clusters.push_back(cluster);
//             }
//         }

//         // --- GỌI HÀM SLAM GTSAM ---
//         processGTSAM(clusters);
//         publishGlobalLandmarks();
//     }

//     void processGTSAM(const std::vector<std::vector<Point>>& clusters) {
//         // Lưu trữ odom hiện tại để tránh data rác nếu callback odom chạy song song
//         Pose2 current_odom = current_odom_pose_;

//         if (pose_idx_ == 0) {
//             // Frame đầu tiên: Đặt cọc (PriorFactor)
//             graph_.add(PriorFactor<Pose2>(Symbol('x', 0), current_odom, prior_noise_));
//             initial_estimates_.insert(Symbol('x', 0), current_odom);
//             last_odom_pose_ = current_odom;
//             last_optimized_pose_ = current_odom;
//         } else {
//             // Các Frame tiếp theo: Thêm liên kết Odometry (BetweenFactor)
//             Pose2 delta_odom = last_odom_pose_.between(current_odom);
//             graph_.add(BetweenFactor<Pose2>(Symbol('x', pose_idx_ - 1), Symbol('x', pose_idx_), delta_odom, odom_noise_));
            
//             // Dự đoán vị trí hiện tại dựa trên vị trí "đã tối ưu" trước đó
//             Pose2 predicted_pose = last_optimized_pose_.compose(delta_odom);
//             initial_estimates_.insert(Symbol('x', pose_idx_), predicted_pose);
            
//             last_odom_pose_ = current_odom;
//             last_optimized_pose_ = predicted_pose; // Cập nhật tạm thời bằng dự đoán
//         }

//         // Xử lý các Landmark thu được
//         for (const auto& cluster : clusters) {
//             float sum_x = 0, sum_y = 0;
//             for (const auto& p : cluster) {
//                 sum_x += p.x;
//                 sum_y += p.y;
//             }
//             // Tọa độ local của Landmark so với robot
//             float local_x = sum_x / cluster.size();
//             float local_y = sum_y / cluster.size();

//             // Tính Range & Bearing cho GTSAM
//             double range = std::sqrt(local_x * local_x + local_y * local_y);
//             Rot2 bearing = Rot2::atan2(local_y, local_x);

//             // Tọa độ Global (dự đoán) để Data Association
//             Point2 local_pt(local_x, local_y);
//             Point2 global_pt = last_optimized_pose_.transformFrom(local_pt);

//             // Data Association đơn giản (Euclidean Distance)
//             int matched_id = -1;
//             float min_dist_sq = std::numeric_limits<float>::infinity();
            
//             for (const auto& lm : global_landmarks_) {
//                 float dx = global_pt.x() - lm.x;
//                 float dy = global_pt.y() - lm.y;
//                 float dist_sq = dx * dx + dy * dy;
                
//                 if (dist_sq < min_dist_sq) {
//                     min_dist_sq = dist_sq;
//                     matched_id = lm.id;
//                 }
//             }

//             if (min_dist_sq > ASSOCIATION_THRESHOLD * ASSOCIATION_THRESHOLD) {
//                 // Đây là Landmark mới
//                 matched_id = global_landmark_id_counter_++;
//                 Point new_lm;
//                 new_lm.id = matched_id;
//                 new_lm.x = global_pt.x();
//                 new_lm.y = global_pt.y();
//                 global_landmarks_.push_back(new_lm);

//                 // Cấp giá trị phỏng đoán ban đầu cho Node Landmark mới
//                 initial_estimates_.insert(Symbol('l', matched_id), global_pt);
//                 ROS_INFO("[INIT] New Landmark ID: %d | X: %.2f | Y: %.2f", matched_id, global_pt.x(), global_pt.y());
//             }

//             // Thêm Observation Factor (Lidar nối với Landmark)
//             graph_.add(BearingRangeFactor<Pose2, Point2>(
//                 Symbol('x', pose_idx_), Symbol('l', matched_id), bearing, range, meas_noise_));
//         }

//         // --- CHẠY TỐI ƯU HÓA iSAM2 ---
//         isam2_->update(graph_, initial_estimates_);
        
//         // Reset đồ thị để chuẩn bị cho step tiếp theo (iSAM đã ghi nhớ vào bên trong nó)
//         graph_.resize(0);
//         initial_estimates_.clear();

//         // Lấy kết quả đã tối ưu hóa
//         Values current_estimate = isam2_->calculateEstimate();
//         last_optimized_pose_ = current_estimate.at<Pose2>(Symbol('x', pose_idx_));

//         // Cập nhật lại mảng global_landmarks_ để vẽ lên RViz
//         for (auto& lm : global_landmarks_) {
//             if (current_estimate.exists(Symbol('l', lm.id))) {
//                 Point2 opt_pt = current_estimate.at<Point2>(Symbol('l', lm.id));
//                 lm.x = opt_pt.x();
//                 lm.y = opt_pt.y();
//             }
//         }

//         pose_idx_++;

//         // --- XUẤT TF BÙ TRỪ TỪ GTSAM (MAP -> ODOM) ---
//         // Tọa độ robot theo GTSAM (chuẩn)
//         Pose2 optimized_pose = last_optimized_pose_; 
//         // Tọa độ robot theo Odom thô
//         Pose2 raw_odom_pose = current_odom_pose_; 

//         // Tính toán phần chênh lệch (Sự sửa sai của SLAM)
//         // map_T_odom = map_T_laser * (odom_T_laser)^-1
//         Pose2 map_to_odom = optimized_pose.compose(raw_odom_pose.inverse());

//         // Đóng gói thành bản tin TF để gửi cho RViz
//         geometry_msgs::TransformStamped transformStamped;
//         transformStamped.header.stamp = ros::Time::now();
//         transformStamped.header.frame_id = global_frame_; // "map"
//         transformStamped.child_frame_id = "odom_rf2o";    // "odom"

//         transformStamped.transform.translation.x = map_to_odom.x();
//         transformStamped.transform.translation.y = map_to_odom.y();
//         transformStamped.transform.translation.z = 0.0;

//         tf2::Quaternion q;
//         q.setRPY(0, 0, map_to_odom.theta());
//         transformStamped.transform.rotation.x = q.x();
//         transformStamped.transform.rotation.y = q.y();
//         transformStamped.transform.rotation.z = q.z();
//         transformStamped.transform.rotation.w = q.w();

//         // Phát lên hệ thống ROS
//         tf_broadcaster_.sendTransform(transformStamped);
//     }

//     void publishGlobalLandmarks() {
//         visualization_msgs::MarkerArray marker_array;
//         visualization_msgs::Marker delete_marker;
//         delete_marker.action = visualization_msgs::Marker::DELETEALL;
//         marker_array.markers.push_back(delete_marker);

//         for (const auto& landmark : global_landmarks_) {
//             visualization_msgs::Marker marker;
//             marker.header.frame_id = global_frame_; 
//             marker.header.stamp = ros::Time::now();
//             marker.ns = "global_landmarks";
//             marker.id = landmark.id * 2; 
//             marker.type = visualization_msgs::Marker::SPHERE;
//             marker.action = visualization_msgs::Marker::ADD;
//             marker.pose.position.x = landmark.x;
//             marker.pose.position.y = landmark.y;
//             marker.pose.position.z = 0.0;
//             marker.pose.orientation.w = 1.0;
//             marker.scale.x = 0.2; marker.scale.y = 0.2; marker.scale.z = 0.2;
//             marker.color.a = 1.0; marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0; 

//             marker_array.markers.push_back(marker);
            
//             visualization_msgs::Marker text_marker = marker;
//             text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
//             text_marker.id = (landmark.id * 2) + 1; 
//             text_marker.text = "LM " + std::to_string(landmark.id);
//             text_marker.pose.position.z = 0.3;
//             text_marker.scale.z = 0.15; 
//             text_marker.color.r = 1.0; text_marker.color.g = 1.0; text_marker.color.b = 1.0;
//             marker_array.markers.push_back(text_marker);
//         }
//         marker_pub_.publish(marker_array);
//     }
// };

// int main(int argc, char** argv) {
//     ros::init(argc, argv, "optics_extractor");
//     LandmarkExtractor node;
//     ros::spin();
//     return 0;
// }

// #include <ros/ros.h>
// #include <sensor_msgs/LaserScan.h>
// #include <visualization_msgs/MarkerArray.h>
// #include <nav_msgs/Odometry.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <cmath>
// #include <vector>
// #include <limits>
// #include <algorithm>

// #include <tf2_ros/transform_listener.h>
// #include <tf2_ros/transform_broadcaster.h> // THÊM BROADCASTER
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
// #include <geometry_msgs/PointStamped.h>
// #include <geometry_msgs/TransformStamped.h>
// #include <tf2/utils.h>

// #include <gtsam/geometry/Pose2.h>
// #include <gtsam/geometry/Point2.h>
// #include <gtsam/nonlinear/NonlinearFactorGraph.h>
// #include <gtsam/nonlinear/Values.h>
// #include <gtsam/nonlinear/ISAM2.h>
// #include <gtsam/slam/BetweenFactor.h>
// #include <gtsam/slam/BearingRangeFactor.h>
// #include <gtsam/slam/PriorFactor.h>
// #include <gtsam/inference/Symbol.h>

// using namespace gtsam;

// const int MIN_PTS = 8;             
// const float EPSILON = 0.8f;        
// const float CLUSTER_THRESHOLD = 0.5f; 
// const float INTENSITY_THRESHOLD = 20000.0f; 
// const float ASSOCIATION_THRESHOLD = 1.0f; 

// struct Point {
//     int id; float x; float y; float intensity;
//     float core_dist; float reach_dist; bool processed;         
//     Point() : id(-1), x(0), y(0), intensity(0), 
//               core_dist(std::numeric_limits<float>::infinity()), 
//               reach_dist(std::numeric_limits<float>::infinity()), 
//               processed(false) {}
// };

// class LandmarkExtractor {
// public:
//     LandmarkExtractor() : tf_listener_(tf_buffer_) {
//         // Bắt buộc đổi Global Frame thành map để tách biệt với Odom
//         nh_.param<std::string>("global_frame", global_frame_, "map");
//         odom_child_frame_ = "base_link"; // Tên mặc định của tâm robot

//         scan_sub_ = nh_.subscribe("/scan_1", 10, &LandmarkExtractor::scanCallback, this);
//         odom_sub_ = nh_.subscribe("/odom_rf2o", 50, &LandmarkExtractor::odomCallback, this);
//         marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/landmark_markers", 10);
        
//         global_landmark_id_counter_ = 0; pose_idx_ = 0; odom_initialized_ = false;

//         ISAM2Params parameters;
//         parameters.relinearizeThreshold = 0.1;
//         parameters.relinearizeSkip = 1;
//         isam2_ = new ISAM2(parameters);

//         prior_noise_ = noiseModel::Diagonal::Sigmas(Vector3(0.01, 0.01, 0.01)); 
//         odom_noise_  = noiseModel::Diagonal::Sigmas(Vector3(0.05, 0.05, 0.02)); 
//         meas_noise_  = noiseModel::Diagonal::Sigmas(Vector2(0.05, 0.1));        
        
//         ROS_INFO("OPTICS Landmark GTSAM Started. Waiting for Odometry...");
//     }
//     ~LandmarkExtractor() { delete isam2_; }

// private:
//     ros::NodeHandle nh_; ros::Subscriber scan_sub_; ros::Publisher marker_pub_; ros::Subscriber odom_sub_;
//     std::vector<Point> global_landmarks_; int global_landmark_id_counter_;
    
//     ISAM2* isam2_; NonlinearFactorGraph graph_; Values initial_estimates_;
//     noiseModel::Diagonal::shared_ptr prior_noise_, odom_noise_, meas_noise_;
    
//     int pose_idx_; bool odom_initialized_;
//     Pose2 current_odom_pose_, last_odom_pose_, last_optimized_pose_;

//     tf2_ros::Buffer tf_buffer_;
//     tf2_ros::TransformListener tf_listener_;
//     tf2_ros::TransformBroadcaster tf_broadcaster_; // Phát TF map -> odom
//     std::string global_frame_;
//     std::string odom_child_frame_; // Khung tọa độ tâm robot

//     float distSq(const Point& a, const Point& b) { return (a.x - b.x)*(a.x - b.x) + (a.y - b.y)*(a.y - b.y); }

//     std::vector<int> getNeighbors(const std::vector<Point>& points, int target_idx) {
//         std::vector<int> nbs;
//         for (size_t i = 0; i < points.size(); ++i) {
//             if (i == target_idx) continue;
//             if (distSq(points[target_idx], points[i]) <= EPSILON * EPSILON) nbs.push_back(i);
//         }
//         return nbs;
//     }

//     void updateCoreDistance(std::vector<Point>& points, int idx, const std::vector<int>& nbs) {
//         if (nbs.size() < MIN_PTS - 1) { points[idx].core_dist = std::numeric_limits<float>::infinity(); } 
//         else {
//             std::vector<float> dists;
//             for (int n_idx : nbs) dists.push_back(distSq(points[idx], points[n_idx]));
//             std::sort(dists.begin(), dists.end());
//             points[idx].core_dist = std::sqrt(dists[MIN_PTS - 2]); 
//         }
//     }

//     void runOPTICS(std::vector<Point>& points, std::vector<int>& ordered_list) {
//         std::vector<std::vector<int>> all_nbs(points.size());
//         for(size_t i=0; i<points.size(); ++i) { all_nbs[i] = getNeighbors(points, i); updateCoreDistance(points, i, all_nbs[i]); }
//         for (size_t i = 0; i < points.size(); ++i) {
//             if (points[i].processed || std::isinf(points[i].core_dist)) continue;
//             std::vector<int> seeds; update(points, i, all_nbs[i], seeds); 
//             while (!seeds.empty()) {
//                 auto it = std::min_element(seeds.begin(), seeds.end(), [&points](int a, int b) { return points[a].reach_dist < points[b].reach_dist; });
//                 int curr_idx = *it; seeds.erase(it);
//                 if(points[curr_idx].processed) continue;
//                 update(points, curr_idx, all_nbs[curr_idx], seeds);
//             }
//         }
//     }
    
//     void update(std::vector<Point>& points, int idx, const std::vector<int>& nbs, std::vector<int>& seeds) {
//         points[idx].processed = true;
//         if (std::isinf(points[idx].core_dist)) return;
//         for (int n_idx : nbs) {
//             if (points[n_idx].processed) continue;
//             float dist = std::sqrt(distSq(points[idx], points[n_idx]));
//             float new_reach_dist = std::max(points[idx].core_dist, dist);
//             if (std::isinf(points[n_idx].reach_dist)) {
//                 points[n_idx].reach_dist = new_reach_dist; seeds.push_back(n_idx);
//             } else if (new_reach_dist < points[n_idx].reach_dist) { points[n_idx].reach_dist = new_reach_dist; }
//         }
//     }

//     void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
//         odom_child_frame_ = msg->child_frame_id; // Tự động lấy tên frame Tâm Robot
//         double yaw = tf2::getYaw(msg->pose.pose.orientation);
//         current_odom_pose_ = Pose2(msg->pose.pose.position.x, msg->pose.pose.position.y, yaw);
//         odom_initialized_ = true;
//     }

//     void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
//         if (!odom_initialized_) return;

//         // BÙ TRỪ LỆCH TÂM CẢM BIẾN (EXTRINSIC CALIBRATION)
//         geometry_msgs::TransformStamped sensor_to_base_tf;
//         try {
//             sensor_to_base_tf = tf_buffer_.lookupTransform(
//                 odom_child_frame_,     // Khung tâm Robot (vd: base_link)
//                 msg->header.frame_id,  // Khung Lidar (vd: scan_1)
//                 ros::Time(0),
//                 ros::Duration(0.1)
//             );
//         } catch (tf2::TransformException &ex) {
//             ROS_WARN_THROTTLE(2.0, "Đang chờ cấu hình TF từ Lidar sang Tâm xe...");
//             return;
//         }

//         std::vector<Point> raw_points;
//         int id_counter = 0;
//         bool has_intensities = (msg->intensities.size() == msg->ranges.size());

//         for (size_t i = 0; i < msg->ranges.size(); ++i) {
//             float r = msg->ranges[i];
//             if (std::isnan(r) || std::isinf(r) || r <= msg->range_min || r >= msg->range_max) continue;
//             if (has_intensities && msg->intensities[i] <= INTENSITY_THRESHOLD) continue;

//             float angle = msg->angle_min + i * msg->angle_increment;
//             Point p; p.id = id_counter++; p.x = r * std::cos(angle); p.y = r * std::sin(angle);
//             p.intensity = has_intensities ? msg->intensities[i] : 0.0f; raw_points.push_back(p);
//         }

//         if (raw_points.empty()) return;

//         std::vector<int> ordered_output; runOPTICS(raw_points, ordered_output);

//         std::vector<std::vector<Point>> clusters;
//         std::vector<bool> visited(raw_points.size(), false);
//         for(size_t i=0; i<raw_points.size(); ++i) {
//             if (visited[i] || std::isinf(raw_points[i].core_dist)) continue; 
//             std::vector<Point> cluster; std::vector<int> queue;
//             queue.push_back(i); visited[i] = true;
//             while(!queue.empty()) {
//                 int curr = queue.back(); queue.pop_back(); cluster.push_back(raw_points[curr]);
//                 std::vector<int> nbs = getNeighbors(raw_points, curr);
//                 for(int nb : nbs) {
//                     if (!visited[nb]) {
//                         if (raw_points[curr].core_dist != std::numeric_limits<float>::infinity()) {
//                              visited[nb] = true; queue.push_back(nb);
//                         }
//                     }
//                 }
//             }
//             if (cluster.size() >= MIN_PTS) clusters.push_back(cluster);
//         }

//         // Đưa thêm thông tin bù trừ vào GTSAM
//         processGTSAM(clusters, sensor_to_base_tf);
//         publishGlobalLandmarks();
//     }

//     void processGTSAM(const std::vector<std::vector<Point>>& clusters, const geometry_msgs::TransformStamped& sensor_to_base_tf) {
//         Pose2 current_odom = current_odom_pose_;

//         if (pose_idx_ == 0) {
//             graph_.add(PriorFactor<Pose2>(Symbol('x', 0), current_odom, prior_noise_));
//             initial_estimates_.insert(Symbol('x', 0), current_odom);
//             last_odom_pose_ = current_odom;
//             last_optimized_pose_ = current_odom;
//         } else {
//             Pose2 delta_odom = last_odom_pose_.between(current_odom);
//             graph_.add(BetweenFactor<Pose2>(Symbol('x', pose_idx_ - 1), Symbol('x', pose_idx_), delta_odom, odom_noise_));
            
//             Pose2 predicted_pose = last_optimized_pose_.compose(delta_odom);
//             initial_estimates_.insert(Symbol('x', pose_idx_), predicted_pose);
            
//             last_odom_pose_ = current_odom;
//             last_optimized_pose_ = predicted_pose; 
//         }

//         for (const auto& cluster : clusters) {
//             float sum_x = 0, sum_y = 0;
//             for (const auto& p : cluster) {
//                 sum_x += p.x; sum_y += p.y;
//             }
//             // 1. Tọa độ tâm cụm dựa trên Lidar
//             geometry_msgs::PointStamped pt_laser;
//             pt_laser.point.x = sum_x / cluster.size();
//             pt_laser.point.y = sum_y / cluster.size();
//             pt_laser.point.z = 0.0;

//             // 2. Dịch tọa độ cụm đó về TÂM ROBOT
//             geometry_msgs::PointStamped pt_base;
//             tf2::doTransform(pt_laser, pt_base, sensor_to_base_tf);

//             float local_x = pt_base.point.x;
//             float local_y = pt_base.point.y;

//             // Tính Range & Bearing chuẩn xác cho GTSAM từ Tâm robot
//             double range = std::sqrt(local_x * local_x + local_y * local_y);
//             Rot2 bearing = Rot2::atan2(local_y, local_x);

//             Point2 local_pt(local_x, local_y);
//             Point2 global_pt = last_optimized_pose_.transformFrom(local_pt);

//             int matched_id = -1;
//             float min_dist_sq = std::numeric_limits<float>::infinity();
            
//             for (const auto& lm : global_landmarks_) {
//                 float dx = global_pt.x() - lm.x; float dy = global_pt.y() - lm.y;
//                 float dist_sq = dx * dx + dy * dy;
//                 if (dist_sq < min_dist_sq) { min_dist_sq = dist_sq; matched_id = lm.id; }
//             }

//             if (min_dist_sq > ASSOCIATION_THRESHOLD * ASSOCIATION_THRESHOLD) {
//                 matched_id = global_landmark_id_counter_++;
//                 Point new_lm; new_lm.id = matched_id; new_lm.x = global_pt.x(); new_lm.y = global_pt.y();
//                 global_landmarks_.push_back(new_lm);
//                 initial_estimates_.insert(Symbol('l', matched_id), global_pt);
//             }

//             graph_.add(BearingRangeFactor<Pose2, Point2>(Symbol('x', pose_idx_), Symbol('l', matched_id), bearing, range, meas_noise_));
//         }

//         isam2_->update(graph_, initial_estimates_);
//         graph_.resize(0); initial_estimates_.clear();

//         Values current_estimate = isam2_->calculateEstimate();
//         last_optimized_pose_ = current_estimate.at<Pose2>(Symbol('x', pose_idx_));

//         for (auto& lm : global_landmarks_) {
//             if (current_estimate.exists(Symbol('l', lm.id))) {
//                 Point2 opt_pt = current_estimate.at<Point2>(Symbol('l', lm.id));
//                 lm.x = opt_pt.x(); lm.y = opt_pt.y();
//             }
//         }
//         pose_idx_++;

//         // --- BƯỚC ĐÓNG VÒNG KINEMATIC: PHÁT TF BÙ TRỪ TỪ MAP -> ODOM ---
//         Pose2 optimized_pose = last_optimized_pose_; // Tọa độ thật sau tối ưu
//         Pose2 raw_odom_pose = current_odom;          // Tọa độ Odometry bị trôi

//         Pose2 map_to_odom = optimized_pose.compose(raw_odom_pose.inverse());

//         geometry_msgs::TransformStamped t_stamped;
//         t_stamped.header.stamp = ros::Time::now();
//         t_stamped.header.frame_id = global_frame_; // "map"
//         t_stamped.child_frame_id = "odom_rf2o";    // "odom"

//         t_stamped.transform.translation.x = map_to_odom.x();
//         t_stamped.transform.translation.y = map_to_odom.y();
//         t_stamped.transform.translation.z = 0.0;

//         tf2::Quaternion q; q.setRPY(0, 0, map_to_odom.theta());
//         t_stamped.transform.rotation.x = q.x(); t_stamped.transform.rotation.y = q.y();
//         t_stamped.transform.rotation.z = q.z(); t_stamped.transform.rotation.w = q.w();

//         tf_broadcaster_.sendTransform(t_stamped);
//     }

//     void publishGlobalLandmarks() {
//         visualization_msgs::MarkerArray marker_array;
//         visualization_msgs::Marker delete_marker; delete_marker.action = visualization_msgs::Marker::DELETEALL; marker_array.markers.push_back(delete_marker);

//         for (const auto& landmark : global_landmarks_) {
//             visualization_msgs::Marker marker;
//             marker.header.frame_id = global_frame_; marker.header.stamp = ros::Time::now(); marker.ns = "global_landmarks";
//             marker.id = landmark.id * 2; marker.type = visualization_msgs::Marker::SPHERE; marker.action = visualization_msgs::Marker::ADD;
//             marker.pose.position.x = landmark.x; marker.pose.position.y = landmark.y; marker.pose.position.z = 0.0; marker.pose.orientation.w = 1.0;
//             marker.scale.x = 0.2; marker.scale.y = 0.2; marker.scale.z = 0.2;
//             marker.color.a = 1.0; marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0; 
//             marker_array.markers.push_back(marker);
            
//             visualization_msgs::Marker text_marker = marker;
//             text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING; text_marker.id = (landmark.id * 2) + 1; text_marker.text = "LM " + std::to_string(landmark.id);
//             text_marker.pose.position.z = 0.3; text_marker.scale.z = 0.15; 
//             text_marker.color.r = 1.0; text_marker.color.g = 1.0; text_marker.color.b = 1.0;
//             marker_array.markers.push_back(text_marker);
//         }
//         marker_pub_.publish(marker_array);
//     }
// };

// int main(int argc, char** argv) {
//     ros::init(argc, argv, "optics_extractor");
//     LandmarkExtractor node;
//     ros::spin();
//     return 0;
// }

#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <visualization_msgs/MarkerArray.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <cmath>
#include <vector>
#include <limits>
#include <algorithm>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/utils.h>

#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/BearingRangeFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/inference/Symbol.h>

#include <Eigen/Core>

using namespace gtsam;

const int MIN_PTS = 8;             
const float EPSILON = 0.8f;        
const float CLUSTER_THRESHOLD = 0.5f; 
const float INTENSITY_THRESHOLD = 20000.0f; 
const float ASSOCIATION_THRESHOLD = 1.0f; 

const double MAP_RESOLUTION = 0.05; 
const int MAP_WIDTH = 1000;         
const int MAP_HEIGHT = 1000;        
const double MAP_ORIGIN_X = -25.0;  
const double MAP_ORIGIN_Y = -25.0;

const double L_OCC = 0.85;   
const double L_FREE = -0.4;  
const double L_MAX = 100.0;
const double L_MIN = -100.0;

struct Point {
    int id; float x; float y; float intensity;
    float core_dist; float reach_dist; bool processed;         
    Point() : id(-1), x(0), y(0), intensity(0), 
              core_dist(std::numeric_limits<float>::infinity()), 
              reach_dist(std::numeric_limits<float>::infinity()), 
              processed(false) {}
};

struct ScanData {
    int pose_id;
    std::vector<Point2> local_hits;
};

class LandmarkExtractor {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW 

    LandmarkExtractor() : tf_listener_(tf_buffer_) {
        nh_.param<std::string>("global_frame", global_frame_, "map");

        scan_sub_ = nh_.subscribe("/scan_1", 10, &LandmarkExtractor::scanCallback, this);
        odom_sub_ = nh_.subscribe("/odom_rf2o", 50, &LandmarkExtractor::odomCallback, this);
        marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/landmark_markers", 10);
        map_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>("/map", 1, true); 
        
        global_landmark_id_counter_ = 0; pose_idx_ = 0; scan_counter_ = 0; odom_initialized_ = false;

        ISAM2Params parameters;
        parameters.relinearizeThreshold = 0.1;
        parameters.relinearizeSkip = 1;
        isam2_ = new ISAM2(parameters);

        prior_noise_ = noiseModel::Diagonal::Sigmas(Vector3(0.01, 0.01, 0.01)); 
        odom_noise_  = noiseModel::Diagonal::Sigmas(Vector3(0.05, 0.05, 0.02)); 
        meas_noise_  = noiseModel::Diagonal::Sigmas(Vector2(0.05, 0.1));        

        log_odds_map_.assign(MAP_WIDTH * MAP_HEIGHT, 0.0);
        
        ROS_INFO("Graph SLAM (With Map Rollback) Started.");
    }
    ~LandmarkExtractor() { delete isam2_; }

private:
    ros::NodeHandle nh_; 
    ros::Subscriber scan_sub_, odom_sub_; 
    ros::Publisher marker_pub_, map_pub_;
    
    std::vector<Point> global_landmarks_; 
    int global_landmark_id_counter_;
    std::vector<ScanData> saved_scans_;
    
    ISAM2* isam2_; NonlinearFactorGraph graph_; Values initial_estimates_;
    noiseModel::Diagonal::shared_ptr prior_noise_, odom_noise_, meas_noise_;
    
    int pose_idx_, scan_counter_; 
    bool odom_initialized_;
    Pose2 current_odom_pose_, last_odom_pose_, last_optimized_pose_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    tf2_ros::TransformBroadcaster tf_broadcaster_; 
    
    std::string global_frame_;
    std::string odom_frame_id_;    
    std::string odom_child_frame_; 

    std::vector<double> log_odds_map_;

    bool worldToMap(double wx, double wy, int& mx, int& my) {
        if (wx < MAP_ORIGIN_X || wy < MAP_ORIGIN_Y) return false;
        mx = (int)((wx - MAP_ORIGIN_X) / MAP_RESOLUTION);
        my = (int)((wy - MAP_ORIGIN_Y) / MAP_RESOLUTION);
        if (mx < 0 || mx >= MAP_WIDTH || my < 0 || my >= MAP_HEIGHT) return false;
        return true;
    }

    int getIndex(int mx, int my) { return my * MAP_WIDTH + mx; }

    std::vector<std::pair<int, int>> getBresenhamLine(int x0, int y0, int x1, int y1) {
        std::vector<std::pair<int, int>> line;
        int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
        int err = dx + dy, e2;
        while (true) {
            if (x0 == x1 && y0 == y1) break; 
            line.push_back({x0, y0});
            e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
        return line;
    }

    float distSq(const Point& a, const Point& b) { return (a.x - b.x)*(a.x - b.x) + (a.y - b.y)*(a.y - b.y); }

    std::vector<int> getNeighbors(const std::vector<Point>& points, int target_idx) {
        std::vector<int> nbs;
        for (size_t i = 0; i < points.size(); ++i) {
            if (i == target_idx) continue;
            if (distSq(points[target_idx], points[i]) <= EPSILON * EPSILON) nbs.push_back(i);
        }
        return nbs;
    }

    void updateCoreDistance(std::vector<Point>& points, int idx, const std::vector<int>& nbs) {
        if (nbs.size() < MIN_PTS - 1) { points[idx].core_dist = std::numeric_limits<float>::infinity(); } 
        else {
            std::vector<float> dists;
            for (int n_idx : nbs) dists.push_back(distSq(points[idx], points[n_idx]));
            std::sort(dists.begin(), dists.end());
            points[idx].core_dist = std::sqrt(dists[MIN_PTS - 2]); 
        }
    }

    void runOPTICS(std::vector<Point>& points, std::vector<int>& ordered_list) {
        std::vector<std::vector<int>> all_nbs(points.size());
        for(size_t i=0; i<points.size(); ++i) { all_nbs[i] = getNeighbors(points, i); updateCoreDistance(points, i, all_nbs[i]); }
        for (size_t i = 0; i < points.size(); ++i) {
            if (points[i].processed || std::isinf(points[i].core_dist)) continue;
            std::vector<int> seeds; update(points, i, all_nbs[i], seeds); 
            while (!seeds.empty()) {
                auto it = std::min_element(seeds.begin(), seeds.end(), [&points](int a, int b) { return points[a].reach_dist < points[b].reach_dist; });
                int curr_idx = *it; seeds.erase(it);
                if(points[curr_idx].processed) continue;
                update(points, curr_idx, all_nbs[curr_idx], seeds);
            }
        }
    }
    
    void update(std::vector<Point>& points, int idx, const std::vector<int>& nbs, std::vector<int>& seeds) {
        points[idx].processed = true;
        if (std::isinf(points[idx].core_dist)) return;
        for (int n_idx : nbs) {
            if (points[n_idx].processed) continue;
            float dist = std::sqrt(distSq(points[idx], points[n_idx]));
            float new_reach_dist = std::max(points[idx].core_dist, dist);
            if (std::isinf(points[n_idx].reach_dist)) {
                points[n_idx].reach_dist = new_reach_dist; seeds.push_back(n_idx);
            } else if (new_reach_dist < points[n_idx].reach_dist) { points[n_idx].reach_dist = new_reach_dist; }
        }
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        odom_frame_id_ = msg->header.frame_id;   
        odom_child_frame_ = msg->child_frame_id; 
        
        double yaw = tf2::getYaw(msg->pose.pose.orientation);
        current_odom_pose_ = Pose2(msg->pose.pose.position.x, msg->pose.pose.position.y, yaw);
        odom_initialized_ = true;
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        if (!odom_initialized_) return;

        geometry_msgs::TransformStamped sensor_to_base_tf;
        try {
            sensor_to_base_tf = tf_buffer_.lookupTransform(
                odom_child_frame_, msg->header.frame_id, ros::Time(0), ros::Duration(0.05));
        } catch (tf2::TransformException &ex) { return; }

        std::vector<Point> raw_points;
        ScanData current_scan;
        current_scan.pose_id = pose_idx_;
        
        int id_counter = 0;
        bool has_intensities = (msg->intensities.size() == msg->ranges.size());

        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            float r = msg->ranges[i];
            if (std::isnan(r) || std::isinf(r) || r <= msg->range_min || r >= msg->range_max) continue;

            float angle = msg->angle_min + i * msg->angle_increment;
            geometry_msgs::PointStamped pt_hit, pt_base;
            pt_hit.point.x = r * std::cos(angle);
            pt_hit.point.y = r * std::sin(angle);
            pt_hit.point.z = 0.0;
            tf2::doTransform(pt_hit, pt_base, sensor_to_base_tf);
            current_scan.local_hits.push_back(Point2(pt_base.point.x, pt_base.point.y));

            if (has_intensities && msg->intensities[i] <= INTENSITY_THRESHOLD) continue;

            Point p; p.id = id_counter++; p.x = r * std::cos(angle); p.y = r * std::sin(angle);
            p.intensity = has_intensities ? msg->intensities[i] : 0.0f; raw_points.push_back(p);
        }

        saved_scans_.push_back(current_scan);

        if (!raw_points.empty()) {
            std::vector<int> ordered_output; runOPTICS(raw_points, ordered_output);

            std::vector<std::vector<Point>> clusters;
            std::vector<bool> visited(raw_points.size(), false);
            for(size_t i=0; i<raw_points.size(); ++i) {
                if (visited[i] || std::isinf(raw_points[i].core_dist)) continue; 
                std::vector<Point> cluster; std::vector<int> queue;
                queue.push_back(i); visited[i] = true;
                while(!queue.empty()) {
                    int curr = queue.back(); queue.pop_back(); cluster.push_back(raw_points[curr]);
                    std::vector<int> nbs = getNeighbors(raw_points, curr);
                    for(int nb : nbs) {
                        if (!visited[nb]) {
                            if (raw_points[curr].core_dist != std::numeric_limits<float>::infinity()) {
                                 visited[nb] = true; queue.push_back(nb);
                            }
                        }
                    }
                }
                if (cluster.size() >= MIN_PTS) clusters.push_back(cluster);
            }
            processGTSAM(clusters, sensor_to_base_tf, msg->header.stamp);
        } else {
            processGTSAM({}, sensor_to_base_tf, msg->header.stamp);
        }

        scan_counter_++;

        if (scan_counter_ % 20 == 0) {
            redrawMapFromHistory();
        } else {
            updateOccupancyGridIncremental(current_scan, last_optimized_pose_);
        }

        if (scan_counter_ % 5 == 0) {
            publishMap(msg->header.stamp);
            publishGlobalLandmarks(msg->header.stamp);
        }
    }

    void processGTSAM(const std::vector<std::vector<Point>>& clusters, const geometry_msgs::TransformStamped& sensor_to_base_tf, const ros::Time& stamp) {
        Pose2 current_odom = current_odom_pose_;

        if (pose_idx_ == 0) {
            graph_.add(PriorFactor<Pose2>(Symbol('x', 0), current_odom, prior_noise_));
            initial_estimates_.insert(Symbol('x', 0), current_odom);
            last_odom_pose_ = current_odom;
            last_optimized_pose_ = current_odom;
        } else {
            Pose2 delta_odom = last_odom_pose_.between(current_odom);
            graph_.add(BetweenFactor<Pose2>(Symbol('x', pose_idx_ - 1), Symbol('x', pose_idx_), delta_odom, odom_noise_));
            Pose2 predicted_pose = last_optimized_pose_.compose(delta_odom);
            initial_estimates_.insert(Symbol('x', pose_idx_), predicted_pose);
            last_odom_pose_ = current_odom;
            last_optimized_pose_ = predicted_pose; 
        }

        for (const auto& cluster : clusters) {
            float sum_x = 0, sum_y = 0;
            for (const auto& p : cluster) { sum_x += p.x; sum_y += p.y; }
            geometry_msgs::PointStamped pt_laser, pt_base;
            pt_laser.point.x = sum_x / cluster.size(); pt_laser.point.y = sum_y / cluster.size(); pt_laser.point.z = 0.0;
            tf2::doTransform(pt_laser, pt_base, sensor_to_base_tf);

            float local_x = pt_base.point.x; float local_y = pt_base.point.y;
            double range = std::sqrt(local_x * local_x + local_y * local_y);
            Rot2 bearing = Rot2::atan2(local_y, local_x);

            Point2 local_pt(local_x, local_y);
            Point2 global_pt = last_optimized_pose_.transformFrom(local_pt);

            int matched_id = -1; float min_dist_sq = std::numeric_limits<float>::infinity();
            for (const auto& lm : global_landmarks_) {
                float dx = global_pt.x() - lm.x; float dy = global_pt.y() - lm.y;
                float dist_sq = dx * dx + dy * dy;
                if (dist_sq < min_dist_sq) { min_dist_sq = dist_sq; matched_id = lm.id; }
            }

            if (min_dist_sq > ASSOCIATION_THRESHOLD * ASSOCIATION_THRESHOLD) {
                matched_id = global_landmark_id_counter_++;
                Point new_lm; new_lm.id = matched_id; new_lm.x = global_pt.x(); new_lm.y = global_pt.y();
                global_landmarks_.push_back(new_lm);
                initial_estimates_.insert(Symbol('l', matched_id), global_pt);
            }

            graph_.add(BearingRangeFactor<Pose2, Point2>(Symbol('x', pose_idx_), Symbol('l', matched_id), bearing, range, meas_noise_));
        }

        isam2_->update(graph_, initial_estimates_);
        graph_.resize(0); initial_estimates_.clear();

        Values current_estimate = isam2_->calculateEstimate();
        last_optimized_pose_ = current_estimate.at<Pose2>(Symbol('x', pose_idx_));

        for (auto& lm : global_landmarks_) {
            if (current_estimate.exists(Symbol('l', lm.id))) {
                Point2 opt_pt = current_estimate.at<Point2>(Symbol('l', lm.id));
                lm.x = opt_pt.x(); lm.y = opt_pt.y();
            }
        }
        pose_idx_++;

        Pose2 map_to_odom = last_optimized_pose_.compose(current_odom.inverse());
        geometry_msgs::TransformStamped t_stamped;
        
        t_stamped.header.stamp = stamp;            
        t_stamped.header.frame_id = global_frame_; 
        t_stamped.child_frame_id = odom_frame_id_; 

        t_stamped.transform.translation.x = map_to_odom.x();
        t_stamped.transform.translation.y = map_to_odom.y();
        t_stamped.transform.translation.z = 0.0;

        tf2::Quaternion q; q.setRPY(0, 0, map_to_odom.theta());
        t_stamped.transform.rotation.x = q.x(); t_stamped.transform.rotation.y = q.y();
        t_stamped.transform.rotation.z = q.z(); t_stamped.transform.rotation.w = q.w();

        tf_broadcaster_.sendTransform(t_stamped);
    }

    void updateOccupancyGridIncremental(const ScanData& scan, const Pose2& pose) {
        int mx_robot, my_robot;
        if (!worldToMap(pose.x(), pose.y(), mx_robot, my_robot)) return;

        for (const auto& local_hit : scan.local_hits) {
            Point2 global_hit = pose.transformFrom(local_hit);
            int mx_hit, my_hit;
            if (worldToMap(global_hit.x(), global_hit.y(), mx_hit, my_hit)) {
                auto free_cells = getBresenhamLine(mx_robot, my_robot, mx_hit, my_hit);
                for (const auto& cell : free_cells) {
                    int idx = getIndex(cell.first, cell.second);
                    log_odds_map_[idx] += L_FREE;
                    if (log_odds_map_[idx] < L_MIN) log_odds_map_[idx] = L_MIN;
                }
                int hit_idx = getIndex(mx_hit, my_hit);
                log_odds_map_[hit_idx] += L_OCC;
                if (log_odds_map_[hit_idx] > L_MAX) log_odds_map_[hit_idx] = L_MAX;
            }
        }
    }

    void redrawMapFromHistory() {
        std::fill(log_odds_map_.begin(), log_odds_map_.end(), 0.0);
        Values current_estimates = isam2_->calculateEstimate();

        for (const auto& scan : saved_scans_) {
            if (!current_estimates.exists(Symbol('x', scan.pose_id))) continue;
            
            Pose2 opt_pose = current_estimates.at<Pose2>(Symbol('x', scan.pose_id));
            int mx_robot, my_robot;
            if (!worldToMap(opt_pose.x(), opt_pose.y(), mx_robot, my_robot)) continue;

            for (const auto& local_hit : scan.local_hits) {
                Point2 global_hit = opt_pose.transformFrom(local_hit);
                int mx_hit, my_hit;
                if (worldToMap(global_hit.x(), global_hit.y(), mx_hit, my_hit)) {
                    auto free_cells = getBresenhamLine(mx_robot, my_robot, mx_hit, my_hit);
                    for (const auto& cell : free_cells) {
                        int idx = getIndex(cell.first, cell.second);
                        log_odds_map_[idx] += L_FREE;
                        if (log_odds_map_[idx] < L_MIN) log_odds_map_[idx] = L_MIN;
                    }
                    int hit_idx = getIndex(mx_hit, my_hit);
                    log_odds_map_[hit_idx] += L_OCC;
                    if (log_odds_map_[hit_idx] > L_MAX) log_odds_map_[hit_idx] = L_MAX;
                }
            }
        }
    }

    void publishMap(const ros::Time& stamp) {
        nav_msgs::OccupancyGrid map_msg;
        map_msg.header.stamp = stamp; 
        map_msg.header.frame_id = global_frame_; 
        
        map_msg.info.resolution = MAP_RESOLUTION;
        map_msg.info.width = MAP_WIDTH;
        map_msg.info.height = MAP_HEIGHT;
        map_msg.info.origin.position.x = MAP_ORIGIN_X;
        map_msg.info.origin.position.y = MAP_ORIGIN_Y;
        map_msg.info.origin.position.z = 0.0;
        map_msg.info.origin.orientation.w = 1.0;

        map_msg.data.resize(MAP_WIDTH * MAP_HEIGHT);

        for (size_t i = 0; i < log_odds_map_.size(); ++i) {
            if (log_odds_map_[i] == 0.0) { map_msg.data[i] = -1; } 
            else {
                double prob = 1.0 - (1.0 / (1.0 + std::exp(log_odds_map_[i])));
                map_msg.data[i] = (int8_t)(prob * 100.0);
            }
        }
        map_pub_.publish(map_msg);
    }

    void publishGlobalLandmarks(const ros::Time& stamp) {
        visualization_msgs::MarkerArray marker_array;
        visualization_msgs::Marker delete_marker; delete_marker.action = visualization_msgs::Marker::DELETEALL; marker_array.markers.push_back(delete_marker);

        for (const auto& landmark : global_landmarks_) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = global_frame_; marker.header.stamp = stamp; marker.ns = "global_landmarks";
            marker.id = landmark.id * 2; marker.type = visualization_msgs::Marker::SPHERE; marker.action = visualization_msgs::Marker::ADD;
            marker.pose.position.x = landmark.x; marker.pose.position.y = landmark.y; marker.pose.position.z = 0.0; marker.pose.orientation.w = 1.0;
            marker.scale.x = 0.2; marker.scale.y = 0.2; marker.scale.z = 0.2;
            marker.color.a = 1.0; marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0; 
            marker_array.markers.push_back(marker);
            
            visualization_msgs::Marker text_marker = marker;
            text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING; text_marker.id = (landmark.id * 2) + 1; text_marker.text = "LM " + std::to_string(landmark.id);
            text_marker.pose.position.z = 0.3; text_marker.scale.z = 0.15; 
            text_marker.color.r = 1.0; text_marker.color.g = 1.0; text_marker.color.b = 1.0;
            marker_array.markers.push_back(text_marker);
        }
        marker_pub_.publish(marker_array);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "optics_extractor");
    LandmarkExtractor* node = new LandmarkExtractor();
    ros::spin();
    delete node;
    return 0;
}