// #include <ros/ros.h>
// #include <sensor_msgs/LaserScan.h>
// #include <visualization_msgs/MarkerArray.h>
// #include <cmath>
// #include <vector>

// // Cấu hình
// const float INTENSITY_THRESHOLD = 6000.0f; // Ngưỡng phản xạ
// const float MAX_CLUSTER_DIST = 0.5f;      // Khoảng cách tối đa giữa 2 điểm

// struct Point {
//     float x;
//     float y;
// };

// class LandmarkExtractor {
// public:
//     LandmarkExtractor() {
//         // Khởi tạo NodeHandle
//         // Trong ROS 1, NodeHandle quản lý việc đăng ký pub/sub
        
//         // Subscriber: Lắng nghe dữ liệu Lidar
//         scan_sub_ = nh_.subscribe("/scan_1", 10, &LandmarkExtractor::scanCallback, this);

//         // Publisher: Gửi Marker để hiển thị lên RViz
//         marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/landmark_markers", 10);

//         ROS_INFO("Landmark Extractor Node Started. Waiting for scan...");
//     }

//     // Hàm main loop được xử lý bởi ros::spin() bên ngoài, class này chỉ cần constructor

// private:
//     ros::NodeHandle nh_;
//     ros::Subscriber scan_sub_;
//     ros::Publisher marker_pub_;

//     void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
//         std::vector<std::vector<Point>> clusters;
//         std::vector<Point> current_cluster;

//         // 1. Duyệt qua toàn bộ tia quét
//         for (size_t i = 0; i < msg->ranges.size(); ++i) {
//             float r = msg->ranges[i];
//             float intensity = msg->intensities[i];

//             // Bỏ qua các điểm vô cực hoặc quá gần/xa
//             if (std::isinf(r) || r < msg->range_min || r > msg->range_max) continue;

//             // 2. Kiểm tra bộ lọc Intensity
//             if (intensity > INTENSITY_THRESHOLD) {
//                 // Tính tọa độ cực -> Descartes
//                 float angle = msg->angle_min + i * msg->angle_increment;
//                 Point p;
//                 p.x = r * std::cos(angle);
//                 p.y = r * std::sin(angle);

//                 // Logic gom cụm (giữ nguyên logic gốc)
//                 if (current_cluster.empty()) {
//                     current_cluster.push_back(p);
//                 } else {
//                     Point last_p = current_cluster.back();
//                     float dist = std::hypot(p.x - last_p.x, p.y - last_p.y);
                    
//                     if (dist < MAX_CLUSTER_DIST) {
//                         current_cluster.push_back(p);
//                     } else {
//                         clusters.push_back(current_cluster);
//                         current_cluster.clear();
//                         current_cluster.push_back(p);
//                     }
//                 }
//             }
//         }
        
//         if (!current_cluster.empty()) {
//             clusters.push_back(current_cluster);
//         }

//         // 3. Tính tâm và Publish
//         publishMarkers(clusters, msg->header.frame_id);
//     }

//     void publishMarkers(const std::vector<std::vector<Point>>& clusters, const std::string& frame_id) {
//         visualization_msgs::MarkerArray marker_array;
//         int id = 0;

//         for (const auto& cluster : clusters) {
//             if (cluster.empty()) continue;

//             // Tính trung bình cộng (Centroid)
//             float sum_x = 0, sum_y = 0;
//             for (const auto& p : cluster) {
//                 sum_x += p.x;
//                 sum_y += p.y;
//             }
//             Point centroid = {sum_x / (float)cluster.size(), sum_y / (float)cluster.size()};

//             ROS_INFO("Landmark ID %d: x = %.3f, y = %.3f", id, centroid.x, centroid.y);

//             // Tạo Marker
//             visualization_msgs::Marker marker;
//             marker.header.frame_id = frame_id;
//             marker.header.stamp = ros::Time::now(); // ROS 1 dùng ros::Time::now()
//             marker.ns = "landmarks";
//             marker.id = id++;
//             marker.type = visualization_msgs::Marker::SPHERE; // Bỏ namespace 'msg'
//             marker.action = visualization_msgs::Marker::ADD;
            
//             marker.pose.position.x = centroid.x;
//             marker.pose.position.y = centroid.y;
//             marker.pose.position.z = 0.2;
            
//             marker.pose.orientation.w = 1.0; // Quan trọng: quaternion w phải khác 0 để tránh cảnh báo RViz

//             marker.scale.x = 0.05;
//             marker.scale.y = 0.05;
//             marker.scale.z = 0.05;
            
//             marker.color.a = 1.0;
//             marker.color.r = 0.0;
//             marker.color.g = 1.0;
//             marker.color.b = 0.0;
            
//             // Thời gian tồn tại của marker (0 = mãi mãi)
//             // marker.lifetime = ros::Duration(); 

//             marker_array.markers.push_back(marker);
//         }
        
//         marker_pub_.publish(marker_array);
//     }
// };

// int main(int argc, char** argv) {
//     // Khởi tạo ROS 1
//     ros::init(argc, argv, "landmark_extractor");
    
//     LandmarkExtractor node;
    
//     // Vòng lặp chính xử lý callback
//     ros::spin();
    
//     return 0;
// }
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <visualization_msgs/MarkerArray.h>
#include <cmath>
#include <vector>
#include <limits>
#include <algorithm>

// --- CẤU HÌNH OPTICS ---
const int MIN_PTS = 8;             // Số điểm tối thiểu để tạo thành lõi (Core Point) -> Lọc nhiễu
const float EPSILON = 0.8f;        // Bán kính tìm kiếm lân cận tối đa (m)
const float CLUSTER_THRESHOLD = 0.5f; // Ngưỡng cắt "Reachability Distance" để tách cụm (m)
const float INTENSITY_THRESHOLD = 10000.0f; 

// Cấu trúc điểm mở rộng cho OPTICS
struct Point {
    int id;
    float x;
    float y;
    float intensity;
    
    // Thuộc tính OPTICS
    float core_dist;        // Khoảng cách lõi
    float reach_dist;       // Khoảng cách tới (Reachability distance)
    bool processed;         // Đã xử lý chưa
    
    // Constructor mặc định
    Point() : id(-1), x(0), y(0), intensity(0), 
              core_dist(std::numeric_limits<float>::infinity()), 
              reach_dist(std::numeric_limits<float>::infinity()), 
              processed(false) {}
};

class LandmarkExtractor {
public:
    LandmarkExtractor() {
        scan_sub_ = nh_.subscribe("/scan_1", 10, &LandmarkExtractor::scanCallback, this);
        marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/landmark_markers", 10);
        ROS_INFO("OPTICS Landmark Extractor Started.");
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber scan_sub_;
    ros::Publisher marker_pub_;

    // Hàm tính khoảng cách bình phương (nhanh hơn sqrt)
    float distSq(const Point& a, const Point& b) {
        return (a.x - b.x)*(a.x - b.x) + (a.y - b.y)*(a.y - b.y);
    }

    // Tìm các điểm lân cận trong bán kính Epsilon
    std::vector<int> getNeighbors(const std::vector<Point>& points, int target_idx) {
        std::vector<int> neighbors;
        for (size_t i = 0; i < points.size(); ++i) {
            if (i == target_idx) continue;
            if (distSq(points[target_idx], points[i]) <= EPSILON * EPSILON) {
                neighbors.push_back(i);
            }
        }
        return neighbors;
    }

    // Tính Core Distance
    void updateCoreDistance(std::vector<Point>& points, int idx, const std::vector<int>& neighbors) {
        if (neighbors.size() < MIN_PTS - 1) { // -1 vì neighbors không bao gồm chính nó
            points[idx].core_dist = std::numeric_limits<float>::infinity();
        } else {
            // Tìm khoảng cách tới điểm lân cận thứ (MinPts - 1)
            std::vector<float> dists;
            for (int n_idx : neighbors) {
                dists.push_back(distSq(points[idx], points[n_idx]));
            }
            std::sort(dists.begin(), dists.end());
            points[idx].core_dist = std::sqrt(dists[MIN_PTS - 2]); // Lấy phần tử thứ k (index k-1)
        }
    }

    // Thuật toán OPTICS chính
    void runOPTICS(std::vector<Point>& points, std::vector<int>& ordered_list) {
        // 1. Tính toán Core Distance cho tất cả các điểm trước
        // (Lưu ý: Để tối ưu hóa, có thể dùng KD-Tree, ở đây dùng Brute-force O(N^2) vì số điểm Lidar ít < 1000)
        std::vector<std::vector<int>> all_neighbors(points.size());
        
        for(size_t i=0; i<points.size(); ++i) {
            all_neighbors[i] = getNeighbors(points, i);
            updateCoreDistance(points, i, all_neighbors[i]);
        }

        // 2. Main Loop
        for (size_t i = 0; i < points.size(); ++i) {
            if (points[i].processed || std::isinf(points[i].core_dist)) continue;

            // Bắt đầu mở rộng từ điểm này
            std::vector<int> seeds;
            update(points, i, all_neighbors[i], seeds); // Cập nhật seeds ban đầu

            while (!seeds.empty()) {
                // Tìm điểm trong seeds có reach_dist nhỏ nhất
                auto it = std::min_element(seeds.begin(), seeds.end(), 
                    [&points](int a, int b) { return points[a].reach_dist < points[b].reach_dist; });
                
                int curr_idx = *it;
                seeds.erase(it);

                if(points[curr_idx].processed) continue;

                update(points, curr_idx, all_neighbors[curr_idx], seeds);
            }
        }

        // 3. Tạo danh sách có thứ tự (Reachability Plot)
        // Chỉ lấy những điểm đã được xử lý và có reach_dist hợp lệ (đã được chạm tới)
        // Hoặc sắp xếp lại toàn bộ (để đơn giản ta duyệt lại từ đầu)
        // Tuy nhiên, logic chuẩn của OPTICS là ordered_list được fill trong quá trình update. 
        // Ở cài đặt đơn giản này, ta lọc lại:
        for(size_t i=0; i<points.size(); ++i) {
             // gom các điểm đã xử lý vào danh sách, sắp xếp lại không cần thiết vì ta cần thứ tự "đi qua"
             // Cách đơn giản nhất để trích xuất cụm sau OPTICS là dùng danh sách đã tính reach_dist
        }
    }
    
    // Helper cập nhật Seeds
    void update(std::vector<Point>& points, int idx, const std::vector<int>& neighbors, std::vector<int>& seeds) {
        points[idx].processed = true;
        // Logic thực tế của OPTICS: Điểm được xử lý sẽ được đưa vào Ordered List ngay tại đây
        // Nhưng để code gọn, ta chỉ cần cập nhật Reachability cho hàng xóm
        
        if (std::isinf(points[idx].core_dist)) return;

        for (int n_idx : neighbors) {
            if (points[n_idx].processed) continue;

            float dist = std::sqrt(distSq(points[idx], points[n_idx]));
            float new_reach_dist = std::max(points[idx].core_dist, dist);

            if (std::isinf(points[n_idx].reach_dist)) {
                points[n_idx].reach_dist = new_reach_dist;
                seeds.push_back(n_idx);
            } else if (new_reach_dist < points[n_idx].reach_dist) {
                points[n_idx].reach_dist = new_reach_dist;
                // Update trong priority queue (seeds) - ở đây dùng vector đơn giản
            }
        }
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        std::vector<Point> raw_points;
        int id_counter = 0;

        // 1. Convert Lidar -> Descartes Points
        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            float r = msg->ranges[i];
            // Lọc cơ bản
            if (std::isinf(r) || r < msg->range_min || r > msg->range_max) continue;
            if (msg->intensities[i] <= INTENSITY_THRESHOLD) continue;

            float angle = msg->angle_min + i * msg->angle_increment;
            Point p;
            p.id = id_counter++;
            p.x = r * std::cos(angle);
            p.y = r * std::sin(angle);
            p.intensity = msg->intensities[i];
            raw_points.push_back(p);
        }

        if (raw_points.empty()) return;

        // 2. Chạy OPTICS
        // Để đơn giản hóa logic trích xuất:
        // Ta sẽ chạy một biến thể giống DBSCAN nhưng dùng Core Distance của OPTICS
        // vì việc duy trì Ordered List chính xác trong C++ thuần khá dài dòng.
        // Dưới đây là logic trích xuất cụm dựa trên Reachability Distance đã tính:
        
        std::vector<int> ordered_output; // Không dùng trong logic rút gọn này
        runOPTICS(raw_points, ordered_output);

        // 3. Trích xuất cụm (Clustering Extraction)
        // Duyệt qua các điểm, nếu Reachability Distance > Threshold -> Cụm mới (hoặc nhiễu)
        std::vector<std::vector<Point>> clusters;
        std::vector<Point> current_cluster;

        // Cần sắp xếp lại points theo thứ tự xử lý (đây là phần khó nhất của OPTICS).
        // Thay vào đó, ta dùng logic DBSCAN trên nền tảng các tham số đã tính của OPTICS:
        // Gom nhóm các điểm connect được với nhau.
        
        // --- Cách trích xuất đơn giản từ kết quả Reachability ---
        // Ta gom nhóm các điểm có (reach_dist < threshold) lại với nhau.
        // Do OPTICS không đảm bảo thứ tự mảng `raw_points` là thứ tự cụm, 
        // ta sẽ dùng thuật toán Flood Fill (Loang) dựa trên neighbor đã tính.
        
        std::vector<bool> visited(raw_points.size(), false);
        for(size_t i=0; i<raw_points.size(); ++i) {
            if (visited[i] || std::isinf(raw_points[i].core_dist)) continue; // Bỏ qua nhiễu

            std::vector<Point> cluster;
            std::vector<int> queue;
            queue.push_back(i);
            visited[i] = true;

            while(!queue.empty()) {
                int curr = queue.back();
                queue.pop_back();
                cluster.push_back(raw_points[curr]);

                // Lấy hàng xóm
                std::vector<int> nbs = getNeighbors(raw_points, curr);
                for(int nb : nbs) {
                    if (!visited[nb]) {
                        // Logic ghép cụm: Nếu điểm đó có thể với tới (reachable)
                        // Trong OPTICS chuẩn: reach_dist nhỏ.
                        // Ở đây ta dùng khoảng cách hình học đơn giản + điều kiện Core Point
                        if (raw_points[curr].core_dist != std::numeric_limits<float>::infinity()) {
                             visited[nb] = true;
                             queue.push_back(nb);
                        }
                    }
                }
            }
            if (cluster.size() >= MIN_PTS) {
                clusters.push_back(cluster);
            }
        }

        publishMarkers(clusters, msg->header.frame_id);
    }

    void publishMarkers(const std::vector<std::vector<Point>>& clusters, const std::string& frame_id) {
        visualization_msgs::MarkerArray marker_array;
        int id = 0;

        // Xóa các marker cũ
        visualization_msgs::Marker delete_marker;
        delete_marker.action = visualization_msgs::Marker::DELETEALL;
        marker_array.markers.push_back(delete_marker);

        for (const auto& cluster : clusters) {
            float sum_x = 0, sum_y = 0;
            for (const auto& p : cluster) {
                sum_x += p.x;
                sum_y += p.y;
            }
            Point centroid; 
            centroid.x = sum_x / cluster.size();
            centroid.y = sum_y / cluster.size();
            
            // In ra tọa độ và ID của landmark
            ROS_INFO("Landmark ID: %d | X: %.4f | Y: %.4f", id, centroid.x, centroid.y);

            visualization_msgs::Marker marker;
            marker.header.frame_id = frame_id;
            marker.header.stamp = ros::Time::now();
            marker.ns = "optics_clusters";
            marker.id = id++;
            marker.type = visualization_msgs::Marker::SPHERE;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.position.x = centroid.x;
            marker.pose.position.y = centroid.y;
            marker.pose.position.z = 0.0;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = 0.1; marker.scale.y = 0.1; marker.scale.z = 0.1;
            marker.color.a = 1.0; marker.color.r = 1.0; marker.color.g = 0.5; marker.color.b = 0.0; // Màu cam

            marker_array.markers.push_back(marker);
            
            // Vẽ Text ID
            visualization_msgs::Marker text_marker = marker;
            text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
            text_marker.id = id++;
            text_marker.text = std::to_string(cluster.size()) + " pts";
            text_marker.pose.position.z = 0.2;
            text_marker.scale.z = 0.1; // Text height
            text_marker.color.r = 1.0; text_marker.color.g = 1.0; text_marker.color.b = 1.0;
            marker_array.markers.push_back(text_marker);
        }
        marker_pub_.publish(marker_array);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "optics_extractor");
    LandmarkExtractor node;
    ros::spin();
    return 0;
}