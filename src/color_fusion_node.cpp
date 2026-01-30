#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <deque>
#include <mutex>

using namespace std;

class ColorFusion
{
public:
    ColorFusion()
    {
        ros::NodeHandle nh;
        ros::NodeHandle nh_private("~");
        
        // 读取参数
        string config_file;
        nh_private.param<string>("camera_config_path", config_file, "");
        if(!loadParams(config_file)) {
            ROS_ERROR("Failed to load camera config: %s", config_file.c_str());
            ros::shutdown();
        }

        // 订阅话题
        sub_img_ = nh.subscribe("/usb_cam/image_raw", 100, &ColorFusion::img_cb, this);
        // 订阅 FAST-LIO 的 body 坐标系点云 (10Hz)
        sub_pcl_ = nh.subscribe("/cloud_registered_body", 100, &ColorFusion::pcl_cb, this);
        
        // 发布赋色后的点云
        pub_colored_cloud_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_colored", 10);

        ROS_INFO("Color Fusion Node Initialized.");
    }

private:
    ros::Subscriber sub_img_;
    ros::Subscriber sub_pcl_;
    ros::Publisher pub_colored_cloud_;
    
    deque<cv_bridge::CvImagePtr> img_buffer_;
    mutex mtx_img_;

    // 相机参数
    cv::Mat K_intrin;
    cv::Mat D_dist;
    cv::Mat R_ext; // LiDAR -> Camera Rotation
    cv::Mat T_ext; // LiDAR -> Camera Translation

    // 读取 YAML 参数
    bool loadParams(string path)
    {
        if (path.empty()) return false;
        cv::FileStorage fs(path, cv::FileStorage::READ);
        if (!fs.isOpened()) return false;

        fs["Camera.K"] >> K_intrin;
        fs["Camera.D"] >> D_dist;
        fs["Camera.Extrinsic.R"] >> R_ext;
        fs["Camera.Extrinsic.T"] >> T_ext;
        
        return true;
    }

    // 图像回调：存入缓存
    void img_cb(const sensor_msgs::ImageConstPtr& msg)
    {
        try {
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            lock_guard<mutex> lock(mtx_img_);
            img_buffer_.push_back(cv_ptr);
            
            // 限制缓存大小，防止内存溢出 (保留最近1秒的数据，即20帧左右)
            if (img_buffer_.size() > 50) img_buffer_.pop_front();
        }
        catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge exception: %s", e.what());
        }
    }

    // 点云回调：主处理逻辑
    void pcl_cb(const sensor_msgs::PointCloud2ConstPtr& msg)
    {
        // ------------------ DEBUG START ------------------
        // 打印当前缓存里有多少张图片，以及最新的雷达时间
        double pcl_time = msg->header.stamp.toSec();
        
        {
            lock_guard<mutex> lock(mtx_img_);
            if (img_buffer_.empty()) {
                ROS_WARN("Buffer empty! Waiting for images... (PCL time: %.3f)", pcl_time);
                return;
            }

            double oldest_img = img_buffer_.front()->header.stamp.toSec();
            double newest_img = img_buffer_.back()->header.stamp.toSec();
            
            // 如果雷达时间比最新的图像还要新很多，说明图像滞后了
            // 如果雷达时间比最老的图像还要老，说明雷达滞后了
            ROS_INFO_THROTTLE(1.0, "Buffer Size: %lu | PCL Time: %.3f | Img Range: [%.3f - %.3f] | Diff: %.3f", 
                              img_buffer_.size(), 
                              pcl_time, 
                              oldest_img, 
                              newest_img,
                              pcl_time - newest_img); // 正数表示雷达比图像快
        }
        // ------------------ DEBUG END ------------------

        cv_bridge::CvImagePtr best_img = nullptr;
        // 把阈值从 0.1 改大一点，改成 0.5 测试一下
        double min_diff = 0.5; 

        // 1. 寻找时间戳最近的图像
        {
            lock_guard<mutex> lock(mtx_img_);
            for (auto it = img_buffer_.begin(); it != img_buffer_.end();)
            {
                double img_time = (*it)->header.stamp.toSec();
                double diff = fabs(pcl_time - img_time);

                // 修改：不要太激进地删除旧图片，先注释掉删除逻辑，确保找到匹配
                // if (img_time < pcl_time - 0.2) {
                //     it = img_buffer_.erase(it);
                //     continue;
                // }
                
                if (diff < min_diff) {
                    min_diff = diff;
                    best_img = *it;
                }
                ++it;
            }
            
            // 简单的清理逻辑：只保留最近的30帧，防止内存溢出
            while(img_buffer_.size() > 30) {
                img_buffer_.pop_front();
            }
        }

        if (best_img == nullptr) {
            // 这里因为我们加了上面的 INFO，这个WARN可以忽略或者用来提示没找到足够近的
            ROS_WARN_THROTTLE(1.0, "No synchronized image found. Min diff was > 0.5s");
            return;
        }

        // 2. 将 ROS 点云转换为 PCL 格式
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *cloud_in);

        pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_out(new pcl::PointCloud<pcl::PointXYZRGB>);
        cloud_out->header = cloud_in->header;
        cloud_out->points.reserve(cloud_in->points.size());

        // 3. 准备投影所需的点向量
        vector<cv::Point3f> pts_lidar;
        vector<int> pts_indices;
        for (size_t i = 0; i < cloud_in->points.size(); ++i) {
            // 过滤无效点或太近的点
            if (cloud_in->points[i].x < 0.1) continue; 
            pts_lidar.push_back(cv::Point3f(cloud_in->points[i].x, cloud_in->points[i].y, cloud_in->points[i].z));
            pts_indices.push_back(i);
        }

        if (pts_lidar.empty()) return;

        // 4. 投影 (LiDAR 坐标 -> 像素坐标)
        // 使用 OpenCV 的 projectPoints 函数处理旋转、平移和畸变
        vector<cv::Point2f> pts_pixel;
        cv::Mat r_vec;
        cv::Rodrigues(R_ext, r_vec); // 旋转矩阵转向量
        
        cv::projectPoints(pts_lidar, r_vec, T_ext, K_intrin, D_dist, pts_pixel);

        // 5. 赋色
        int rows = best_img->image.rows;
        int cols = best_img->image.cols;

        for (size_t i = 0; i < pts_pixel.size(); ++i) {
            int u = cvRound(pts_pixel[i].x);
            int v = cvRound(pts_pixel[i].y);

            pcl::PointXYZRGB p_colored;
            // 复制原坐标
            p_colored.x = cloud_in->points[pts_indices[i]].x;
            p_colored.y = cloud_in->points[pts_indices[i]].y;
            p_colored.z = cloud_in->points[pts_indices[i]].z;

            // 检查像素是否在图像范围内
            if (u >= 0 && u < cols && v >= 0 && v < rows) {
                cv::Vec3b bgr = best_img->image.at<cv::Vec3b>(v, u);
                p_colored.r = bgr[2];
                p_colored.g = bgr[1];
                p_colored.b = bgr[0];
            } else {
                // 如果投影出界，默认灰色或白色
                p_colored.r = 200;
                p_colored.g = 200;
                p_colored.b = 200;
            }
            cloud_out->points.push_back(p_colored);
        }

        // 6. 发布
        sensor_msgs::PointCloud2 output_msg;
        pcl::toROSMsg(*cloud_out, output_msg);
        output_msg.header = msg->header; // 保持时间戳和 Frame ID (body)
        pub_colored_cloud_.publish(output_msg);
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "color_fusion_node");
    ColorFusion cf;
    ros::spin();
    return 0;
}

