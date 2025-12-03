#include "radar_obstacle_detector/radar_pointcloud_subscriber.h"
#include <pcl/segmentation/sac_segmentation.h>      // SACSegmentation
#include <pcl/filters/extract_indices.h>            // ExtractIndices
#include <pcl/filters/voxel_grid.h>    
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h> 
#include <pcl/filters/statistical_outlier_removal.h>

RadarPointCloudSubscriber::RadarPointCloudSubscriber()
    : min_points(5), epsilon(0.5), max_frames(1) 
{

    std::string radar_points_topic;
    std::string radar_cluster_topic;
    std::string visualize_radar_topic;
    std::string dbscan_bbox_topic;
    std::string cluster_output_topic;
    ros::NodeHandle private_nh("~"); 

    private_nh.param("radar_points_topic", radar_points_topic, std::string("radar_points_topic"));
    private_nh.param("radar_cluster_topic", radar_cluster_topic, std::string("/radar/clusters"));
    private_nh.param("visualize_radar_topic", visualize_radar_topic, std::string("/radar/visualization"));
    private_nh.param("dbscan_bbox_topic", dbscan_bbox_topic, std::string("/radar/dbscan_bbox"));
    private_nh.param("cluster_output_topic", cluster_output_topic, std::string("/radar/cluster_output"));
    pointcloud_sub_ = nh.subscribe(radar_points_topic, 1, &RadarPointCloudSubscriber::radarPointCloudCallback, this);
    // cluster_sub_ = nh.subscribe(radar_cluster_topic, 1, &RadarPointCloudSubscriber::radarClusterCallback, this);
    cluster_view_ = nh.advertise<visualization_msgs::MarkerArray>(visualize_radar_topic, 1);
    object_pub_ = nh.advertise<radar_obstacle_detector::ObjectList>(dbscan_bbox_topic, 1);
    cluster_pub_ = nh.advertise<sensor_msgs::PointCloud2>(cluster_output_topic, 1);
    pub_filtered_ = nh.advertise<sensor_msgs::PointCloud2>("/radar/filtered_cloud", 1);
    std::cout << "Subscribed to radar points topic: " << radar_points_topic << std::endl;   
}

RadarPointCloudSubscriber::~RadarPointCloudSubscriber() {

}

void remove_plane(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
                  Eigen::Vector3f axis, float eps_deg, float dist_thr)
{
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(dist_thr);
    seg.setAxis(axis);
    seg.setEpsAngle(eps_deg * M_PI / 180.0f);
    seg.setInputCloud(cloud);

    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    seg.segment(*inliers, *coefficients);

    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(inliers);
    extract.setNegative(true);

    pcl::PointCloud<pcl::PointXYZ>::Ptr temp(new pcl::PointCloud<pcl::PointXYZ>);
    extract.filter(*temp);

    cloud = temp;
}

void RadarPointCloudSubscriber::radarPointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*cloud_msg, *cloud);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);


    for (const auto& point : cloud->points) {
        if (point.y < -2 || point.y > 2 || point.z < -0.5 || point.z > 1.0 || point.x < 0.0 || point.x > 4.0) {
            continue;
        }
        if (std::isnan(point.x) || std::isnan(point.y) || std::isnan(point.z)) {
            continue;
        }
        pcl::PointXYZ filtered_point;
        filtered_point.x = point.x;
        filtered_point.y = point.y;
        filtered_point.z = point.z;
        cloud_filtered->points.push_back(filtered_point);
    }
    // int max_iterations = 3;
    // int iter = 0;
    // // 去除地面
    // remove_plane(cloud_filtered, Eigen::Vector3f(0.0, 0.0, 1.0), 25.0, 0.5);
    // // // 去除天花板
    // remove_plane(cloud_filtered, Eigen::Vector3f(0.0, 0.0, 1.0), 25.0, 0.5);
    // // // 去除左前侧墙面
    // remove_plane(cloud_filtered, Eigen::Vector3f(0.0, 1.0, 0.0), 25.0, 0.5);
    // // 去除右前侧墙面
    // remove_plane(cloud_filtered, Eigen::Vector3f(0.0, 1.0, 0.0), 25.0, 0.5);
    // // 去除前墙面
    // remove_plane(cloud_filtered, Eigen::Vector3f(1.0, 0.0, 0.0), 25.0, 0.5);
    std::cout<< "Point cloud after plane removal has " << cloud_filtered->size() << " points." << std::endl;
    Eigen::Vector4f min_pt, max_pt;
    pcl::getMinMax3D(*cloud_filtered, min_pt, max_pt);
    std::cout << "Point cloud bounds: " << "min(" << min_pt[0] << ", " << min_pt[1] << ", " << min_pt[2] << "), max(" << max_pt[0] << ", " << max_pt[1] << ", " << max_pt[2] << ")" << std::endl;
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud_filtered);
    voxel.setLeafSize(0.05f, 0.05f, 0.05f);
    voxel.filter(*cloud_filtered);
    std::cout<< "Point cloud after voxel grid filter has " << cloud_filtered->size() << " points." << std::endl;
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud_filtered);
    sor.setMeanK(50);
    sor.setStddevMulThresh(1.0);
    sor.filter(*cloud_filtered);
    std::cout<< "Point cloud after statistical outlier removal has " << cloud_filtered->size() << " points." << std::endl;

    points.clear();
    for (const auto& p : cloud_filtered->points) {
        points.emplace_back(p.x, p.y, p.z);
    }
    sensor_msgs::PointCloud2 cloud_filtered_msg;
    pcl::toROSMsg(*cloud_filtered, cloud_filtered_msg);
    cloud_filtered_msg.header = cloud_msg->header; // 继承原始点云坐标系等信息
    pub_filtered_.publish(cloud_filtered_msg);
    // 使用 DBSCAN 算法进行聚类
    clusters = kdtree::cluster_points(points, epsilon, min_points);
    std::cout << "DBSCAN found " << clusters.size() << " clusters." << std::endl;
    visualization_msgs::MarkerArray marker_bboxs;
    radar_obstacle_detector::ObjectList dbscan_bboxs;
    dbscan_bboxs.header = cloud_msg->header;
        // 遍历每个聚类，计算边界框
    pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_pub(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 0; i < clusters.size(); ++i) {
        dbscan::Cluster::BoundingBox box = clusters[i].ConstructBoundingBox();
        curr_boxes_.emplace_back(box);
        for(auto point : clusters[i].points){
            pcl::PointXYZ cluster_point;
            cluster_point.x = point.x();
            cluster_point.y = point.y();
            cluster_point.z = point.z();
            cluster_pub->points.push_back(cluster_point);
        }
    }
    sensor_msgs::PointCloud2::Ptr obstacle_cloud(new sensor_msgs::PointCloud2);
    pcl::toROSMsg(*(cluster_pub), *obstacle_cloud);
    obstacle_cloud->header = cloud_msg->header;
    cluster_pub_.publish(obstacle_cloud);
    // tracker.obstacleTracking(prev_boxes_, curr_boxes_, 2.0, 0.5);
    visualization_msgs::Marker clear_marker;
    clear_marker.header = cloud_msg->header;
    clear_marker.ns = "bbox_";
    clear_marker.action = visualization_msgs::Marker::DELETEALL;
    marker_bboxs.markers.push_back(clear_marker);
    for (auto box : curr_boxes_) {
            // Check if the box dimensions and center are valid before proceeding
        radar_obstacle_detector::Object object_bbox;
        object_bbox.id = box.id;
        object_bbox.position.pose.position.x = box.position[0];
        object_bbox.position.pose.position.y = box.position[1];
        object_bbox.position.pose.position.z = box.position[2];
        object_bbox.position.pose.orientation.w = box.quaternion.w();
        object_bbox.position.pose.orientation.x = box.quaternion.x();
        object_bbox.position.pose.orientation.y = box.quaternion.y();
        object_bbox.position.pose.orientation.z = box.quaternion.z();
        object_bbox.length = box.dimension[0];
        object_bbox.width = box.dimension[1];
        object_bbox.height = box.dimension[2];
        Eigen::Vector3f obstacle_eulerAngle = box.quaternion.matrix().eulerAngles(2,1,0);
        object_bbox.orientation_angle = obstacle_eulerAngle[0];
    
        dbscan_bboxs.objects.push_back(object_bbox);

        visualization_msgs::Marker marker_bbox;
        marker_bbox.header = cloud_msg->header;
        marker_bbox.pose.position.x = box.position[0];
        marker_bbox.pose.position.y = box.position[1];
        marker_bbox.pose.position.z = box.position[2];
        marker_bbox.pose.orientation.w = box.quaternion.w();
        marker_bbox.pose.orientation.x = box.quaternion.x();
        marker_bbox.pose.orientation.y = box.quaternion.y();
        marker_bbox.pose.orientation.z = box.quaternion.z();
        marker_bbox.type = visualization_msgs::Marker::LINE_STRIP;
        marker_bbox.id = box.id;
        geometry_msgs::Point pos1, pos2, pos3, pos4, pos5, pos6, pos7, pos8;
        pos1.x = box.dimension[0] / 2;
        pos1.y = box.dimension[1] / 2;
        pos1.z = box.dimension[2] / 2;

        pos2.x = box.dimension[0] / 2;
        pos2.y = box.dimension[1] / 2;
        pos2.z = -box.dimension[2] / 2;

        pos3.x = box.dimension[0] / 2;
        pos3.y = -box.dimension[1] / 2;
        pos3.z = -box.dimension[2] / 2;

        pos4.x = box.dimension[0] / 2;
        pos4.y = -box.dimension[1] / 2;
        pos4.z = box.dimension[2] / 2;

        pos5.x = -box.dimension[0] / 2;
        pos5.y = -box.dimension[1] / 2;
        pos5.z = box.dimension[2] / 2;

        pos6.x = -box.dimension[0] / 2;
        pos6.y = -box.dimension[1] / 2;
        pos6.z = -box.dimension[2] / 2;

        pos7.x = -box.dimension[0] / 2;
        pos7.y = box.dimension[1] / 2;
        pos7.z = -box.dimension[2] / 2;

        pos8.x = -box.dimension[0] / 2;
        pos8.y = box.dimension[1] / 2;
        pos8.z = box.dimension[2] / 2;
        marker_bbox.points.push_back(pos1);
        marker_bbox.points.push_back(pos2);
        marker_bbox.points.push_back(pos3);
        marker_bbox.points.push_back(pos4);
        marker_bbox.points.push_back(pos5);
        marker_bbox.points.push_back(pos6);
        marker_bbox.points.push_back(pos7);
        marker_bbox.points.push_back(pos8);
        marker_bbox.points.push_back(pos1);
        marker_bbox.points.push_back(pos4);
        marker_bbox.points.push_back(pos3);
        marker_bbox.points.push_back(pos6);
        marker_bbox.points.push_back(pos5);
        marker_bbox.points.push_back(pos8);
        marker_bbox.points.push_back(pos7);
        marker_bbox.points.push_back(pos2);
        marker_bbox.color.r = 0.0;
        marker_bbox.color.g = 1.0;
        marker_bbox.color.b = 0.0;
        marker_bbox.scale.x = 0.1;
        marker_bbox.color.a = 1.0;
        marker_bbox.lifetime = ros::Duration();
        marker_bboxs.markers.push_back(marker_bbox);
    }
    object_pub_.publish(dbscan_bboxs);
    cluster_view_.publish(marker_bboxs);
    prev_boxes_.swap(curr_boxes_);
    curr_boxes_.clear();
}

// void RadarPointCloudSubscriber::radarClusterCallback(const radar_obstacle_detector::ClusterList::ConstPtr& cluster_msg)
// {
//     points.clear();
//     for (const auto& p : cluster_msg->clusters) {
//         double x, y, z;
//         x = p.position.pose.position.x;
//         y = p.position.pose.position.y;
//         z = p.position.pose.position.z;
//         double magnitude, azimuth, elevation, vx, vy, vz;
//         vx = p.relative_velocity.twist.linear.x;
//         vy = p.relative_velocity.twist.linear.y;
//         vz = 0;
//         magnitude = std::sqrt(vx * vx + vy * vy + vz * vz);
//         azimuth = std::atan2(vy, vx);
//         elevation = std::asin(vz / magnitude);
//         double rcs = p.rcs;
//         points.push_back(dbscan::Point(x, y, z));  // 转换为 dbscan::Point 类型并存入 points 向量
//     }
//             // 使用 DBSCAN 算法进行聚类
//     clusters = kdtree::cluster_points(points, epsilon, min_points);

//     visualization_msgs::MarkerArray marker_bboxs;
//     radar_obstacle_detector::ObjectList dbscan_bboxs;
//     dbscan_bboxs.header = cluster_msg->header;
//         // 遍历每个聚类，计算边界框
//     pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_pub(new pcl::PointCloud<pcl::PointXYZ>);
//     for (int i = 0; i < clusters.size(); ++i) {
//         dbscan::Cluster::BoundingBox box = clusters[i].ConstructBoundingBox();
//         curr_boxes_.emplace_back(box);
//         for(auto point : clusters[i].points){
//             pcl::PointXYZ cluster_point;
//             cluster_point.x = point.x();
//             cluster_point.y = point.y();
//             cluster_point.z = point.z();
//             cluster_pub->points.push_back(cluster_point);
//         }
//     }
//     sensor_msgs::PointCloud2::Ptr obstacle_cloud(new sensor_msgs::PointCloud2);
//     pcl::toROSMsg(*(cluster_pub), *obstacle_cloud);
//     obstacle_cloud->header = cluster_msg->header;
//     cluster_pub_.publish(obstacle_cloud);

//     tracker.obstacleTracking(prev_boxes_, curr_boxes_, 1.0, 1.0);
//     for (auto box : curr_boxes_) {
//         radar_obstacle_detector::Object object_bbox;
//         object_bbox.id = box.id;
//         object_bbox.position.pose.position.x = box.position[0];
//         object_bbox.position.pose.position.y = box.position[1];
//         object_bbox.position.pose.position.z = box.position[2];
//         object_bbox.position.pose.orientation.w = box.quaternion.w();
//         object_bbox.position.pose.orientation.x = box.quaternion.x();
//         object_bbox.position.pose.orientation.y = box.quaternion.y();
//         object_bbox.position.pose.orientation.z = box.quaternion.z();
//         object_bbox.length = box.dimension[0];
//         object_bbox.width = box.dimension[1];
//         object_bbox.height = box.dimension[2];
//         Eigen::Vector3f obstacle_eulerAngle = box.quaternion.matrix().eulerAngles(2,1,0);
//         object_bbox.orientation_angle = obstacle_eulerAngle[0];
//         double magnitude, azimuth, elevation;
//         magnitude = box.velocity[0];
//         azimuth = box.velocity[1];
//         elevation = box.velocity[2];
//         object_bbox.relative_velocity.twist.linear.x = magnitude * std::cos(elevation) * std::cos(azimuth);
//         object_bbox.relative_velocity.twist.linear.y = magnitude * std::cos(elevation) * std::sin(azimuth);
//         object_bbox.relative_velocity.twist.linear.z = magnitude * std::sin(elevation);
//         dbscan_bboxs.objects.push_back(object_bbox);

//         visualization_msgs::Marker marker_bbox;
//         marker_bbox.header = cluster_msg->header;
//         marker_bbox.pose.position.x = box.position[0];
//         marker_bbox.pose.position.y = box.position[1];
//         marker_bbox.pose.position.z = box.position[2];
//         marker_bbox.pose.orientation.w = box.quaternion.w();
//         marker_bbox.pose.orientation.x = box.quaternion.x();
//         marker_bbox.pose.orientation.y = box.quaternion.y();
//         marker_bbox.pose.orientation.z = box.quaternion.z();
//         marker_bbox.type = visualization_msgs::Marker::LINE_STRIP;
//         marker_bbox.id = box.id;
//         geometry_msgs::Point pos1, pos2, pos3, pos4, pos5, pos6, pos7, pos8;
//         pos1.x = box.dimension[0] / 2;
//         pos1.y = box.dimension[1] / 2;
//         pos1.z = box.dimension[2] / 2;

//         pos2.x = box.dimension[0] / 2;
//         pos2.y = box.dimension[1] / 2;
//         pos2.z = -box.dimension[2] / 2;

//         pos3.x = box.dimension[0] / 2;
//         pos3.y = -box.dimension[1] / 2;
//         pos3.z = -box.dimension[2] / 2;

//         pos4.x = box.dimension[0] / 2;
//         pos4.y = -box.dimension[1] / 2;
//         pos4.z = box.dimension[2] / 2;

//         pos5.x = -box.dimension[0] / 2;
//         pos5.y = -box.dimension[1] / 2;
//         pos5.z = box.dimension[2] / 2;

//         pos6.x = -box.dimension[0] / 2;
//         pos6.y = -box.dimension[1] / 2;
//         pos6.z = -box.dimension[2] / 2;

//         pos7.x = -box.dimension[0] / 2;
//         pos7.y = box.dimension[1] / 2;
//         pos7.z = -box.dimension[2] / 2;

//         pos8.x = -box.dimension[0] / 2;
//         pos8.y = box.dimension[1] / 2;
//         pos8.z = box.dimension[2] / 2;
//         marker_bbox.points.push_back(pos1);
//         marker_bbox.points.push_back(pos2);
//         marker_bbox.points.push_back(pos3);
//         marker_bbox.points.push_back(pos4);
//         marker_bbox.points.push_back(pos5);
//         marker_bbox.points.push_back(pos6);
//         marker_bbox.points.push_back(pos7);
//         marker_bbox.points.push_back(pos8);
//         marker_bbox.points.push_back(pos1);
//         marker_bbox.points.push_back(pos4);
//         marker_bbox.points.push_back(pos3);
//         marker_bbox.points.push_back(pos6);
//         marker_bbox.points.push_back(pos5);
//         marker_bbox.points.push_back(pos8);
//         marker_bbox.points.push_back(pos7);
//         marker_bbox.points.push_back(pos2);
//         marker_bbox.color.r = 0.0;
//         marker_bbox.color.g = 1.0;
//         marker_bbox.color.b = 0.0;
//         marker_bbox.scale.x = 0.1;
//         marker_bbox.color.a = 1.0;
//         marker_bbox.lifetime.fromSec(0.1);
//         marker_bboxs.markers.push_back(marker_bbox);
//     }
//     object_pub_.publish(dbscan_bboxs);
//     cluster_view_.publish(marker_bboxs);
//     prev_boxes_.swap(curr_boxes_);
//     curr_boxes_.clear();
// }


