#include "radar_obstacle_detector/radar_pointcloud_subscriber.h"
#include <pcl/segmentation/sac_segmentation.h>      // SACSegmentation
#include <pcl/filters/extract_indices.h>            // ExtractIndices
#include <pcl/filters/voxel_grid.h>    
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h> 
#include <pcl/filters/statistical_outlier_removal.h>

RadarPointCloudSubscriber::RadarPointCloudSubscriber()
    : min_points(30), epsilon(0.3), max_frames(1) 
{

    std::string radar_points_topic;
    std::string radar_cluster_topic;
    std::string visualize_radar_topic;
    std::string dbscan_bbox_topic;
    std::string cluster_output_topic;
    ros::NodeHandle private_nh("~"); 

    private_nh.param("iv_points", radar_points_topic, std::string("/iv_points"));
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
    // std::cout<< "Received point cloud with " << cloud->size() << " points." << std::endl;
    double timestampe = cloud_msg->header.stamp.toSec();
    
    for (const auto& point : cloud->points) {
        if (point.y < -3 || point.y > 3 || point.z < -0.5 || point.z > 1.0 || point.x < 0.0 || point.x > 6.0) {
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

    // remove_plane(cloud_filtered, Eigen::Vector3f(0.0, 0.0, 1.0), 25.0, 0.5);

    // remove_plane(cloud_filtered, Eigen::Vector3f(0.0, 0.0, 1.0), 25.0, 0.5);

    // remove_plane(cloud_filtered, Eigen::Vector3f(0.0, 1.0, 0.0), 25.0, 0.5);

    // remove_plane(cloud_filtered, Eigen::Vector3f(0.0, 1.0, 0.0), 25.0, 0.5);

    // remove_plane(cloud_filtered, Eigen::Vector3f(1.0, 0.0, 0.0), 25.0, 0.5);
    // std::cout<< "Point cloud after plane removal has " << cloud_filtered->size() << " points." << std::endl;
    Eigen::Vector4f min_pt, max_pt;
    pcl::getMinMax3D(*cloud_filtered, min_pt, max_pt);
    // std::cout << "Point cloud bounds: " << "min(" << min_pt[0] << ", " << min_pt[1] << ", " << min_pt[2] << "), max(" << max_pt[0] << ", " << max_pt[1] << ", " << max_pt[2] << ")" << std::endl;
    // pcl::VoxelGrid<pcl::PointXYZ> voxel;
    // voxel.setInputCloud(cloud_filtered);
    // voxel.setLeafSize(0.2f, 0.2f, 0.2f);
    // voxel.filter(*cloud_filtered);
    // std::cout<< "Point cloud after voxel grid filter has " << cloud_filtered->size() << " points." << std::endl;
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud_filtered);
    sor.setMeanK(50);
    sor.setStddevMulThresh(1);
    sor.filter(*cloud_filtered);
    // std::cout<< "Point cloud after statistical outlier removal has " << cloud_filtered->size() << " points." << std::endl;
    Eigen::Vector3f reference_point(0.0f, 0.0f, 0.0f); // Reference point (origin)

    float min_distance = std::numeric_limits<float>::max();  // Start with a very large value
    pcl::PointXYZ nearest_point;
    // Find the closest point to the reference point
    for (const auto& point : cloud_filtered->points) {
        float distance = std::sqrt(std::pow(point.x, 2) + std::pow(point.y, 2) + std::pow(point.z, 2));

        if (distance < min_distance) {
            min_distance = distance;
            nearest_point = point;
        }
    }

    // Output the minimum distance and the corresponding warning
    if (min_distance < 1.5) {
        // ROS_INFO("三级预警！！！！紧急刹车！！！(%.2f, %.2f, %.2f), 距离: %.2f m.", nearest_point.x, nearest_point.y, nearest_point.z , min_distance);
        std::cout<<"三级预警！！！！紧急刹车！！！(" << nearest_point.x << ", " << nearest_point.y << ", " << nearest_point.z<< "), 距离: " << min_distance << " m." << std::endl;
    } else if (min_distance < 3.0) {
        // ROS_INFO("二级预警！！！请注意减速！！！(%.2f, %.2f, %.2f), 距离: %.2f m.", nearest_point.x, nearest_point.y, nearest_point.z , min_distance);
        std::cout<<"二级预警！！！请注意减速！！！(" << nearest_point.x << ", " << nearest_point.y << ", " << nearest_point.z<< "), 距离: " << min_distance << " m." << std::endl;
    } else {
        // ROS_INFO("一级预警，请注意观察道路情况！！！(%.2f, %.2f, %.2f), 距离: %.2f m.", nearest_point.x, nearest_point.y, nearest_point.z, min_distance);
        std::cout<< "一级预警，请注意观察道路情况！！！(" << nearest_point.x << ", " << nearest_point.y << ", " << nearest_point.z<< "), 距离: " << min_distance << " m." << std::endl;
    }


    points.clear();
    for (const auto& p : cloud_filtered->points) {
        points.emplace_back(p.x, p.y, p.z, timestampe);
    }
    sensor_msgs::PointCloud2 cloud_filtered_msg;
    pcl::toROSMsg(*cloud_filtered, cloud_filtered_msg);
    cloud_filtered_msg.header = cloud_msg->header; 
    pub_filtered_.publish(cloud_filtered_msg);

    clusters = kdtree::cluster_points(points, epsilon, min_points);
    // std::cout << "DBSCAN found " << clusters.size() << " clusters." << std::endl;
    visualization_msgs::MarkerArray marker_bboxs;
    radar_obstacle_detector::ObjectList dbscan_bboxs;
    dbscan_bboxs.header = cloud_msg->header;
  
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
    tracker.obstacleTracking(prev_boxes_, curr_boxes_, 2.0, 0.5);
    visualization_msgs::Marker clear_marker;
    clear_marker.header = cloud_msg->header;
    clear_marker.ns = "bbox_";
    clear_marker.action = visualization_msgs::Marker::DELETEALL;
    marker_bboxs.markers.push_back(clear_marker);
    for (auto box : curr_boxes_) {
            // Check if the box dimensions and center are valid before proceeding
        float distance = std::sqrt(
            std::pow(box.position[0] , 2) +
            std::pow(box.position[1] , 2) +
            std::pow(box.position[2] , 2)
        );
        float color_factor = std::min(1.0f, distance / 5.0f);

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
        marker_bbox.color.r = std::max(0.5f, 1.0f - color_factor);
        marker_bbox.color.g = std::min(1.0f, color_factor);
        marker_bbox.color.b = 0.0;
        marker_bbox.scale.x = 0.05;
        marker_bbox.color.a = 1.0;
        marker_bbox.lifetime = ros::Duration();
        marker_bboxs.markers.push_back(marker_bbox);

        visualization_msgs::Marker velocity_marker;
        velocity_marker.header = cloud_msg->header;
        velocity_marker.ns = "velocity_marker";
        velocity_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
        velocity_marker.id = box.id + 1000;  // Ensure unique ID for velocity arrow

        std::stringstream ss;
        ss << "Speed: " << std::fixed << std::setprecision(2) << box.velocity[0] << " m/s";   
        velocity_marker.text = ss.str();

        velocity_marker.pose.position.x = box.position[0] + box.dimension[0] / 2;  
        velocity_marker.pose.position.y = box.position[1] + box.dimension[1] / 2;  
        velocity_marker.pose.position.z = box.position[2] + box.dimension[2] / 2;

        velocity_marker.pose.orientation.w = 1.0;

        velocity_marker.scale.z = 0.1; 
        velocity_marker.color.r = 1.0;
        velocity_marker.color.g = 1.0;
        velocity_marker.color.b = 0.0; 
        velocity_marker.color.a = 1.0;
        velocity_marker.lifetime = ros::Duration();
        marker_bboxs.markers.push_back(velocity_marker);
        // Add BoundingBox ID Text
        visualization_msgs::Marker id_marker;
        id_marker.header = cloud_msg->header;
        id_marker.ns = "id_marker";
        id_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
        id_marker.id = box.id + 2000;  // Ensure unique ID for the ID marker

        // Show the bounding box ID as text
        std::stringstream id_ss;
        id_ss << "ID: " << box.id;
        id_marker.text = id_ss.str();

        id_marker.pose.position.x = box.position[0] + box.dimension[0] / 2;  
        id_marker.pose.position.y = box.position[1] + box.dimension[1] / 2;  
        id_marker.pose.position.z = box.position[2] + box.dimension[2] / 2 + 0.2;  // Position it slightly above the box

        id_marker.pose.orientation.w = 1.0;

        id_marker.scale.z = 0.1;  // Text height
        id_marker.color.r = 1.0;  // Red color
        id_marker.color.g = 1.0;  // Green color
        id_marker.color.b = 0.0;  // Green color
        id_marker.color.a = 1.0;
        id_marker.lifetime = ros::Duration();
        marker_bboxs.markers.push_back(id_marker);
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


