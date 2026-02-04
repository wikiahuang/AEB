#include "radar_obstacle_detector/radar_pointcloud_subscriber.h"
#include <pcl/segmentation/sac_segmentation.h>      // SACSegmentation
#include <pcl/filters/extract_indices.h>            // ExtractIndices
#include <pcl/filters/voxel_grid.h>    
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include "CSF.h"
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
    // private_nh.param("radar_points_topic", radar_points_topic, std::string("/radar_points_topic"));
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
    std::cout << "Subscribed to radar1 points topic: " << radar_points_topic << std::endl;   
    // Dynamic reconfigure
    server = std::make_shared<dynamic_reconfigure::Server<Config>>(private_nh);
    dynamic_reconfigure::Server<Config>::CallbackType f;
    f = boost::bind(&RadarPointCloudSubscriber::radarPointCloudCallback, this, _1, _2);
    server->setCallback(f);
}

RadarPointCloudSubscriber::~RadarPointCloudSubscriber() {

}

void RadarPointCloudSubscriber::radarPointCloudCallback(const radar_obstacle_detector::paramsConfig &config, uint32_t level) {
    epsilon = config.cluster_eps;
    min_points = config.cluster_min_pts;
    meanK = config.sor_mean_k;
    warning_distance = config.warning_dist;
    danger_distance = config.danger_dist;
    displacement_threshold = config.tracker_disp_thresh;
    track_iou_threshold = config.tracker_disp_thresh;
    text_size = config.text_size;

}

void remove_plane(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,Eigen::Vector3f axis, float eps_deg, float dist_thr)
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

void removeGroundCSF(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
    if (cloud->empty()) return;
    double curr_time = ros::Time::now().toSec();
    std::vector<csf::Point> csf_points;
    csf_points.reserve(cloud->size());
    
    for (const auto& p : cloud->points) {
        csf::Point csf_p;
        csf_p.x = p.x;
        csf_p.y = p.y;
        csf_p.z = p.z;
        csf_points.push_back(csf_p);
    }
    CSF csf;
    std::cout << "time of converting to CSF points: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    csf.setPointCloud(csf_points);

    csf.params.bSloopSmooth = true;
    csf.params.cloth_resolution = 1;
    csf.params.rigidness = 3;
    csf.params.class_threshold = 0.5;
    csf.params.time_step = 0.65;
    csf.params.interations = 11;
    
    std::vector<int> groundIndexes;
    std::vector<int> offGroundIndexes;
    csf.do_filtering(groundIndexes, offGroundIndexes, false);
    std::cout << "time of CSF filtering: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    filtered->reserve(offGroundIndexes.size());
    
    for (int idx : offGroundIndexes) {
        filtered->points.push_back(cloud->points[idx]);
    }
    filtered->width = filtered->points.size();
    filtered->height = 1;
    filtered->is_dense = true;
    
    cloud = filtered;
}

void RadarPointCloudSubscriber::radarPointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
{
    // danger_distance = 1.5;
    // warning_distance = 3.0;
    // epsilon = 0.5;
    // min_points = 30;
    // displacement_threshold = 2.0;
    // track_iou_threshold = 0.5;
    // meanK = 50;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*cloud_msg, *cloud);
    std::cout << "Received point cloud with " << cloud->points.size() << " points." << std::endl;   
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
    cloud_filtered->reserve(cloud->points.size());
    double timestampe = cloud_msg->header.stamp.toSec();
    double curr_time = ros::Time::now().toSec();
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.1f, 0.1f, 0.1f);
    voxel.filter(*cloud);
    std::cout << "time of voxel grid filtering: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    removeGroundCSF(cloud);
    std::cout << "time of CSF ground removal: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    for (const auto& point : cloud->points) {
        if (point.z < -1.1) {
            continue;
        }
        if (std::isnan(point.x) || std::isnan(point.y) || std::isnan(point.z)) {
            continue;
        }
        // pcl::PointXYZ filtered_point;
        // filtered_point.x = point.x;
        // filtered_point.y = point.y;
        // filtered_point.z = point.z;
        // cloud_filtered->points.push_back(filtered_point);
        cloud_filtered->points.emplace_back(point.x, point.y, point.z);
    }
   
    float min_distance = std::numeric_limits<float>::max(); 
    pcl::PointXYZ nearest_point; 
    for (const auto& point : cloud_filtered->points) {
        float distance = std::sqrt(std::pow(point.x, 2) + std::pow(point.y, 2) + std::pow(point.z, 2));

        if (distance < min_distance) {
            min_distance = distance;
            nearest_point = point;
        }
    }
    std::cout << "time of finding nearest point: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    // Output the minimum distance and the corresponding warning
    if (min_distance < danger_distance) {
        std::cout<<"三级预警！！！！紧急刹车！！！(" << nearest_point.x << ", " << nearest_point.y << ", " << nearest_point.z<< "), 距离: " << min_distance << " m." << std::endl;
    } else if (min_distance < warning_distance) {
        std::cout<<"二级预警！！！请注意减速！！！(" << nearest_point.x << ", " << nearest_point.y << ", " << nearest_point.z<< "), 距离: " << min_distance << " m." << std::endl;
    } else {
        std::cout<< "一级预警，请注意观察道路情况！！！(" << nearest_point.x << ", " << nearest_point.y << ", " << nearest_point.z<< "), 距离: " << min_distance << " m." << std::endl;
    }

    std::cout << "time of warning check: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud_filtered);
    sor.setMeanK(meanK);
    sor.setStddevMulThresh(1);
    sor.filter(*cloud_filtered);
    std::cout << "time of SOR filtering: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
 
    points.clear();
    for (const auto& p : cloud_filtered->points) {
        points.emplace_back(p.x, p.y, p.z, timestampe);
    }
    sensor_msgs::PointCloud2 cloud_filtered_msg;
    pcl::toROSMsg(*cloud_filtered, cloud_filtered_msg);
    cloud_filtered_msg.header = cloud_msg->header; 
    pub_filtered_.publish(cloud_filtered_msg);
    std::cout << "time of converting to custom points: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    clusters = kdtree::cluster_points(points, epsilon, min_points);
    std::cout << "time of clustering: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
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
    std::cout << "time of processing clusters: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    sensor_msgs::PointCloud2::Ptr obstacle_cloud(new sensor_msgs::PointCloud2);
    pcl::toROSMsg(*(cluster_pub), *obstacle_cloud);
    obstacle_cloud->header = cloud_msg->header;
    cluster_pub_.publish(obstacle_cloud);
    tracker.obstacleTracking(prev_boxes_, curr_boxes_, displacement_threshold, track_iou_threshold);
    visualization_msgs::Marker clear_marker;
    clear_marker.header = cloud_msg->header;
    clear_marker.ns = "bbox_";
    clear_marker.action = visualization_msgs::Marker::DELETEALL;
    marker_bboxs.markers.push_back(clear_marker);
    for (auto box : curr_boxes_) {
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

        velocity_marker.scale.z = text_size; 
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

        id_marker.scale.z = text_size;
        id_marker.color.r = 1.0;  // Red color
        id_marker.color.g = 1.0;  // Green color
        id_marker.color.b = 0.0;  // Green color
        id_marker.color.a = 1.0;
        id_marker.lifetime = ros::Duration();
        marker_bboxs.markers.push_back(id_marker);
    }
    std::cout << "time of publishing markers: " << ros::Time::now().toSec() - curr_time << " seconds." << std::endl;
    object_pub_.publish(dbscan_bboxs);
    cluster_view_.publish(marker_bboxs);
    prev_boxes_.swap(curr_boxes_);
    curr_boxes_.clear();
}


