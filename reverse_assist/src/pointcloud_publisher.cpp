#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <rs_driver/msg/point_cloud_msg.hpp>
#include <rs_driver/api/lidar_driver.hpp>
#include <thread>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

typedef PointXYZI PointT;
typedef PointCloudT<PointT> PointCloudMsg;
using namespace robosense::lidar;

SyncQueue<std::shared_ptr<PointCloudMsg>> free_cloud_queue;
SyncQueue<std::shared_ptr<PointCloudMsg>> stuffed_cloud_queue;
bool to_exit_process = false;

std::shared_ptr<PointCloudMsg> driverGetPointCloudFromCallerCallback(void)
{
  std::shared_ptr<PointCloudMsg> msg = free_cloud_queue.pop();
  if (msg.get() != NULL)
  {
    return msg;
  }

  return std::make_shared<PointCloudMsg>();
}

void exceptionCallback(const Error& code)
{
  std::cout << code.toString() << std::endl;
}

void driverReturnPointCloudToCallerCallback(std::shared_ptr<PointCloudMsg> msg)
{
  stuffed_cloud_queue.push(msg);
}

void processCloud(ros::Publisher pub)
{
    while (!to_exit_process)
    {
        std::shared_ptr<PointCloudMsg> msg = stuffed_cloud_queue.popWait();
        if (!msg) continue;

        sensor_msgs::PointCloud2 ros_pc;

        pcl::PointCloud<pcl::PointXYZI> pcl_cloud;
        pcl_cloud.reserve(msg->points.size());

        for (auto& p : msg->points)
        {
            pcl::PointXYZI pt;
            pt.x = p.x;
            pt.y = p.y;
            pt.z = p.z;
            pt.intensity = p.intensity;
            pcl_cloud.points.push_back(pt);
        }
        std::cout << "Publishing point cloud with " << pcl_cloud.points.size() << " points." << std::endl;
        pcl_cloud.width = pcl_cloud.points.size();
        pcl_cloud.height = 1;

        pcl::toROSMsg(pcl_cloud, ros_pc);
        ros_pc.header.frame_id = "lidar";
        ros_pc.header.stamp = ros::Time::now();

        pub.publish(ros_pc);

        free_cloud_queue.push(msg);
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pointcloud_publisher");
    ros::NodeHandle nh;

    ros::Publisher pub = nh.advertise<sensor_msgs::PointCloud2>("/radar_points_topic", 10);
    
    RSInputParam input_param;
    input_param.host_address = "192.168.1.10";
    input_param.group_address = "224.0.0.205";
    RSDriverParam param;
    param.input_param = input_param;
    param.input_type = InputType::ONLINE_LIDAR;
    param.input_param.msop_port = 6699;
    param.input_param.difop_port = 7788;
    param.lidar_type = LidarType::RSE1;
    param.print();

    LidarDriver<PointCloudMsg> driver;
    driver.regPointCloudCallback(driverGetPointCloudFromCallerCallback,
                                 driverReturnPointCloudToCallerCallback);

    driver.regExceptionCallback(exceptionCallback);

    if (!driver.init(param))
    {
        std::cout << "Driver init failed" << std::endl;
        return -1;
    }

    std::thread cloud_thread = std::thread(processCloud, pub);
    cloud_thread.detach();
    driver.start();


    ros::spin();
    return 0;
}
