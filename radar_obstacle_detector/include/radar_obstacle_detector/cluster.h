#pragma once
#include <pcl/point_cloud.h>
#include <pcl/common/common.h>
#include <pcl/common/pca.h>
#include <pcl/common/transforms.h>
#include "point.h"
#include <Eigen/Geometry> 
#include <iostream>
#include <tuple>
#include <vector>

namespace dbscan {

class Cluster {
public:
    struct BoundingBox {
        int id;
        Eigen::Vector3f position;
        Eigen::Vector3f dimension;
        Eigen::Quaternionf quaternion;
        double timestamp;
        double velocity[3]; // magnitude, azimuth, elevation
        BoundingBox() {};
        BoundingBox(int id, Eigen::Vector3f position, Eigen::Vector3f dimension, Eigen::Quaternionf quaternion, double timestamp)
            : id(id), position(position), dimension(dimension), quaternion(quaternion), timestamp(timestamp)
        {} 
    };

    Cluster(std::vector<Point> const& new_points);

    BoundingBox ConstructBoundingBox();

    std::tuple<double, double, double> Centroid();

    double IntraClusterDistance();

    int id() const;

    double magnitude() const;

    double azimuth() const;

    double elevation() const;

    double rcs() const;

    std::vector<Point> points;

    static int current_id;

private:
    int id_;
    double magnitude_;
    double azimuth_;
    double elevation_;
    double rcs_;
    double timestamp_;
};
}
