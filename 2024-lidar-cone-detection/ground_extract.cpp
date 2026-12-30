//PCL
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>

#include "lidar/ground_plane_fitting.h"



GroundPlaneFit::GroundPlaneFit() {
    num_seg_ = 1; // Divide evenly the point cloud into a number of segments // TODO Write this implementation
    num_iter_ = 10; // Number of iterations
    num_lpr_ = 400; // number of points used to estimate the LPR 250

    th_seeds_ = 0.5; // Threshold for points to be considered initial seeds

    th_dist_ = 0.1; // Threshold distance from the plane


    sensor_height_ = 0.85; // LiDAR sensor height to ground
}

GroundPlaneFit::~GroundPlaneFit() {}

model_t GroundPlaneFit::estimatePlane(const pcl::PointCloud<pcl::PointXYZ>& seed_points) {
    Eigen::Matrix3f cov_matrix(3, 3);
    Eigen::Vector4f points_mean;
    model_t model;

    // Compute covariance matrix in single pass
    pcl::computeMeanAndCovarianceMatrix(seed_points, cov_matrix, points_mean);

    // Singular Value Decomposition: SVD
    Eigen::JacobiSVD<Eigen::MatrixXf> svd(cov_matrix, Eigen::DecompositionOptions::ComputeFullU);

    // Use the least singular vector as normal
    model.normal_n = (svd.matrixU().col(2));

    // Mean ground seeds value
    Eigen::Vector3f seeds_mean = points_mean.head<3>();

    // According to normal.T * [x,y,z] = -d
    model.d = -(model.normal_n.transpose() * seeds_mean)(0, 0);

    //std::cout << "Estimated model: Normal = [" << model.normal_n.transpose() << "], d = " << model.d << std::endl;
    return model;
}

void GroundPlaneFit::extractInitialSeeds(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_in,
        pcl::PointCloud<pcl::PointXYZ>::Ptr seed_points) {

    sensor_msgs::PointCloud2 cloud_sorted_msg;
    
    // Sort on z-axis values (sortOnHeight)
    std::vector<pcl::PointXYZ> cloud_sorted((*cloud_in).points.begin(), (*cloud_in).points.end());
    sort(cloud_sorted.begin(), cloud_sorted.end(), 
        [](pcl::PointXYZ p1, pcl::PointXYZ p2) {
            // Similar to defining a bool function
            return p1.z < p2.z;
        }
    );

    // std::cout << "Sorted cloud points:" << std::endl;
    // for (const auto& point : cloud_sorted) {
    //     std::cout << "x: " << point.x << ", y: " << point.y << ", z: " << point.z << std::endl;
    // }
    std::vector<pcl::PointXYZ>::iterator it = cloud_sorted.begin();
    
    for(size_t i = 0; i < cloud_sorted.size(); ++i) {
        // We define the outlier threshold -1.5 times the height of the LiDAR sensor
        if (cloud_sorted[i].z < -1.5 * sensor_height_) {
            it++;
        } else {
            // Points are in incremental order. Therefore, break loop if here
            break;
        }
    }
    // Remove the outlier points
    cloud_sorted.erase(cloud_sorted.begin(), it);

    // Find the Lowest Point Representive (LPR) of the sorted point cloud
    double LPR_height = 0.;
    for(int i = 0; i < num_lpr_; i ++) {
        LPR_height += cloud_sorted[i].z;
        // std::cout << "cloud_sorted" << LPR_height << cloud_sorted[i].z << std::endl;

    }
    LPR_height /= num_lpr_;
    //std::cout << "LPR_height: " << LPR_height << std::endl;
        // Iterate, filter for height less than LPR_height + th_seeds_
    (*seed_points).clear();
    for (size_t i = 0; i < cloud_sorted.size(); ++i) {
        if (cloud_sorted[i].z < LPR_height + th_seeds_) {
            (*seed_points).points.push_back(cloud_sorted[i]);
            // std::cout << "LPR" << LPR_height << cloud_sorted[i].z << std::endl;
        }
        else {
            // std::cout << "No_seed"  << cloud_sorted[i].z << std::endl;
        }
    }
    //std::cout << "Extracted seed points: " << seed_points->size() << std::endl;
    // std::cout << "Filtered :" << seed_points->width * seed_points->height  << std::endl;
    
}

void GroundPlaneFit::mainLoop(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_in, 
	    pcl::PointCloud<pcl::PointXYZ>::Ptr notground_points,
        pcl::PointCloud<pcl::PointXYZ>::Ptr ground_points) {
    sensor_msgs::PointCloud2 outseed;
    pcl::PointCloud<pcl::PointXYZ>::Ptr seed_points(new pcl::PointCloud<pcl::PointXYZ>());
    /// 1. Extract initial ground seeds
    
    extractInitialSeeds(cloud_in, seed_points);

    
    /// 2. Ground plane fit mainloop
    // The points belonging to the ground surface are used as seeds
    // for the refined estimation of a new plane model and the process 
    // repeats for num_iter_ number of times
    for (int i = 0; i < num_iter_; ++i) {
        /// 3. Estimate the plane model
        model_t model = estimatePlane(*seed_points);

        ground_points->clear();
        notground_points->clear();

        // Pointcloud to matrix
        Eigen::MatrixXf points_matrix(cloud_in->points.size(), 3);
        size_t j = 0u;
        for (auto p : (*cloud_in).points) {
            points_matrix.row(j++) << p.x, p.y, p.z;
        }

        // Ground plane model
        Eigen::VectorXf result = points_matrix * model.normal_n;
        // Threshold filter: N^T xi + d = dist < th_dist ==> N^T xi < th_dist - d
        double th_dist_d_ = th_dist_ - model.d;

        /// 4. Identify which of the points belong to the ground and non ground
        for (int k = 0; k < result.rows(); ++k) {
            if (result[k] < th_dist_d_) {
                // TODO think about a more optimized code for this part
                pcl::PointXYZ point;
                point.x = cloud_in->points[k].x;
                point.y = cloud_in->points[k].y;
                point.z = cloud_in->points[k].z;
                ground_points->points.push_back(point);
                // std::cout << "seed"  << point.z << std::endl;
                // std::cout << "seed result"  << result[k] << th_dist_d_ << std::endl;

            }
            else {
                pcl::PointXYZ point;
                point.x = cloud_in->points[k].x;
                point.y = cloud_in->points[k].y;
                point.z = cloud_in->points[k].z;
                notground_points->points.push_back(point);
                //std::cout << "NOTseed"  << point.z << std::endl;
                //std::cout << "NOTseed result"  << result[k] << th_dist_d_ << std::endl;

            }
        }
        //std::cout << "Ground points: " << ground_points->size() << ", Not ground points: " << notground_points->size() << std::endl;
    }
}
