#include "lidar/euclidean_clustering.h"
#include <visualization_msgs/MarkerArray.h>
#include <ros/ros.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/Point32.h>
// #include <rviz_visual_tools/rviz_visual_tools.h>

// 생성자
EuclideanCluster::EuclideanCluster(){ 
    tree = pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>);
}

// 유클리드 클러스터링 수행
void EuclideanCluster::euclidean_clustering(pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud,
                                            std::vector<pcl::PointIndices>& cluster_indices,
                                            std::vector<std::vector<double>>& cluster_mat) {
    tree->setInputCloud(input_cloud);  // KdTree 생성
    ec.setInputCloud(input_cloud);
    ec.setClusterTolerance(0.7);  // 25cm
    ec.setMinClusterSize(5);     // 최소 포인트 수 
    ec.setMaxClusterSize(200);   // 최대 포인트 수
    ec.setSearchMethod(tree);      // 위에서 정의한 탐색 방법 지정 
    ec.extract(cluster_indices);   // 군집화 적용
    // std::cout << "cluster_indices :" << cluster_indices << std::endl;
    // 클러스터링된 포인트를 흰색으로 표시


        /* 클러스터링 된 객체를 순회하며 객체 정보를 cluster_vec 변수에
        vector 타입으로 할당 후 cluster_vec를 객체의 x값을 기준으로 정렬하여
        cluster_mat에 append(push_back) */
    for (const auto& indices : cluster_indices) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointXYZ centre;
        std::vector<double> cluster_vec(6); // 크기가 6인 cluster_vec 생성

        for (const auto& idx : indices.indices) {
            cluster->points.push_back(input_cloud->points[idx]);
        }
        pcl::computeCentroid(*cluster, centre); // 각 객체의 중심 좌표 계산
        double x = centre.x; // x 좌표값
        double y = centre.y; // y 좌표값
        double z = centre.z; // z 좌표값
        double d = sqrt(x * x + y * y + z * z); // 중심까지의 거리

        // clusger_vec 의 각 인덱스에 순차적으로 값 할당(1: x값, 2: y값, 3: z값, 4: d값)
        cluster_vec[1] = x;
        cluster_vec[2] = y;
        cluster_vec[3] = z;
        cluster_vec[4] = d;

        // 거리가 1미터 이상일 경우에만 추가 (반경 1미터 이내 클러스터 제거)
        if (d > 1){
            cluster_mat.push_back(cluster_vec);
        }

    }
    std::sort(cluster_mat.begin(), cluster_mat.end(), [](const std::vector<double>& a, const std::vector<double>& b) {
        return a[4] < b[4];  // 인덱스 4의 값(d 좌표) 기준으로 오름차순 정렬
    });
    // 정렬된 순서대로 id(인덱스)값 부여
    int id = 0;
    for (auto& row : cluster_mat) {
        row[0] = id;
        id++;
    }
}
