#include "lidar/color_clustering.h"
#include <visualization_msgs/MarkerArray.h>
#include <ros/ros.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/Point32.h>
#include <algorithm>
// #include <rviz_visual_tools/rviz_visual_tools.h>

// 생성자
ColorCluster::ColorCluster(){
}

// 색상 기준 클러스터링 수행
void ColorCluster::color_clustering(std::vector<std::vector<double>>& cluster_mat,
                                    int& blue_id,
                                    int& yellow_id, std::vector<std::vector<double>>& color_mat) {
    double blue_x = std::numeric_limits<double>::infinity();
    double yellow_x = std::numeric_limits<double>::infinity();
    bool both_detected = false;

    base_cluster(cluster_mat, blue_id, yellow_id);

    std::cout << "base id : " << blue_id << ":" << yellow_id << std::endl;
    // base 클러스터에 대한 x 값을 각각 추출
    for (const auto& row : cluster_mat){
        if (row[0] == blue_id){
            blue_x = row[1];
        }
        if (row[0] == yellow_id){
            yellow_x = row[1];
        }
    }
    // x 값의 크기를 비교하여 x 값이 더 작은 base 부터 그룹화 진행
    if (blue_id >= 0 && yellow_id >= 0){
        both_detected = true;
        if (blue_x < yellow_x){
            colorGrouping(cluster_mat, blue_id, color_mat, both_detected);
            colorGrouping(cluster_mat, yellow_id, color_mat, both_detected);
        }else{
            colorGrouping(cluster_mat, yellow_id, color_mat, both_detected);
            colorGrouping(cluster_mat, blue_id, color_mat, both_detected);
        }
    }else if (yellow_id >= 0 && blue_id < 0){ // 노란색 base만 있는 경우
        colorGrouping(cluster_mat, yellow_id, color_mat, both_detected);
    }else if (blue_id >= 0 && yellow_id < 0){ // 파란색 base만 있는 경우
        colorGrouping(cluster_mat, blue_id, color_mat, both_detected);
    }
}

double ColorCluster::calculateDistance(const std::vector<double> start_node, const std::vector<double> last_node) {
    double s_x = start_node[1];
    double s_y = start_node[2];
    double s_z = start_node[3];

    double l_x = last_node[1];
    double l_y = last_node[2];
    double l_z = last_node[3];

    double dx = s_x - l_x;
    double dy = s_y - l_y;
    double dz = s_z - l_z;

    // 중심점의 좌표(x, y, z)를 사용해 거리 d 계산 (유클리드 거리)
    double d = sqrt(dx * dx + dy * dy + dz * dz);
    return d;
}

void ColorCluster::base_cluster(std::vector<std::vector<double>>& cluster_mat,
                                int& blue_id,
                                int& yellow_id){
    /*
    Base 색상을 결정
    Args:
        cluster_mat (vector): cluster_vec 들이 담긴 2차원 vector
        blue_id (int): 파란색 base 객체의 id (기본값: -1 / 지정된 후: 1)
        yellow_id (int): 노란색 base 객체의 id (기본값: -1 / 지정된 후: 2)
    */

    double base_range = 4.0; // base 범위

    // cluster_mat 요소 출력
    std::cout << "cluster mat : "<< std::endl;
    for (auto& row : cluster_mat) {
        for (const auto& elem : row) {
            std::cout << elem << " ";
        }
        std::cout << std::endl;
    }
    std::cout << "====================="<< std::endl;

    double l_min = std::numeric_limits<double>::infinity();
    // 왼쪽
    // 4미터 이내에 있는 클러스터 중 y(horizontal)값이 양수이고, x(vertical)값이 가장 작은 객체 id 저장
    for (auto& cluster_vec : cluster_mat){
        if (cluster_vec[4] < base_range){ // base 반경 이내
            if (cluster_vec[2] > 0.0){ // y가 양수인 경우 = 왼쪽인 경우
                if (cluster_vec[1] < l_min){ // x값 비교
                    l_min = cluster_vec[1]; // 최솟값 업데이트
                    blue_id = cluster_vec[0]; // 객체의 id를 blue_id로 할당
                    cluster_vec[5] = 1; // 색상 1(blue)로 지정
                }
            }
        }else if(cluster_vec[4] > base_range){ // base 반경 밖에 있는 객체는 처리 x
            break;
        }
    }

    // 오른쪽
    // 왼쪽과 방향만 다르고 동일
    double r_min = std::numeric_limits<double>::infinity();
    for (auto& cluster_vec : cluster_mat){
        if (cluster_vec[4] < base_range){
            if (cluster_vec[2] < 0.0){
                if (cluster_vec[1] < r_min){
                    r_min = cluster_vec[1];
                    yellow_id = cluster_vec[0];
                    cluster_vec[5] = 2; // 색상 2(yellow)로 지정
                }
            }
        }else if(cluster_vec[4] > base_range){
            break;
        }
    }

    // 한쪽 base만 인식된 경우 인식 안된 base의 탐지 범위를 1증가 시켜 base 지정
    if (blue_id < 0 && yellow_id >= 0){ // 오른쪽 base만 인식된 경우
        for (auto& cluster_vec : cluster_mat){
            if (cluster_vec[4] < base_range + 1.0){ // 베이스 범위 1증가
                if (cluster_vec[2] > 0.0){
                    if (cluster_vec[1] < l_min){
                        l_min = cluster_vec[1];
                        blue_id = cluster_vec[0];
                        cluster_vec[5] = 1;
                    }
                }
            }else if(cluster_vec[4] > base_range + 1.0){
                break;
            }
        }
    }

    if (blue_id >= 0 && yellow_id < 0){ // 왼쪽 base만 인식된 경우
        for (auto& cluster_vec : cluster_mat){
            if (cluster_vec[4] < base_range + 1.0){
                if (cluster_vec[2] < 0.0){
                    if (cluster_vec[1] < r_min){
                        r_min = cluster_vec[1];
                        yellow_id = cluster_vec[0];
                        cluster_vec[5] = 2;
                    }
                }
            }else if(cluster_vec[4] > base_range + 1.0){
                break;
            }
        }
    }
}

void ColorCluster::colorGrouping(std::vector<std::vector<double>>& cluster_mat,
                                 int& color_id,
                                 std::vector<std::vector<double>>& color_mat,
                                 const bool both_detected){
    ros::NodeHandle nh("lidar_main");
    int depth = 20;
    double range;
    nh.getParam("grouping_range", range);
    std::cout << "grouping range :  " << range << std::endl;

    bool base_check = false;
    std::vector<double> start_node;
    for (const auto& row : cluster_mat){
        if (row[0] == color_id){
            start_node = row;
            color_mat.push_back(row);
            base_check = true;
        }
    }

    if (base_check == true){
        for (int i = 0; i < depth; ++i){
            bool check = false;
            // 현재 노드 선언
            std::vector<double> last_node;
            cluster_mat.erase(std::remove_if(cluster_mat.begin(), cluster_mat.end(),
                                [start_node](const std::vector<double>& row) {
                                    return !row.empty() && row[0] == int(start_node[0]);
                                }),
                                cluster_mat.end());

            for (auto& cluster : cluster_mat){
                last_node = cluster;

                double distance = 0.0;
                distance = calculateDistance(start_node, last_node);
                if ((distance/2) < range){
                    if(distance > 0.3){
                        std::cout << "----------------------" << std::endl;
                        std::cout << "color: "<< start_node[5]<<"   x: "<<cluster[1] << "  y: "<< cluster[2] << std::endl;
                        std::cout << "======================" << std::endl;
                        check = true;
                        cluster[5] = start_node[5];
                        color_mat.push_back(cluster);
                        start_node = cluster;
                        break;
                    }
                }
            }
            if (check == false){
                break;
            }
        }

        // 같은 그룹 클러스터의 y값 비교
        if (both_detected == false){
            // 그룹 내의 클러스터가 2개 이상일 때만 처리 (1개일 때 제외)
            if (color_mat.size() > 1){
                std::cout << "y 비교" << std::endl;
                // color_mat[1][2] - color_mat[0][2] : base+1 의 y값 - base의 y값
                if (color_mat[0][1] > 1.5){
                    if (color_mat[1][2] - color_mat[0][2] > 0){
                        for (auto& color_vector : color_mat){
                            color_vector[5] = 2;
                        }
                    }else if (color_mat[1][2] - color_mat[0][2] < 0){
                        for (auto& color_vector : color_mat){
                            color_vector[5] = 1;
                        }
                    }
                }
            }
        }
    }
}
