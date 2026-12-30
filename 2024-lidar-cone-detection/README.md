# 2024 3D LiDAR-based Cone Detection

## Project Overview
<img width="1722" height="966" alt="image" src="https://github.com/user-attachments/assets/c272f6bf-7bc3-43f5-b1c8-51b4332e75b2" />
2024 대학생 창작모빌리티 대회에서 3D LiDAR 센서의 Point Cloud 데이터를 활용한 라바콘 인지 프로젝트에 참여했습니다.

PCL(Point Cloud Library)을 활용하여 Point Cloud를 군집화하고, 객체의 중심 좌표와 공간적 위치 관계를 바탕으로 라바콘 후보를 분류하는 알고리즘 개발에 참여했습니다.

## Processing Pipeline

### 1. Point Cloud Clustering
- 3D LiDAR로 수집한 Point Cloud 데이터를 기반으로 주변 객체의 포인트들을 군집화
- PCL(Point Cloud Library)의 Euclidean Cluster Extraction을 활용하여 공간적으로 가까운 포인트들을 하나의 군집으로 분리
- 각 군집의 중심점(Centroid)과 거리 정보를 계산하여 군집의 특성을 파악

### 2. Cone Candidate Grouping
- 추출된 군집들의 위치 정보를 활용하여 라바콘 후보를 구분
- 좌우 방향과 군집 간 거리를 기준으로 관련 군집들을 그룹화
- 군집의 위치 및 거리 정보를 바탕으로 라바콘 후보의 ID를 부여

## Challenges
<img width="1912" height="961" alt="image" src="https://github.com/user-attachments/assets/805eee1c-0399-46e6-bdd7-eaaf28ca3d1d" />
3D LiDAR로 수집한 Point Cloud 데이터에는 라바콘뿐만 아니라 바닥과 주변 환경의 포인트도 포함되어 있어, 라바콘과 관련 없는 포인트들이 불필요한 클러스터로 생성되는 문제가 있었습니다. 이를 개선하기 위해 지면 제거와 Point Cloud 군집화 과정을 적용했습니다.

먼저 LPR(Lowest Point Representative) 기반 초기 지면 후보 추출과 SVD 기반 평면 추정을 통해 지면 평면을 계산하고, 평면과 각 포인트 사이의 거리 조건을 이용해 지면과 비지면 포인트를 분리했습니다.

이후 KdTree 기반 근접 탐색과 Euclidean Clustering 알고리즘을 적용하여 비지면 포인트를 군집화하고, 클러스터의 최소·최대 포인트 수를 기준으로 객체 후보를 추출했습니다. 또한 Centroid 계산을 통해 각 클러스터의 중심 좌표와 LiDAR 원점으로부터의 거리를 구하고, 거리 조건을 적용해 라바콘 후보를 구분하는 작업에 참여했습니다.

## Technologies
- C++
- ROS
- PCL (Point Cloud Library)
- 3D LiDAR
- Euclidean Clustering

## My Contribution
- 3D LiDAR 기반 라바콘 인지 파트 일부 참여
- PCL을 활용한 Euclidean Clustering 코드 작업
- 군집의 중심점 및 거리 정보 계산
- 군집 간 위치 관계를 활용한 라바콘 후보 그룹화 작업
