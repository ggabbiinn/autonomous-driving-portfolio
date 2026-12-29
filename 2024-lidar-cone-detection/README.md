# 2024 3D LiDAR-based Cone Detection

## Overview

2024 대학생 창작모빌리티 대회에서 3D LiDAR 센서의 Point Cloud 데이터를 활용한 라바콘 인지 프로젝트에 참여했습니다.

PCL(Point Cloud Library)을 활용하여 Point Cloud를 군집화하고, 객체의 중심 좌표와 공간적 위치 관계를 바탕으로 라바콘 후보를 분류하는 알고리즘 개발에 참여했습니다.

## Key Features

- 3D LiDAR Point Cloud 데이터 처리
- PCL 기반 Euclidean Clustering
- KdTree를 활용한 근접점 탐색
- 클러스터 중심 좌표 및 거리 계산
- 객체의 위치 관계를 활용한 좌우 기준 객체 탐색 및 그룹화

## My Contribution

- Euclidean Clustering 기반 Point Cloud 군집화 기능 일부 구현
- 클러스터별 중심 좌표 및 거리 계산
- 좌우 기준 객체 탐색 및 인접 클러스터 그룹화 로직 구현에 참여

※ 팀 프로젝트로 진행했으며, 전체 시스템 중 일부 인지 기능을 담당했습니다.

## Tech Stack

- C++
- ROS
- PCL
- 3D LiDAR

## Repository Structure

- `euclidean_clustering.cpp`: Point Cloud 군집화 및 클러스터 정보 처리
- `color_clustering.cpp`: 공간적 위치 관계를 활용한 클러스터 그룹화

## Project Experience

3D LiDAR 데이터를 활용한 객체 인지 및 Point Cloud 처리 과정을 경험했으며, 센서 데이터로부터 객체의 위치 정보를 추출하는 방법을 학습했습니다.
