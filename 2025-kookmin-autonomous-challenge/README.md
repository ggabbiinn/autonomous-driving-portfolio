# 2025 Kookmin University Autonomous Driving Challenge

<img width="1267" height="713" alt="image" src="https://github.com/user-attachments/assets/331f720a-db1f-4f62-822e-650a630143e4" />
결과물 영상 첨부
https://youtu.be/jk40zuZ4OJU

## 1. Project Overview

ROS 및 시뮬레이션 환경에서 카메라와 LiDAR 데이터를 활용해 자율주행 기능을 구현한 팀 프로젝트입니다.

차선 인식, 신호등 인식, 장애물 감지 및 회피 등의 기능을 개발하고 시뮬레이션 환경에서 주행 성능을 테스트했습니다.

## 2. Main Features

- **Lane Detection**: OpenCV 기반 차선 인식 및 주행 경로 추정
- **Traffic Light Detection**: HSV 색상 기반 신호등 인식
- **Obstacle Detection**: LiDAR 데이터를 활용한 장애물 감지
- **Obstacle Avoidance**: 장애물 상황에 따른 주행 모드 전환
- **S-Curve Driving**: 차선 인식 결과를 활용한 곡선 주행

## 3. Technologies

- Python
- ROS
- OpenCV
- NumPy
- LiDAR
- PID Control

## 4. My Contribution

팀원들과 기능을 나누어 개발을 진행했으며, 차선 인식, 신호등 인식, 장애물 회피 등 주요 자율주행 기능의 구현과 테스트에 함께 참여했습니다.

## 5. Challenges

장애물 회피와 S자 라바콘 주행 과정에서 주행 경로를 안정적으로 추종하는 데 어려움이 있었습니다.

장애물의 위치와 라바콘 배치에 따라 조향 방향과 주행 경로를 적절하게 판단해야 했으며, 원하는 경로를 따라 안정적으로 주행할 수 있도록 팀원들과 함께 코드를 수정하고 시뮬레이션을 반복했습니다.
