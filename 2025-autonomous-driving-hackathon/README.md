# 2025 Autonomous Driving Hackathon

## Overview
Raspberry Pi가 탑재된 Xycar를 활용하여 자율주행 기능을 구현하고 실제 차량에 적용한 프로젝트입니다. 제공된 미션별 예제 코드를 수정하며 차선 인식 및 주행 기능을 개발하고, 실제 주행 환경에서 테스트를 진행했습니다.

## Activities
- Raspberry Pi 기반 Xycar 자율주행 시스템 개발
- OpenCV를 활용한 차선 인식 및 영상 처리
- BEV 변환, Canny Edge Detection, Hough Transform을 활용한 차선 검출
- PID 제어를 통한 조향 제어
- 신호 인식 및 주행 기능 구현
- 실제 차량 주행을 통한 코드 테스트 및 디버깅

## Challenges
실제 주행 환경에서 조명 변화가 심해지면서 차선 인식 오류가 반복적으로 발생했습니다. 특히 주행 위치가 바뀔 때마다 영상의 밝기와 차선 검출 결과가 달라져 안정적인 차선 추종에 어려움이 있었습니다.

팀원들과 함께 차선 인식 로직과 영상 처리 파라미터를 수정하며 문제를 해결하고자 했지만, 환경 변화에 충분히 대응하지 못해 최종적으로 안정적인 주행을 완성하지 못했습니다.

## Technologies
- Python
- ROS
- Raspberry Pi
- OpenCV
- Xycar
- PID Control

## What I Learned
- 실제 주행 환경에서 영상 기반 차선 인식의 한계 경험
- 조명 변화가 영상 처리 및 차선 검출 성능에 미치는 영향 이해
- 환경 변화에 강건한 인식 알고리즘의 필요성 학습
- 반복적인 실험과 디버깅을 통한 문제 분석 경험

## Project Type
Team Project / Autonomous Driving Hackathon
