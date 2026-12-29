#!/usr/bin/env python
# -*- coding: utf-8 -*-

# ==================================================================================
# 필요 라이브러리 임포트
# ==================================================================================
import numpy as np
import cv2, rospy, time
from sensor_msgs.msg import Image, LaserScan
from xycar_msgs.msg import XycarMotor
from cv_bridge import CvBridge
import matplotlib.pyplot as plt

# ==================================================================================
# global 변수 선언
# ==================================================================================
image = np.empty(shape=[0])      # 카메라 이미지 저장용
ranges = None                    # 라이다 거리값 저장용
motor = None                     # 모터 퍼블리셔
motor_msg = XycarMotor()         # 모터 메시지 객체
Fix_Speed = 75                   # 기본 속도 설정
bridge = CvBridge()              # ROS 이미지 → OpenCV 이미지 변환용
LABACON_AREA_THRESHOLD = 40      # 라바콘 최소 면적 기준
prev_desired_center = None       # 이전 차선 중심
time_count = 0                   # 프레임 카운트
check_signal = False             # 신호등 초록불 감지 여부
check_count = 0                  # 장애물 회피 확인용
# ==================================================================================
# Bird's-eye View 변환을 위한 좌표 설정
# ==================================================================================
src_pts = np.float32([[0, 480], [640, 480], [0, 280], [640, 280]])
dst_width, dst_height = 480, 640
dst_pts = np.float32([[0, dst_height], [dst_width, dst_height], [0, 0], [dst_width, 0]])
M = cv2.getPerspectiveTransform(src_pts, dst_pts)

# ==================================================================================
# 라이다 시각화용 Matplotlib 창 세팅
# ==================================================================================
#plt.ion()
fig, ax = plt.subplots(figsize=(6, 6))
ax.set_xlim(-10, 10)    # x축: -10m ~ +10m
ax.set_ylim(1, 10)      # y축: 0m ~ 10m (전방)
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_title("LiDAR 360° Visualization")
ax.set_aspect('equal')
lidar_points, = ax.plot([], [], 'bo')  # 파란 점(blue circle)으로 LiDAR 포인트 표시

# ==================================================================================
# 신호등 초록불 검출 함수
# ==================================================================================
def signal_check(image):
    global check_signal
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    lower = np.array([40, 100, 100])
    upper = np.array([80, 255, 255])
    mask = cv2.inRange(hsv, lower, upper)
    if cv2.countNonZero(mask) > 500:
        check_signal = True

# ==================================================================================
# 카메라 콜백
# ==================================================================================
def usbcam_callback(data):
    global image
    image = bridge.imgmsg_to_cv2(data, "bgr8")

# ==================================================================================
# 라이다 센서 콜백
# ==================================================================================
def lidar_callback(data):
    global ranges
    ranges = np.array(data.ranges[0:360])

# ==================================================================================
# 모터 제어 함수
# ==================================================================================
def drive(angle, speed):
    motor_msg.angle = float(angle)
    motor_msg.speed = float(speed)
    motor.publish(motor_msg)

# ==================================================================================
# 원근 왜곡을 보정하여 상단에서 내려다본 Bird's-eye-view 시점으로 변환
# ==================================================================================
def topview(img):
    return cv2.warpPerspective(img, M, (dst_width, dst_height))

# ==================================================================================
# 흰색 차선 마스크 추출 함수
# => 이미지에서 HSV 색공간 기준 흰색 영역을 이진 마스크로 추출
# ==================================================================================
def extract_white(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    lower_white = np.array([0, 0, 200])
    upper_white = np.array([0, 0, 255])
    return cv2.inRange(hsv, lower_white, upper_white)

# ==================================================================================
# 노란색 차선 마스크 추출 함수
# => 이미지에서 HSV 기준 노란색 영역을 추출 (도로 차선 색상에 해당)
# ==================================================================================
def extract_yellow(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    lower_yellow = np.array([30, 255, 255])
    upper_yellow = np.array([30, 255, 255])
    return cv2.inRange(hsv, lower_yellow, upper_yellow)

# ==================================================================================
# houghline을 이용한 차선 추출 함수
# ==================================================================================
def extract_lane_lines(img):
    if img is None or img.size == 0:
        return img, None
    gray = img if len(img.shape) == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) #그레이 스케일로 변환
    blur = cv2.GaussianBlur(gray, (5, 5), 0) # 가우시안 블러로 노이즈 제거
    edges = cv2.Canny(blur, 30, 100) # 케니엣지 검출
    lines = cv2.HoughLinesP(edges, 1, np.pi / 180, threshold=5, minLineLength=30, maxLineGap=50) # 차선 검출
    
    vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if lines is not None:
        for line in lines:
            x1, y1, x2, y2 = line[0]
            cv2.line(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
    return vis, lines

    return img, lines

# ==================================================================================
# 차선 중심 검출 함수
# => 검출된 선분의 중심 x좌표를 리스트로 반환
#    -> 각 선분 (x1, y1)-(x2, y2) -> 중심 x좌표 = (x1 + x2) / 2
# ==================================================================================
def get_center_list(lines):
    centers = []
    if lines is None:
        return centers
    for line in lines:
        if line.shape == (4,):
            x1, y1, x2, y2 = line
        else:
            x1, y1, x2, y2 = line[0]
        centers.append((x1 + x2) / 2.0)
    return centers

# ==================================================================================
# pid 제어 클래스
# - Kp: 비례 계수 (오차에 직접 반응)
# - Ki: 적분 계수 (지속되는 오차 누적에 반응)
# - Kd: 미분 계수 (오차 변화 속도에 반응)
# ==================================================================================
class PIDController:
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.prev_error = 0
        self.integral = 0

    def reset(self):
        self.prev_error = 0
        self.integral = 0

    def control(self, error, dt):
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0
        output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative
        self.prev_error = error
        return output

# ==================================================================================
# 차선 중심 기반 PID 조향 제어 함수 
# => 입력받은 차선 중심 위치와 화면 중심의 오차를 계산하여 PID 제어값 반환
#    -> 반환값은 -100 ~ +100 사이의 조향 각도
# ==================================================================================
ROI_WIDTH = dst_width
pid = PIDController(Kp=0.23, Ki=0.0, Kd=0.02)
def control_angle(lane_center_x, dt):
    if lane_center_x is None:
        return 0.0
    error = lane_center_x - (ROI_WIDTH / 2.0)
    angle = pid.control(error, dt)
    return max(min(angle, 100), -100)

# ==================================================================================
# 라바콘 검출출
# => ROI 설정하여 하단 부분만 잘라서 라바콘 감지
# => HSV 필터로 주황색 마스크를 만들고 컨투어로 라바콘을 검출
# ==================================================================================
def extract_labacon_contours(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    lower = np.array([5, 100, 100])
    upper = np.array([20, 255, 255]) # 주황색(라바콘) 범위 설정
    mask = cv2.inRange(hsv, lower, upper)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return contours, mask

# ==================================================================================
# 라바콘 주행 모드
# 1. 메인 루프에서 매 프레임마다 extract_labacon_contours(image) 함수를 통해 라바콘을 찾아냄
# 2. 면적≥100 이고 컨투어가 존재하면, 이를 labacon_detected로 판단, labacon 모드로 진입입
# 3. 좌우 라바콘을 기준으로 중앙계산(한 쪽만 있을 땐 percentile 기반 보조 중심 추정,라바콘이 전혀 없으면 중앙 (w/2) 고정)
# 4. 현재 라바콘 중심과 화면 중앙의 거리 오차 계산 후 PID로 조향값 계산 후 주행
# ==================================================================================
def drive_labacon_mode(img, speed):
    h, w = img.shape[:2]
    roi = img[int(h * 0.6):int(h * 0.7), :]
    contours, _ = extract_labacon_contours(roi)
    x_values = []
    for cnt in contours:
        if cv2.contourArea(cnt) < LABACON_AREA_THRESHOLD:
            continue
        for pt in cnt:
            x_values.append(pt[0][0])
    if x_values:
        left = [x for x in x_values if x < w / 2]
        right = [x for x in x_values if x >= w / 2]
        if left and right:
            cx = (np.mean(left) + np.mean(right)) / 2
            if cx > 370:
                cx -= 1 # 화면 오른쪽 치우침 보정 
        else:
            cx = (np.percentile(x_values, 10) + np.percentile(x_values, 90)) / 1.8
    else:
        cx = w / 2
    angle = max(min(pid.control(cx - (w / 2), 0.1), 75), -75)
    drive(angle * 1.35, speed )


# ==================================================================================
# 메인함수 시작
# ==================================================================================
start_time = time.time()  # 주행 시작 시간 기록
def start():
    global motor, image, ranges, time_count, check_count
    
    # ROS 노드 초기화 및 퍼블리셔 / 서브스크라이버 설정
    rospy.init_node('Track_Driver')
    rospy.Subscriber("/usb_cam/image_raw/", Image, usbcam_callback)
    rospy.Subscriber("/scan", LaserScan, lidar_callback)
    motor = rospy.Publisher('xycar_motor', XycarMotor, queue_size=1)

    # 첫 이미지 및 라이다 데이터 수신 대기
    rospy.wait_for_message("/usb_cam/image_raw/", Image)
    rospy.wait_for_message("/scan", LaserScan)

    rate = rospy.Rate(60) # 루프 주기 설정 (60Hz)

    # 신호등 초록불 대기 루프
    print("🔴 신호 대기 중...")   # 초록불 여부 확인
    while not rospy.is_shutdown():
        signal_check(image)
        if check_signal:
            print("🟢 초록불 감지! 출발합니다.")   
            break
        drive(0, 0) # 정지 상태 유지
        rate.sleep()

    # 주행 전 변수 초기화 
    prev_time = time.time()
    last_lane_center_x = ROI_WIDTH / 2.0
    pid.reset()

    mode = 'lane'         # 현재 주행 모드 (lane 또는 labacon)
    lane_mode = 1         # lane_mode 1 로 주행
    last_switch_time = 0  # 차선 모드 전환 시간 기록
    prev_obstacle = False # 이전 루프에서 장애물 있었는지 여부
    start_time = time.time()  # 주행 시작 시간 기록

# ==================================================================================
# 메인 루프 시작
# ==================================================================================
# 전방에 라바콘이 인식되면 "라바콘 주행 모드"로 진입
# => 그렇지 않으면/ 라바콘에서 벗어나면 "차선 기반 주행 모드"로 진입.
#    -> 차선 기반 주행 모드(lane)은 1번(왼쪽 주행)과 2번(오른쪽 주행)으로 나뉜다.
#       기본 모드는 1번 주행모드로 설정되어 있으며, 필요시(장애물 회피 주행) 2번 주행모드로 전환된다.
# ==================================================================================
    while not rospy.is_shutdown():
        vis = image.copy()
        current_time = time.time()

        # 이미지/라이다 수신 안됐으면 루프 대기
        if image is None or ranges is None:
            rate.sleep()
            continue

        contours, _ = extract_labacon_contours(image)
        labacon_detected = contours and max(cv2.contourArea(cnt) for cnt in contours) >= 100
        
        if labacon_detected:
        # === 라바콘 감지 여부 확인 ===
            # 라바콘 모드 진입시 PID 초기화
            if mode != 'labacon':
                pid.reset()
                print("▶ 라바콘 주행 모드 진입")
            mode = 'labacon'

            
            # 특정 주행 구간에서는 라바콘의 배치 구조로 인해 안정적인 조향을 위해 수동 조향값을 적용
            # → 실험적으로 도출된 프레임 범위 내에서는 고정된 조향각을 부여하여 궤적 안정성을 보장
            if 2300 <= time_count <= 2600:
                drive(-95, 7)
            elif 1820  <= time_count <= 2150:
                drive(0,7.5)
            else:
                drive_labacon_mode(image, 7)
            time_count += 1

# ==================================================================================
#    -> 모드가 'labacon'이었다가 'lane'으로 전환되면, PID 제어기를 리셋
#    -> HSV 필터링으로 흰색/노란색 차선을 각각 마스크로 추출
#    -> HoughLinesP() 함수로 직선 추출 후, 각 선분의 중심점 x좌표를 리스트로 저장
#       (왼쪽 흰선은 최소 x값, 오른쪽 노란선은 **중간값(median)**으로 중심 추정)
# ==================================================================================
        else:
            # 라바콘에서 벗어나면 다시 차선 기반 모드 복귀
            if mode != 'lane':
                pid.reset()
                print("▶ 차선 기반 주행 모드 복귀")
            mode = 'lane'

            # === 차선 색상 추출 및 ROI 설정 ===
            white_mask = extract_white(image)
            yellow_mask = extract_yellow(image)
            topview_white = topview(white_mask)
            topview_yellow = topview(yellow_mask)
            roi_white = topview_white[0:120, 0:480]
            roi_yellow = topview_yellow[0:120, 0:480]

            # === 차선 허프라인 추출 및 중심 계산 ===
            _, white_lines = extract_lane_lines(roi_white.copy())
            _, yellow_lines = extract_lane_lines(roi_yellow.copy())
            white_centers = get_center_list(white_lines)
            yellow_centers = get_center_list(yellow_lines)

            left_white_x = min(white_centers) if white_centers else None
            right_yellow_x = float(np.median(yellow_centers)) if yellow_centers else None

# ==================================================================================
#    -> 라이다 거리(ranges)를 "바탕으로 극좌표 → 데카르트 좌표계(x, y)" 로 변환
#    -> ys는 전방 거리이므로 장애물 감지에 사용된다.
#    -> 전방(ys값) 중에서 5m 이내에 물체가 있으면 장애물로 간주
#    -> 주행 시작 후 70초가 지나야 장애물 감지를 허용 (→ 초반 라바콘 오인 방지 목적)
#    -> 장애물이 감지되면 lane_mode를 1 ↔ 2 전환하면서 주행 라인을 바꾼다
# ==================================================================================           
            angles = np.linspace(0, 2 * np.pi, len(ranges), endpoint=False) - (np.pi / 2.0)
            r = ranges.copy()
            valid = (r > 1.0) & (r < 10.0)
            xs = r[valid] * np.cos(angles[valid])
            ys = r[valid] * np.sin(angles[valid])
            lidar_points.set_data(xs, ys)
            #fig.canvas.draw_idle()
            #plt.pause(0.001)

            
            # 장애물 감지 및 차선 모드 전환 조건 확인
            obstacle_in_front = np.any(ys <= 7.5)
            if (current_time - start_time > 70.0): #(-> 처음 라바콘이 장애물로 인식되어 코드가 충돌하는 상황이 발생하여, 70초동안은 라이다 인식을 꺼둠)
                now = time.time()
                if not prev_obstacle and obstacle_in_front and (now - last_switch_time >= 2.0):
                    lane_mode = 2 if lane_mode == 1 else 1
                    pid.reset()
                    print(f"▷ 장애물 감지 → lane_mode 전환: {lane_mode}")
                    last_switch_time = now
                elif prev_obstacle and (now - last_switch_time > 4.0) and not check_count :
                    lane_mode =1
                    check_count+=1
                prev_obstacle = obstacle_in_front

# ==================================================================================
# 모드별 차선 중심점 계산
# => Mode 1:왼쪽 흰선 + 오른쪽 노란선
#            -> 흰선과 노란선 중심을 평균 내서 주행 중앙값 추정
# => Mode 2:왼쪽 노란선 + 오른쪽 흰선
#            -> 왼쪽 노란선과 노란선 오른쪽에 있는 흰선을 이용해 중심 추정
# ==================================================================================
            if lane_mode == 1: # 1차로 주행일때
                if (left_white_x is not None) and (right_yellow_x is not None):
                    desired = (left_white_x + right_yellow_x) / 2.0
                    last_lane_center_x = desired
                else:
                    desired = last_lane_center_x
                cv2.putText(vis, "Mode 1 (Left-White / Right-Yellow)", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            else: # 2차로 주행일때
                left_yellow_x = min(yellow_centers) if yellow_centers else None
                right_white_x = None
                if left_yellow_x is not None:
                    right_white_candidates = [x for x in white_centers if x > left_yellow_x]
                    if right_white_candidates:
                        right_white_x = max(right_white_candidates)

                if (left_yellow_x is not None) and (right_white_x is not None):
                    desired = (left_yellow_x + right_white_x) / 2.0
                    last_lane_center_x = desired
                else:
                    desired = last_lane_center_x
                cv2.putText(vis, "Mode 2 (Left-Yellow / Right-White)", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 140, 255), 2)

# ==================================================================================
# PID 주행
# => 중심 위치에서 ROI의 가운데와의 오차를 계산하고 control_angle 에 입력
#    -> 반환된 조향각 angle로 방향 제어
#    -> lane_mode 2 (장애물 회피 모드)일 때는 속도 감속 (speed=45)
#    -> 일반 모드에서는 고정 속도 (speed=70)
# ==================================================================================
            curr_time = time.time()
            dt = max(curr_time - prev_time, 0.01) # dt가 너무 작으면 PID에서 노이즈 발생 가능 → 최소 0.01초로 설정
            prev_time = curr_time
            angle = control_angle(desired, dt)

            # 속도 조절: Mode 2 => 장애물 회피(2차로 주행)시에는 감속
            speed = 57 if lane_mode == 2 else Fix_Speed
            drive(angle, speed)


        rate.sleep()

if __name__ == '__main__': # ROS 노드 실행 시작
    start()
