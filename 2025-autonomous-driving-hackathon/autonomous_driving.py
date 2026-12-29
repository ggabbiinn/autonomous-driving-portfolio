#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#=============================================
# 함께 사용되는 각종 파이썬 패키지들의 import 선언부
#=============================================
import numpy as np
import cv2
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from xycar_msgs.msg import xycar_motor
from math import *

#=============================================
# 프로그램에서 사용할 변수, 저장공간 선언부
#=============================================
image = np.empty(shape=[0]) # 카메라 이미지를 담을 변수
bridge = CvBridge()
green = False # 신호 검출을 위해 사용하는 변수
detect_left = False #이동 평균 예외처리를 위해 사용하는 변수
detect_right = False #이동 평균 예외처리를 위해 사용하는 변수
left_mid_x = [150] # ROI의 초기값
right_mid_x = [650] # ROI의 초기값
fps = 60 # fps 설정

#=============================================
# top_view에 필요한 상수 선언부
#=============================================
height = 600 # y축
width = 800 # x축
left_top = [148, 380]  # 좌상, y값을 줄여서 상단을 조금 더 보이도록 수정
right_top = [617 , 380]  # 우상, y값을 줄여서 상단을 조금 더 보이도록 수정
right_bottom = [770, 600]  # 우하, y값을 높여서 하단을 더 많이 보이도록 수정
left_bottom = [0, 600]  # 좌하, y값을 높여서 하단을 더 많이 보이도록 수정
src_points = np.array([left_top, right_top, right_bottom, left_bottom], dtype=np.float32)
dst_points = np.array([[0, 0], [width, 0], [width, height], [0, height]], dtype=np.float32)
ra = 6 # line detect 및 roi 설정에 이용될 오른쪽 차선 기울기 초기화

#=============================================
# 프로그램에서 사용할 빈 array 및 None 선언부
#=============================================
motor = None # 모터 토픽을 담을 변수
left_x_avg = None # 이동평균을 통해 얻어낸 평균 선언
right_x_avg = None # 이동평균을 통해 얻어낸 평균 선언
left_x_n = None # 이동평균에서 이용될 n개의 array 선언
right_x_n = None # 이동평균에서 이용될 n개의 array 선언
prev_error = 0 # pid에 이용할 누적 오차 선언
error_avg = None # 이동 평균 필터에 이용될 누적 오차 선언
error_list = None

#=============================================
# 콜백함수 - 카메라 토픽을 처리하는 콜백함수
# 카메라 이미지 토픽이 도착하면 자동으로 호출되는 함수
# 토픽에서 이미지 정보를 꺼내 image 변수에 옮겨 담음.
#=============================================
def img_callback(data):
    global image
    image = bridge.imgmsg_to_cv2(data, "bgr8")

#=============================================
# 신호등에서 초록색이 검출되면 False -> True
# green = True 이면 green_check 함수를 실행하지 않음
#=============================================
def green_check(img):
    global green

    bgrLower = np.array([154, 254, 197]) # 추출할 색의 하한
    bgrUpper = np.array([156, 255, 199]) # 추출할 색의 상한
    img_mask = cv2.inRange(img, bgrLower, bgrUpper) # 상한과 상한 사이에 없는 색깔은 모두 0(픽셀단위)
    green_detect = cv2.bitwise_and(img, img, mask=img_mask) # and 연산을 통해 둘 중 하나라도 0이면 0으로 만듬
    if np.any(green_detect): # 0이 아닌 픽셀이 하나라도 있다면
        print("초록색이 검출되었습니다!")
        green = True

#=============================================
# gaussian image에서 Canny edge를 따는 함수
# gauusian image -> gray -> canny
#=============================================
def Canny(gaussian_image):
    gray = cv2.cvtColor(gaussian_image, cv2.COLOR_BGR2GRAY) # 컬러 -> 흑백화
    canny = cv2.Canny(gray, 70, 150) # 흑백화된 이미지의 edge 검출
    return canny

#=============================================
# 동적으로 지정되는 roi
# 차선으로 인식되는 기울기에 맞춰 roi를 설정한다. 
#=============================================
def ROI(img) : 
    global left_x_avg, right_x_avg, detect_left, detect_right, ra

    # x 평균값 변수에 아무것도 없으면 110으로 지정
    if not left_x_avg:
        left_x_avg = 110
    
    # x 평균값 변수에 아무것도 없으면 550으로 지정
    if not right_x_avg :
        right_x_avg = 550

    # roi 설정에 사용할 상수들    
    standard = 100
    lane_width = 12
    show_out = 50
    show_in = 50
    standard_slope = 190
    
    # 직사각형을 기울기를 가진 사각형으로 만듬(동적 roi 설정)
    k2 = standard_slope / ra # 오른쪽 차선 기울기

    cy = image.shape[0]//2 # cy에 화면 정중앙값을 지정

    # 왼쪽 차선이 검출되면 roi 지정할 꼭지점을 지정
    if detect_left == True :
        top_1 = [(left_x_avg - lane_width - show_out), cy - standard]
        top_2 = [(left_x_avg + show_in), cy - standard]
        bot_1 = [(left_x_avg - lane_width - show_out), cy + standard]
        bot_2 = [(left_x_avg + show_in), cy + standard]
    
    # 검출되지 않으면 임의의 상수 지정 
    else : 
        top_1 = [0, cy - standard]
        top_2 = [300, cy - standard]
        bot_1 = [0, cy + standard]
        bot_2 = [300, cy + standard]
    
    # 오른쪽 차선이 검출되면 roi 지정할 꼭지점을 지정
    if detect_right == True : 
        top_3 = [(right_x_avg - show_in), cy - standard]
        top_4 = [(right_x_avg + lane_width + show_out), cy - standard]
        bot_3 = [(right_x_avg - show_in), cy + standard]
        bot_4 = [(right_x_avg + lane_width + show_out), cy + standard]
    
    # 검출되지 않으면 임의의 값 지정 
    else :
        top_3 = [500-k2, cy - standard]
        top_4 = [700-k2, cy - standard]
        bot_3 = [500+k2, cy + standard]
        bot_4 = [700+k2, cy + standard]

    # 꼭지점을 이은 사각형을 설정
    shape = np.array([top_1, top_2, bot_2, bot_3, top_3, top_4, bot_4, bot_1])
    mask = np.zeros_like(img)

    # color image는 color image로, 흑백 image는 흑백 image로 반환
    if len(img.shape)>2:
        channel_count = img.shape[2]
        ignore_mask_color = (255,) * channel_count
    else:
        ignore_mask_color = 255
    
    # roi가 적용된 이미지로 변경
    cv2.fillPoly(mask, np.int32([shape]), ignore_mask_color)
    masked_image = cv2.bitwise_and(img, mask)
      
    return masked_image

#=============================================
# 차선 검출 함수
# 차선으로 지정될 좌표와 직선의 기울기를 저장
#=============================================
def line_detect(img, lines):
    global detect_left, detect_right, ra

    # 차선 리스트 초기화
    left_line = [] 
    right_line = []

    # roi 함수 if문을 위하여 False로 초기화
    detect_right = False
    detect_left = False

    # lines가 None이 아닌 경우
    if lines is not None: 
            for line in lines:
                x1, y1, x2, y2 = line[0] # line에서 x,y값 추출
                mid_x = image.shape[1] / 2 # 화면상의 중점
                check_x = (x1 + x2) / 2 # x1과 x2의 중점

                if x1 - x2 == 0 or y1 - y2 == 0: # 기울기 = 0인 경우 skip
                    continue

                slope = (y1 - y2) / (x1- x2) # 기울기 구하기

                if check_x < mid_x: # 화면 기준 중앙 기준 중점이 오른쪽으로 치우친 경우(기울기 > 0)
                    left_line.append((slope, x1, y1, x2, y2, check_x))
                    detect_left = True

                elif check_x > mid_x: # 화면 기준 중앙 기준 중점이 왼쪽으로 치우친 경우(기울기 < 0)
                    right_line.append((slope, x1, y1, x2, y2, check_x))
                    detect_right = True
                    ra = slope
            
    return left_line, right_line

#=============================================
# 왼쪽 차선의 끝 점을 구하기 위한 함수
# line_point[bottom_x, bottom_y, top_x, top_y]
# left_mid_x에는 차선의 중앙값이 저장됨 
#=============================================
def get_left_point(line):
    global left_mid_x
    line_point = [0,0,0,0] # line_point 초기화
    if line:
        # line에서 중앙에 가장 가까운 값만 추출
        line_point[0] = line[line.index(max(line,key=lambda x: x[-1]))][1] 
        line_point[1] = line[line.index(max(line,key=lambda x: x[-1]))][2]
        line_point[2] = line[line.index(max(line,key=lambda x: x[-1]))][3]
        line_point[3] = line[line.index(max(line,key=lambda x: x[-1]))][4]
        left_mid_x.append(line[line.index(max(line,key=lambda x: x[-1]))][-1])

    return line_point, left_mid_x[-1]

#=============================================
# 오른쪽 차선의 끝 점을 구하기 위한 함수
# line_point[top_x, top_y, bottom_x, bottom_y]
# right_mid_x에는 차선의 중앙값이 저장됨 
#=============================================
def get_right_point(line):
    global right_mid_x
    line_point = [0,0,0,0] # line_point 초기화
    if line:
        # line에서 중앙에 가장 가까운 값만 추출
        line_point[0] = line[line.index(min(line,key=lambda x: x[-1]))][1]
        line_point[1] = line[line.index(min(line,key=lambda x: x[-1]))][2]
        line_point[2] = line[line.index(min(line,key=lambda x: x[-1]))][3]
        line_point[3] = line[line.index(min(line,key=lambda x: x[-1]))][4]
        right_mid_x.append(line[line.index(min(line,key=lambda x: x[-1]))][-1])

    return line_point, right_mid_x[-1]

#=============================================
# 이동 평균 필터 적용 함수
# n개의 값을 가지고 평균을 추종함
# 필터를 거친 평균값이 x_avg에 저장됨
#=============================================
def mov_avg_filter(x_avg, x_n, mid_x, n):

    if x_n is None:
        # 처음 데이터를 받을 때는 mid_x 값으로 x_n 리스트를 초기화
        x_n = [mid_x] * n  # x_n을 mid_x 값으로 채움
        x_avg = mid_x
    else:
        # 리스트 슬라이싱을 사용하여 이동
        for i in range(n-1):
            x_n[i] = x_n[i + 1]
        x_n[n - 1] = mid_x

        # x_n에 저장된 값들의 평균값을 x_avg에 저장
        x_avg = np.mean(x_n)

    return x_avg, x_n

#=============================================
# 모터 토픽을 발행하는 함수
# 입력으로 받은 angle과 speed 값을
# 모터 토픽에 옮겨 담은 후에 토픽을 발행함.
#=============================================
def drive(angle, speed):
    global motor

    motor_msg = xycar_motor()
    motor_msg.angle = angle
    motor_msg.speed = speed
    motor.publish(motor_msg)

#=============================================
# pid 제어
# 적절한 P, D의 gain값을 설정하여 차량 조향을 원활하게 한다.
#=============================================
def pid(center_x):
    global fps, prev_error

    # Gain 값
    K_P = 0.145
    K_D = 0.014

    dt = 1/fps # 단위 시간

    error = image.shape[1]//2 - center_x # 추종하는 점이 중앙에서 얼마나 떨어졌는지

    p_control = K_P * error # p값 설정
    d_control = K_D * (error - prev_error) / dt # d값 설정

    angle = - (p_control + d_control) / 45 # 조향각 결정

    prev_error = error

    return angle, error

#=============================================
# 실질적인 메인 함수
# 카메라 토픽을 받아 각종 영상처리와 알고리즘을 통해
# 차선의 위치를 파악한 후에 조향각을 결정하고
# 최종적으로 모터 토픽을 발행하는 일을 수행함.
#=============================================
def start():
    global green, src_points, dst_points, width, height, image, motor, left_x_avg
    global right_x_avg, left_x_n, right_x_n, fps, error_avg, error_list

    #=========================================
    # ROS 노드를 생성하고 초기화 함.
    # 카메라 토픽을 구독하고 모터 토픽을 발행할 것임을 선언
    #=========================================
    rospy.init_node('driving')
    motor = rospy.Publisher('xycar_motor', xycar_motor, queue_size=1)
    rospy.Subscriber("/usb_cam/image_raw/",Image, img_callback)

    print ("----- Xycar self driving -----")

    # 첫번째 카메라 토픽이 도착할 때까지 기다림.
    rospy.wait_for_message("/usb_cam/image_raw/", Image)

    #=========================================
    # 메인 루프
    #=========================================
    rate = rospy.Rate(fps) # 루프가 일정 속도로 실행하게 함. 초당 30회
    while not rospy.is_shutdown():
        # 이미지 처리를 위해 카메라 원본 이미지를 img에 복사 저장한다.
        img = image.copy()

        #=========================================
        # 신호등 검출 코드
        # 초록색이 검출될 때까지 green_check 반복
        # green이 True로 바뀌면 else문으로 넘어감
        #=========================================
        if green == False:
            green_check(img)
            
        #=========================================
        # 초록색이 검출되면 top_view로 전환
        #=========================================
        else:
            #=========================================
            # 이미지 전처리
            # top_view 전환 -> 가우시안 블러 처리
            # -> Canny Edge 처리
            #=========================================
            matrix = cv2.getPerspectiveTransform(src_points, dst_points) # top_view 설정에 필요한 행렬 선언
            top_view_image = cv2.warpPerspective(img, matrix, (width, height)) # img를 top_view로 바꿈
            gaussian_image = cv2.GaussianBlur(top_view_image, (5, 5), 0) # 가우시안 블러 처리
            roi_topview = ROI(gaussian_image) # 가우시안 블러를 통하여 roi 설정
            edges = Canny(gaussian_image) # Canny Edge 처리
            roi_img = ROI(edges) # edge 값을 통하여 roi값 설정  

            #=========================================
            # 차선 line 검출
            #=========================================
            lines = cv2.HoughLinesP(roi_img, 1, np.pi / 180, 90, minLineLength=10, maxLineGap=10) # 확률 허프 변환을 통해 line 검출
            left_line, right_line = line_detect(top_view_image, lines) # 차선 line 검출

            #=========================================
            # 차선 시각화를 위한 점들과 왼쪽, 오른쪽 차선의
            # 중앙값 저장
            #=========================================
            left_line_point, left_mid_x = get_left_point(left_line)
            right_line_point, right_mid_x = get_right_point(right_line)

            #=========================================
            # 이동평균필터를 통해 중앙값 보정
            # mov_avg_filter의 마지막 파라미터는 n값
            #=========================================
            left_x_avg, left_x_n = mov_avg_filter(left_x_avg, left_x_n, left_mid_x, 3)
            right_x_avg, right_x_n  = mov_avg_filter(right_x_avg, right_x_n, right_mid_x, 3)

            #=========================================
            # 차선 시각화
            #=========================================
            center_x = int((left_x_avg + right_x_avg)//2) # 추종하는 중앙값

            cv2.line(roi_topview, (left_line_point[0], left_line_point[1]), (left_line_point[2], left_line_point[3]), (255, 0, 0), 5) # 왼쪽차선 양 끝을 잇는 직선 검출
            cv2.line(roi_topview, (right_line_point[0], right_line_point[1]), (right_line_point[2], right_line_point[3]), (0, 0, 255), 5) # 왼쪽차선 양 끝을 잇는 직선 검출
            cv2.circle(roi_topview, (int(left_x_avg), image.shape[0]//2), 10, (255, 255, 255), -1) # 왼쪽 차선의 중앙값 시각화
            cv2.circle(roi_topview, (int(right_x_avg), image.shape[0]//2), 10, (255, 255, 255), -1) # 오른쪽 차선의 중앙값 시각화
            cv2.circle(roi_topview, (center_x, image.shape[0]//2), 10, (255, 255, 255), -1) # 추종하는 점 시각화
            cv2.circle(roi_topview, (image.shape[1]//2, image.shape[0]//2), 10, (0, 255, 0), -1) # 추종하는 점 시각화
            cv2.imshow("line detect", roi_topview)
            cv2.waitKey(1)
            
            #=========================================
            # pid 제어를 통해 angle과 error 값을 뽑는다
            # error = 알고리즘을 통해 추종하는 점이 화면상의
            # 중점에서 얼마나 떨어졌는가 
            #=========================================
            angle, error = pid(center_x) # pid 제어 

            error_avg, error_list = mov_avg_filter(error_avg, error_list, error, 20)  # error값의 이동평균을 구함
            
            # exponential을 통해 speed값 조절, error_avg가 커질수록 speed는 작아짐
            #speed = 0.25*np.cos(np.deg2rad(error_avg*1.8)) + 0.55
            speed = 0.55 #np.e ** (-abs(error_avg) / 10) 

            # speed가 0.55 이하로 내려가지 않도록 설정
            #if speed < 0.55 :
            #    speed = 0.55

            #print(f"speed = {round(speed,2)} angle = {round(angle*45,2)}")
            #print("=========================================")

            # 주행
            drive(angle, speed)



        rate.sleep()

#=============================================
# 메인 함수
# 가장 먼저 호출되는 함수로 여기서 start() 함수를 호출함
# start() 함수가 실질적인 메인 함수임.
#=============================================
if __name__ == '__main__':
    start()
