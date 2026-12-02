cmake_minimum_required(VERSION 3.18.4)

project(DepthCamEKF VERSION 1.0.0 LANGUAGES CXX)

set (TARGET ${PROJECT_NAME})

set (EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

#set (DEPTH_CAM_LIB_DIR ${CMAKE_SOURCE_DIR}/../depth_cam_ekf_lib")
set (DEPTH_CAM_LIB_DIR "${PROJECT_SOURCE_DIR}/")
set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${SDL_CFLAGS} -ggdb -Wall -std=c++0x -Wno-narrowing -std=c++14")

message(STATUS "REALSENSE_ROOT = $ENV{REALSENSE_ROOT}")

find_package(Boost COMPONENTS thread filesystem system REQUIRED QUIET)
find_package(Eigen3 REQUIRED)
find_package(GLUT REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Pangolin REQUIRED)
find_package(glfw3 REQUIRED)

message("pangolin ${Pangolin_INCLUDE_DIRS}")

include_directories(
        $ENV{REALSENSE_ROOT}/include
        $ENV{REALSENSE_ROOT}/third-party/imgui
        $ENV{REALSENSE_ROOT}
        ${EIGEN3_INCLUDE_DIR}
        ${Pangolin_INCLUDE_DIRS}
        ${Boost_INCLUDE_DIRS}
        ${PROJECT_SOURCE_DIR}/src/main

)



#add_executable(${PROJECT_NAME} src/main/Log.cpp
#        src/main/Main.cpp src/main/DepthCam3DofSLAM.cpp
#        src/main/MotionModel.cpp
#        src/main/FeatureModel.cpp
#        src/main/Feature.cpp
#        src/main/Camera.cpp
#        src/main/graphic/GraphicTool.cpp
#        src/main/DepthCamFeatureModel.cpp
#        src/main/Kalman.cpp
#        ../depth_cam_ekf_lib/src/main/framegrabber/FileGrabber.cpp
#        ../depth_cam_ekf_lib/src/main/framegrabber/UsbCamGrabber.cpp
#        ../depth_cam_ekf_lib/src/main/framegrabber/FrameGrabber.cpp
#        ../depth_cam_ekf_lib/src/main/improc/improc.cpp
#        ../depth_cam_ekf_lib/src/main/improc/SearchMultipleOverlappingEllipses.cpp
#        ../depth_cam_ekf_lib/src/main/support/math_util.cpp
#        ../depth_cam_ekf_lib/src/main/support/eigen_util.cpp
#        ../depth_cam_ekf_lib/src/main/support/pangolin_util.cpp
#
#)

#add_executable(${PROJECT_NAME}
#        ${DEPTH_CAM_LIB_DIR}/src1/main/Main.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/DepthCamSLAM.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/framegrabber/FileGrabber.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/framegrabber/UsbCamGrabber.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/framegrabber/FrameGrabber.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/improc/improc.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/improc/SearchMultipleOverlappingEllipses.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/MotionModel.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/FeatureModel.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/Feature.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/FeatureInitInfo.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/Camera.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/graphic/GraphicTool.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/support/math_util.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/support/eigen_util.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/support/pangolin_util.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/DepthCamFeatureModel.cpp
#        ${DEPTH_CAM_LIB_DIR}/src1/main/Kalman.cpp
#
#
#)

add_executable(${PROJECT_NAME} src/main/Log.cpp
        #src/main/Main.cpp src/main/DepthCamSLAM.cpp
        src/main/framegrabber/FileGrabber.cpp
        src/main/framegrabber/UsbCamGrabber.cpp
        src/main/framegrabber/FrameGrabber.cpp
        src/main/improc/improc.cpp
        src/main/improc/SearchMultipleOverlappingEllipses.cpp
        src/main/MotionModel.cpp
        src/main/FeatureModel.cpp
        src/main/Feature.cpp
        #src/main/FeatureInitInfo.cpp
        src/main/Camera.cpp
        #src/main/graphic/GraphicTool.cpp
        src/main/support/math_util.cpp
        src/main/support/eigen_util.cpp
        src/main/support/pangolin_util.cpp
        src/main/DepthCamFeatureModel.cpp
        src/main/Kalman.cpp


)