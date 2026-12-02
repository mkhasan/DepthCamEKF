cmake_minimum_required(VERSION 3.18.4)

project(DepthCamEKF VERSION 1.0.0 LANGUAGES CXX)

set (TARGET ${PROJECT_NAME})

set (EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${SDL_CFLAGS} -ggdb -Wall -std=c++0x -Wno-narrowing -std=c++14")

message(STATUS "REALSENSE_ROOT = $ENV{REALSENSE_ROOT}")

find_package(Boost COMPONENTS thread filesystem system REQUIRED QUIET)
find_package(Eigen3 REQUIRED)
find_package(GLUT REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Pangolin REQUIRED)
find_package(glfw3 REQUIRED)


message("pangolin ${Pangolin_INCLUDE_DIRS}")


include_directories(src/main $ENV{REALSENSE_ROOT}/include $ENV{REALSENSE_ROOT}/third-party/imgui $ENV{REALSENSE_ROOT} ${EIGEN3_INCLUDE_DIR} ${Pangolin_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS})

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
        src/main/graphic/GraphicTool.cpp
        src/main/support/math_util.cpp
        src/main/support/eigen_util.cpp
        src/main/support/pangolin_util.cpp
        src/main/DepthCamFeatureModel.cpp
        src/main/Kalman.cpp


)

file(GLOB IMGUI_SOURCES "$ENV{REALSENSE_ROOT}/third-party/imgui/*.cpp")

target_link_directories(${PROJECT_NAME} PUBLIC ${Pangolin_LIBRARY_DIRS} ${OpenCV_LIB_DIR} ${Boost_LIBRARY_DIRS} $ENV{REALSENSE_ROOT}/build/Release )
target_link_libraries(${PROJECT_NAME} realsense2 ${GLUT_LIBRARIES} ${Pangolin_LIBRARIES} ${Boost_LIBRARIES} ${OpenCV_LIBS} OpenGL::GLU )

