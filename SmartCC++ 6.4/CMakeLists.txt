cmake_minimum_required(VERSION 3.5.1)
project(SmartCar)
set (CMAKE_CXX_STANDARD 17)#指定使用的C++标准
set(INCLUDE_PATH "/usr/local/include")
set(LIB_PATH "/usr/local/lib")

find_package(OpenCV QUIET COMPONENTS videoio highgui imgproc imgcodecs ml video)

message(STATUS "OpenCV found (${OpenCV_CONFIG_PATH})，${OpenCV_LIBS}")


set(COMMON_LIB_DIR "${PROJECT_SOURCE_DIR}/lib/")

set(COMMON_INCLUDE_DIR "${PROJECT_SOURCE_DIR}/include"
                        "${PROJECT_SOURCE_DIR}/src")

link_directories(${COMMON_LIB_DIR})
include_directories( ${COMMON_INCLUDE_DIR} )


set(COMMON_SOURCES
		src/core/capture.cpp
		src/core/display.cpp
		src/core/multi_channel_camera.cpp
		src/utils/multi_channel_camera_util.cpp
		ImageProcess.cpp
		)
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -pthread")

find_package(PkgConfig)
pkg_search_module(GLIB REQUIRED glib-2.0)
include_directories(${GLIB_INCLUDE_DIRS})

pkg_search_module(SERIAL REQUIRED libserial)
include_directories(${SERIAL_INCLUDE_DIRS})
link_directories(${SERIAL_LIBRARY_DIRS})

# find ppnc
pkg_search_module(PPNC REQUIRED ppnc)
include_directories(${PPNC_INCLUDE_DIRS})
link_directories(${PPNC_LIBRARY_DIRS})

# find onnx
pkg_search_module(ONNX REQUIRED onnx)
include_directories(${ONNX_INCLUDE_DIRS})
link_directories(${ONNX_LIBRARY_DIRS})

if (OPENCV_FOUND)
	include_directories(${OpenCV_INCLUDE_DIRS})
	set(PROJECT_NAME "SmartCar")
	add_executable(${PROJECT_NAME} ${COMMON_SOURCES} main.cpp)
	target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS}) 
	#target_link_libraries(${PROJECT_NAME} /usr/local/share/LibSerial)
	target_link_libraries(${PROJECT_NAME} serial)
	target_link_libraries(${PROJECT_NAME} pthread)
	target_link_libraries(${PROJECT_NAME} ${PPNC_LIBRARIES})
	target_link_libraries(${PROJECT_NAME} ${ONNX_LIBRARIES})	

else ()
	message(FATAL_ERROR "Error !!!! : OPENCV NOT FOUND")
endif ()
