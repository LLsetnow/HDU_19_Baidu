#pragma once

#include "json.hpp"
#include <fstream>
#include <iostream>
#include <stdio.h>
#include <string.h>
#include <opencv2/highgui.hpp> //OpenCV终端部署
#include <opencv2/opencv.hpp>  //OpenCV终端部署

using namespace std;
using namespace cv;

#define COLSIMAGE 320    // 图像的列数
#define ROWSIMAGE 240    // 图像的行数
#define COLSIMAGEIPM 320 // IPM图像的列数
#define ROWSIMAGEIPM 400 // IPM图像的行数

// #define LABEL_BOMB 0      // AI标签：爆炸物
// #define LABEL_BRIDGE 1    // AI标签：坡道
// #define LABEL_SAFETY 2    // AI标签：普通车辆
// #define LABEL_CONE 3      // AI标签：锥桶
// #define LABEL_CROSSWALK 4 // AI标签：斑马线
// #define LABEL_DANGER 5    // AI标签：危险车辆
// #define LABEL_EVIL 6      // AI标签：恐怖分子
// #define LABEL_BLOCK 7     // AI标签：障碍物
// #define LABEL_PATIENT 8   // AI标签：伤员
// #define LABEL_PROP 9      // AI标签：道具车
// #define LABEL_SPY 10      // AI标签：嫌疑车辆
// #define LABEL_THIEF 11    // AI标签：盗贼
// #define LABEL_TUMBLE 12   // AI标签：跌倒

#define LABEL_BOMB 0      // AI标签：爆炸物

#define LABEL_EVIL 2      // AI标签：恐怖分子2
#define LABEL_THIEF 4     // AI标签：盗贼4
#define LABEL_PATIENT 3   // AI标签：伤员3
#define LABEL_TUMBLE 5    // AI标签：跌倒5

#define LABEL_BRIDGE 1    // AI标签：坡道1

#define LABEL_CONE 99     // AI标签：锥桶

#define ABS(x) ((x) < 0 ? -(x) : (x))
#define LIMIT(value, min, max) ((value) < (min) ? (min) : ((value) > (max) ? (max) : (value)))


#pragma region 道路类型枚举
enum roadType
{
    BaseHandle = 0,       // 弯道和短直道
    BaseHandle_speedup,   // 中直道和长直道
    BaseHandle_down,
    BaseHandle_wan,
    Stop,             // 停车

    RuHuan,           // 入环
    HuanZhong,        // 环中
    ChuHuan,          // 出环
    
    BigRCurve,        // 小曲率弯
    Ramp,             // 坡道
        Ramp_fly,     // 下坡加速
    ZebraCrossing,    // 斑马线

    RescueScene,    //救援区
        RescueHandle_L, // 救援区左转
        RescueHandle_R, // 救援区右转
    DangerScene,    // 危险区
    RacingScene,    // 追逐区
};
#pragma endregion


#pragma region 模型信息

// 模型预测结果
struct PredictResult
{
    int type;          // ID
    std::string label; // 标签
    float score;       // 置信度
    int x;             // 坐标
    int y;             // 坐标
    int width;         // 尺寸
    int height;        // 尺寸
};

// 滤波找锥桶信息
struct ConeResult
{
    Point left_up;          // 左上
    Point left_down;        // 左上
    Point right_up;         // 左上
    Point right_down;       // 左上
    int width;              // 尺寸
    int height;             // 尺寸
};


#pragma endregion
