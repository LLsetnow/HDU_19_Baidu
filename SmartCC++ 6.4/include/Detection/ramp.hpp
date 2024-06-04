#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <iostream>
#include <vector>
#include "../ImageProcess.hpp"

using namespace cv;
using namespace std;

class RampDetection
{
public:
    bool RampEnable = false; // 桥区域使能标志

    void ramp_reset(void) // 复位函数
    {
        Ramp_flag = 0;
        RoadType = BaseHandle;
        RampEnable = false;
        counterSession = 0;
        counterRec = 0;
        Anchor = Anchor_Now;
        RampStep = None;
    };

    void ramp_judge() // 判断函数
    {
        cout << " 桥的y坐标: " << model_main[0].y << endl;
        cout << "此时桥阶段为" << (int)RampStep << endl;
        if (RampEnable == true && RampStep == None && (RoadType == BaseHandle || RoadType == BaseHandle_speedup)) // 桥标志计数器触发
        {
            counterRec++;
            cout << "桥的帧数是" << counterRec << endl;
            RampEnable = false;
        }

        if (RampStep == None && counterRec == ramp_sec) // 桥帧数累计
        {
            counterRec = 0;
            RampStep = Enable;
            RoadType = Ramp;
            Anchor = Anchor_Bridge;
            cout << "桥标志位确定" << endl;
        }

        if (RampStep == Enable && RoadType == Ramp)
        {
            counterSession++;
            cout << "桥的场次计数加加，场次为 " << counterSession << endl;
            if (counterSession == ramp_step) // 场次计数满足ramp_step后退出桥区域
            {
                // element_number_list.pop_back();
                // ramp_reset();
                RampStep = Down;
            }
        }

        if(RampStep == Down)
        {
            RoadType = Ramp_fly;
            if(Ramp_flag != 0)
            {
                Anchor = Anchor_Bridge;
            }
            else
            {
                element_number_list.pop_back();
                ramp_reset();
            }
        }

    };

    void ramp_plan()
    {
        TraditionalTrack_Process(); // 传统图像路径规划
        Podao_Judge();              // 坡道判断
    };

private:
    enum rampStep
    {
        None = 0, // 未触发
        Enable,   // 帧数累计
        Down,     // 下坡
        Enter,    // 开始驶入
    };
    char RampStep = None;
    uint16_t counterSession = 0; // 图像场次计数器
    uint16_t counterRec = 0;     // 标志检测计数器
};

#pragma endregion