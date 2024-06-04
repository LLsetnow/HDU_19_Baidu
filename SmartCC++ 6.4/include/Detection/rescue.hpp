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

//extern static std::shared_ptr<Driver> driver;

class RescueDetection
{
public:
    bool RescueEnable = false; // 救援区使能标志
    bool receiveFlag = 0;
    bool Slowrun = false;
    char RescueStep = None;
    char Direction = Middle;
    int overpoint = 0;
    int overpoint_str = 0;
    int over_sec = 0;

    void rescue_reset(void) // 复位函数
    {
        RescueEnable = false;
        RescueStep = None;
        Direction = Middle;
        RoadType = BaseHandle;
        Rescue_finish_flag = 0;
        counterSession = 0; // 图像场次计数器
        counterRec = 0;     // 标志检测计数器
        receiveFlag = 0;
        Slowrun = false;
        over_sec = 0;
        overpoint = 0;
        overpoint_str = 0;
        Rescue_finish_flag = 0;
    };

    void rescue_judge() // 判断函数
    {
        cout << " 立牌的y坐标: " << model_main[0].y << endl;
        cout << "此时救援区阶段为" << (int)RescueStep << endl;
        if (RescueEnable == true && RescueStep == None && Airesult.size > 0) // 救援区帧数累计
        {
            counterRec++;
            cout << "救援区帧数是" << counterRec << endl;
            RescueEnable = false;
        }

        if (RescueStep == None && counterRec > 1) // 救援区标志计数器触发
        {
            counterRec = 0;
            RoadType = RescueScene;
            RescueStep = Enable;
            Slowrun = true;
            cout << "救援区标志位确定" << endl;
        }

        if (RescueStep == Enable) // 判断打角的时机
        {
            Cone_Filter(_VideoResize);         // 锥桶图像
            findConeRegions(L_black, R_black); // 寻找锥桶
            cout << "道路左边最近锥桶矩形区域左上角的y值:" << nearly_result.left_up.y << endl;
            if (nearly_result.left_up.y <= NearestConeBeginDaoJiao)
            {
                if (Direction == Left)
                {
                    RoadType = RescueHandle_L;
                    cout << "开始向左打角!!!!!!!!!!!!!!!" << endl;
                }
                else if (Direction == Right)
                {
                    RoadType = RescueHandle_R;
                    cout << "开始向右打角!!!!!!!!!!!!!!!" << endl;
                }
                RescueStep = Enter;
                cone_result_reset();
            }
        }

        if (RescueStep == Enter)
        {
            cout << "目前处于Enter目前处于Enter目前处于Enter" << endl;
            if (Direction == Left)
            {
                RoadType = RescueHandle_L;
                cout << "开始向左打角!!!!!!!!!!!!!!!" << endl;
            }
            else if (Direction == Right)
            {
                RoadType = RescueHandle_R;
                cout << "开始向右打角!!!!!!!!!!!!!!!" << endl;
            }

            if (receiveFlag)
            {
                RescueStep = Over;
                over_sec = 0;
            }
        }

        if (RescueStep == Over)
        {
            cout << "目前处于Over目前处于Over目前处于Over" << endl;
            overpoint = 0;
            overpoint_str = 0;
            for (int i = 50; i > 5; i = i - 2)
            {
                if (ImageArray[10][i] == 1)
                    overpoint++;
            }

            for (int j = 0; j < 50; j++)
            {
                if (ImageArray[j][93] == 1)
                    overpoint_str++;
            }
            cout << "水平点数是" << overpoint << endl;
            cout << "竖直点数是" << overpoint_str << endl;
            if (overpoint > 10 && overpoint_str > 45)
            {
                cout << "这一帧满足了……………………………………………………………………………………………………………………………………帧数是" << over_sec << endl;
                over_sec++;
            }

            if (over_sec > 0)
            {
                rescue_reset();
                element_number_list.pop_back();
            }
            // rescue_reset();
            // element_number_list.pop_back();
        }
    };

    void rescue_plan() // 简化扫线
    {
        All_init();
        Mid_Horizontal_line();
        Get_err();
        cout << "模型区简化扫线" << endl;
    };

private:
    enum RescueStep
    {
        None = 0, // 未触发
        Enable,   // 帧数累计
        Enter,    // 开始驶入
        Over,
    };
    enum Direction
    {
        Middle = 0,
        Left,
        Right,
    };
    uint16_t counterSession = 0; // 图像场次计数器
    uint16_t counterRec = 0;     // 标志检测计数器

#pragma region 图像变量
    Mat _ConeMask;              // 锥桶图像
    Mat _ConeMaskRGB;           // 锥桶彩色图像
    Mat _VideoRGB;              // 二值化彩色图像
    vector<ConeResult> results; // 锥桶寻找结果（翻转后）
    ConeResult nearly_result;   // 记录最近的锥桶
#pragma endregion
#pragma region 图像处理
    void cone_result_reset() // 锥桶数据初始化
    {
        nearly_result.right_up.x = 320;
        nearly_result.right_up.y = 240;
        nearly_result.right_down.x = 320;
        nearly_result.right_down.y = 240;

        nearly_result.left_up.x = 320;
        nearly_result.left_up.y = 240;
        nearly_result.left_down.x = 320;
        nearly_result.left_down.y = 240;
    }

    void Cone_Filter(Mat &_VideoResize) // 锥桶滤波
    {
        // 定义黄色范围的HSV阈值
        int lower_hue = 25;
        int upper_hue = 70;
        cv::Scalar lower_yellow(lower_hue, 50, 50);
        cv::Scalar upper_yellow(upper_hue, 255, 255);

        // 将图像从BGR转换到HSV
        cv::Mat hsv_image;
        cv::cvtColor(_VideoResize, hsv_image, cv::COLOR_BGR2HSV);

        // 黄->白 其余黑
        cv::inRange(hsv_image, lower_yellow, upper_yellow, _ConeMask);
    }

    void findConeRegions(int *L_black, int *R_black) // 危险区找锥桶白色区域
    {
        cone_result_reset(); // 锥桶位置初始化

        // 查找轮廓
        vector<vector<Point>> contours;
        findContours(_ConeMask.clone(), contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE); // clone是必要的，因为findContours会修改源图像

        uint cone_counter = 0;
        int size = 0;
        int size_limit;

        results.clear(); // 上一张图像的结果清零

        // 遍历轮廓
        for (const auto &contour : contours)
        {
            // 获取每个轮廓的边界矩形
            Rect rect = boundingRect(contour);
            ConeResult result;
            result.height = rect.height;
            result.width = rect.width;

            result.left_up.x = xT(rect.x);
            result.left_up.y = yT(rect.y);

            result.right_up.x = xT(rect.x + rect.width);
            result.right_up.y = yT(rect.y);

            result.left_down.x = xT(rect.x);
            result.left_down.y = yT(rect.y + rect.height);

            result.right_down.x = xT(rect.x + rect.width);
            result.right_down.y = yT(rect.y + rect.height);

            if (result.right_up.y < 10 || result.right_down.y > 59)
                size_limit = 40;
            else
                size_limit = 60;

            // 去除小白点
            size = rect.width * rect.height;

            if (size < 40)
                continue;

            if (result.right_down.y <= nearly_result.right_down.y)
            {
                nearly_result = result;
            }
            cone_counter++;
        }

        // 找到锥桶
        if (nearly_result.right_down.y != 240)
        {
            results.push_back(nearly_result);
        }
        // 图像中没有任何锥桶
        // 初始化一个nearly_result的值 防止调用Img.results[0] 时 指针越界
        else
        {
            cone_result_reset();
            results.push_back(nearly_result);
        }
    }
#pragma endregion
#pragma region 功能函数
    int yT(int high)
    {
        return PHIGH - 1 - high;
    }
    int xT(int width)
    {
        return PWIDTH - 1 - width;
    }
#pragma endregion
};
