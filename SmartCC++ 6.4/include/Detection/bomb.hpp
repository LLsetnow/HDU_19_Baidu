#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <sys/stat.h>
#include <sys/types.h>
#include <cstdio>
#include <time.h>
#include <iostream>
#include <vector>
#include "../ImageProcess.hpp"

using namespace cv;
using namespace std;

class BombDetection
{
public:
    bool BombEnable = false; // 危险区使能标志
    bool receiveFlag = 0; 
    bool Slowrun = false;   
    bool ResizeBombimg = false; 
    char BombStep = None;
    int flag_bomb = 0;
    uint8_t overpoint = 0; 
    uint8_t overpoint_str = 0; 
    uint8_t over_sec = 0; 

    void bomb_reset()
    {
        BombEnable = false;
        RoadType = BaseHandle;
        BombStep = None; 
        flag_bomb = 0; 
        counterSession = 0;   // 图像场次计数器
        counterRec = 0;       // 标志检测计数器
        receiveFlag = 0; 
        Slowrun = false ;
        ResizeBombimg = false;
        over_sec = 0 ; 
        overpoint = 0 ;
        overpoint_str = 0 ;
    }

    void bomb_judge()
    {
        cout<<" 炸弹的y坐标: "<<model_main[0].y << endl ;
        cout << "此时危险区阶段为" << (int)BombStep << endl;
        cout << "危险区帧计数" << flag_bomb << endl;

        if(BombEnable == true && BombStep == None  && Airesult.size > 0 ) // 炸弹帧数累计
        {
            counterRec++;
            cout<<"危险区帧数是"<< counterRec <<endl;
            BombEnable = false ;
        }

        if(BombStep == None && counterRec >= 2) // 炸弹标志计数器触发
        {
            counterRec = 0;
            BombStep = Enable;
            RoadType = DangerScene;
            Slowrun = true ;
            cout<<"危险区标志位确定"<<endl;
        }

        if(BombStep == Enable)
        {
            flag_bomb = 1000;
            ResizeBombimg = true;
            BombStep = Enter;
        }

        if(BombStep == Enter)  
        {
            //此时正式进入危险区: 图像拉线，避开锥桶
            All_init();
            Mid_Horizontal_line();       
            Cone_Filter(_VideoResize);                                              // 锥桶图像
            findConeRegions(L_black, R_black);                                      // 寻找锥桶
            find_block(L_black, R_black);                                           // 找路障
            flag_bomb--;
            if(flag_bomb == 0)
                BombStep = Over;
            cout << "目前处于危险区的Enter目前处于危险区的Enter目前处于危险区的Enter目前处于危险区的Enter" << endl;
            
            // 图像保存
            if(cone_photo_flag)
            {
                
                drawCone();
                // show_buxian(L_black, R_black, LCenter);
                // ImageSave(_VideoResize, _VideoBinaryZation, L_black, R_black, LCenter);
                string imgPath = "../photo/cone_photo/" + to_string(steps) + ".jpg";
                cout << "锥桶图像保存至" << imgPath << endl;
                imwrite(imgPath, _ConeMaskRGB);
            }
        }

        if(BombStep == Over)
        {
            bomb_reset();
            element_number_list.pop_back();
        }
    }

    void bomb_plan()
    {
        All_init();
        Mid_Horizontal_line();                                               // 扫中线
        Bezier_Curve(L_black, R_black, LCenter);                             // 贝塞尔曲线计算
        Get_err();                                                           // 得到中线误差

        cout << "模型区简化扫线" << endl;
    }

private:
    enum BombStep
    {
        None = 0, // 未触发
        Enable,   // 帧数累计
        Enter,    // 开始驶入
        Over ,
    };
    uint16_t counterSession = 0;   // 图像场次计数器
    uint16_t counterRec = 0;        // 标志检测计数器

    #pragma region 图像变量
    Mat _ConeMask;                              // 锥桶图像
    Mat _ConeMaskRGB;                           // 锥桶彩色图像
    Mat _VideoRGB;                              // 二值化彩色图像
    vector<ConeResult> results;                 // 锥桶寻找结果（翻转后）
    ConeResult nearly_result;                   // 记录最近的锥桶
    #pragma endregion
    #pragma region 图像处理
    void cone_result_reset()// 锥桶数据初始化       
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

    void Cone_Filter(Mat& _VideoResize) // 锥桶滤波
    {
        // 定义黄色范围的HSV阈值
        int lower_hue = 25;
        int upper_hue = 70;
        cv::Scalar lower_yellow(lower_hue, 50, 50);
        cv::Scalar upper_yellow(upper_hue, 255, 255);

        // 检查输入图像是否为空
        if (_VideoResize.empty()) {
            std::cerr << "Error: _VideoResize is empty!" << std::endl;
            return;
        }

        // 将图像从BGR转换到HSV
        cv::Mat hsv_image;
        cv::cvtColor(_VideoResize, hsv_image, cv::COLOR_BGR2HSV);

        // 黄->白 其余黑
        cv::inRange(hsv_image, lower_yellow, upper_yellow, _ConeMask);
    }

    void findConeRegions(int* L_black, int* R_black) // 危险区找锥桶白色区域
    {
        cone_result_reset();   //锥桶位置初始化

        // 查找轮廓
        vector<vector<Point>> contours;
        findContours(_ConeMask.clone(), contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE); // clone是必要的，因为findContours会修改源图像

        uint cone_counter = 0;
        int size = 0;
        int size_limit;

        results.clear();                // 上一张图像的结果清零

        // 遍历轮廓
        for (const auto& contour : contours) 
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

            if (result.right_up.y < 10 || result.right_down.y > 59)  size_limit = 40;
            else size_limit = 60;

            // 去除小白点
            size = rect.width * rect.height;

            if (size < size_limit || result.left_up.x + 10 < R_black[result.left_up.y] || result.right_up.x - 10 > L_black[result.right_up.y])
                continue;

            if (result.right_down.y <= nearly_result.right_down.y)
            {
                nearly_result = result;
            }
            cone_counter++;
        }

        // 找到锥桶
        if(nearly_result.right_down.y != 240)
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

    void find_block(int* L_black, int* R_black) // 找路障
    {
        ConeResult result;
        int i;
        int flag_left_down = 0;          // 下点标志位
        int flag_left_up = 0;            // 上点标志位
        int flag_left = 0;               // 左边标志

        int flag_right_down = 0;          // 下点标志位
        int flag_right_up = 0;            // 上点标志位
        int flag_right = 0;               // 右边标志

        int side_sp = 10;               // 拐点跨度


        // 遍历左右边线
        for (i = 1; i < PHIGH - 3; i++)
        {
            char buffer[100];
            sprintf(buffer, "左边线：[%d][%d] 右边线：[%d][%d]\n", i, L_black[i], i, R_black[i]);
            note_txt += buffer;

            // 左下
            if (L_black[i - 1] - L_black[i + 2] > side_sp && flag_left_down == 0)
            {
                flag_left_down = 1;
                flag_left = 1;
                result.right_down.x = L_black[i + 2];
                result.right_down.y = i + 2;
                note_txt += "左下拐点跨度为" + to_string(L_black[i - 1] - L_black[i + 2]) + "\n";
            }
            // 左上
            if (L_black[i + 2] - L_black[i - 1] > side_sp && flag_left_up == 0)
            {
                flag_left_up = 1;
                flag_left = 1;
                result.right_up.x = L_black[i - 1];
                result.right_up.y = i - 1;
                note_txt += "左上拐点跨度为" + to_string(L_black[i + 2] - L_black[i - 1]) + "\n";
            }

            // 右下
            if (R_black[i + 2] - R_black[i - 1] > side_sp && flag_right_down == 0)
            {
                flag_right_down = 1;
                flag_right = 1;
                result.left_down.x = R_black[i + 2];
                result.left_down.y = i + 2;
                note_txt += "右下拐点跨度为" + to_string(R_black[i + 2] - R_black[i - 1]) + "\n";
            }
            // 右上
            if (R_black[i - 1] - R_black[i + 2] > side_sp && flag_right_up == 0)
            {
                flag_right_up = 1;
                flag_right = 1;
                result.left_up.x = R_black[i - 1];
                result.left_up.y = i - 1;
                note_txt += "右下拐点跨度为" + to_string(R_black[i - 1] - R_black[i + 2]) + "\n";
            }

        }

        // 逻辑关系判断
        if (flag_left_down && flag_left_up)
        {
            flag_right = 0;
        }
        if (flag_right_down && flag_right_up)
        {
            flag_left = 0;
        }

        // 左边有路障
        if (flag_left)
        {
            result.width = L_black[result.right_down.y] - result.right_down.x;
            // 上 + 下
            if (flag_left_down && flag_left_up)
            {
                result.height = result.right_up.y - result.right_down.y;
                result.width = L_black[result.right_up.y + 1] - result.right_up.x;
                note_txt += "左路障 上 + 下\n";
            }
            // 下
            else if (flag_left_down)
            {
                result.right_up.y = PHIGH - 1;
                result.right_up.x = L_black[result.right_up.y];
                result.height = result.right_up.y - result.right_down.y;
                note_txt += "左路障 下\n";
            }
            // 上
            else
            {
                result.right_down.y = 0;
                result.right_down.x = L_black[result.right_down.y];
                result.height = result.right_up.y - result.right_down.y;
                note_txt += "左路障 上\n";
                flag_bomb = 5;
            }
            result.left_down.y = result.right_down.y;
            result.left_down.x = result.right_down.x + result.width;
            result.left_up.y = result.right_up.y;
            result.left_up.x = result.right_up.x + result.width;

            // 未找到锥桶
            if (results[0].right_down.y == 240)
            {
                results[0] = result;
                note_txt += "没有锥桶 进行路障补线\n";
            }
        }

        // 右边有路障
        if (flag_right)
        {
            result.width = R_black[result.left_down.y] - result.left_down.x;
            // 上 + 下
            if (flag_right_down && flag_right_up)
            {
                result.height = result.left_up.y - result.left_down.y;
                result.width = R_black[result.left_up.y + 1] - result.left_up.x;
                note_txt += "右路障 上 + 下\n";
            }
            // 下
            else if (flag_right_down)
            {
                result.left_up.y = PHIGH - 1;
                result.left_up.x = R_black[result.left_up.y];
                result.height = result.left_up.y - result.left_down.y;
                note_txt += "右路障 下\n";
            }
            // 上
            else
            {
                result.left_down.y = 0;
                result.left_down.x = R_black[result.left_down.y];
                result.height = result.left_up.y - result.left_down.y;
                note_txt += "右路障 上\n";

                flag_bomb = 5;

            }
            result.right_down.y = result.left_down.y;
            result.right_down.x = result.left_down.x + result.width;
            result.right_up.y = result.left_up.y;
            result.right_up.x = result.left_up.x + result.width;

            // 未找到锥桶
            if (results[0].right_down.y == 240)
            {
                results[0] = result;
                note_txt += "没有锥桶 进行路障补线\n";
            }
        }
    }

    void Bezier_Curve(int* L_black, int* R_black, int* LCenter) // 设置控制点并计算贝塞尔曲线
    {
        // 没有锥桶或路障
        if(results[0].right_down.y == 240) return;

        // 为锥桶设置补线点
        int down_sp = 15;
        int side_sp = 7;
        int up_sp = 10;
        for (int i = 0; i < results.size(); i++)
        {
            // 为路障设置补线点
            if (i + 1 == (int)results.size())
            {
                int down_sp = 2;
                int side_sp = 15;
                int up_sp = 10;
            }
            ConeResult result = results[i];
            vector<cv::Point> controlPoints(4);
            // 图像右半边
            if (result.left_down.x < LCenter[result.left_up.y]) {

                int y0 = LIMIT(result.right_down.y - down_sp, 0, 69);
                int x1 = result.left_down.x + side_sp;
                int y1 = result.left_down.y;
                int y2 = result.left_up.y;
                int y3 = LIMIT(result.right_up.y + up_sp, 0, 69);

                controlPoints[0] = limitPoint(R_black[y0], y0);
                controlPoints[1] = limitPoint(x1, y1);
                controlPoints[2] = limitPoint(x1, y2);
                // controlPoints[3] = limitPoint(R_black[y3], y3);
                controlPoints[3] = limitPoint(x1, 69);
            }
            // 图像左半边
            else {

                int y0 = LIMIT(result.right_down.y - down_sp, 0, 69);
                int x1 = result.right_down.x - side_sp;
                int y1 = result.right_down.y;
                int y2 = result.right_down.y;
                int y3 = LIMIT(result.right_up.y + up_sp, 0, 69);

                controlPoints[0] = limitPoint(L_black[y0], y0);
                controlPoints[1] = limitPoint(x1, y1);
                controlPoints[2] = limitPoint(x1, y2);
                // controlPoints[3] = limitPoint(L_black[y3], y3);
                controlPoints[3] = limitPoint(x1, 69);

            }

            vector<cv::Point> bezierCurvePoints = calculateBezierCurve(controlPoints);
            // 将曲线点赋值给相应的数组
            for (auto& point : bezierCurvePoints) {
                int y = point.y;
                if (y >= 0 && y < 70) {
                    if (result.left_down.x < LCenter[result.left_up.y]) {
                        R_black[y] = point.x;
                    }
                    else {
                        L_black[y] = point.x;
                    }
                }
            }
            find_center(L_black, R_black, LCenter);
        }
    }
    
    #pragma endregion 
    #pragma region 功能函数
    void find_center(int* L_black, int* R_black, int* LCenter) // 计算中线
    {
        int i;
        int flag_block = 0;
        int block_y = 0;
        for (i = 0; i < PHIGH; i++)
        {
            LCenter[i] = (L_black[i] + R_black[i]) / 2;
        }

    }
    
    vector<cv::Point> calculateBezierCurve(const vector<cv::Point>& controlPoints) // 贝塞尔曲线 + 插值补充缺少的坐标点
    {
        vector<cv::Point> curvePoints;
        map<int, int> yToX; // 用来确保每个整数y值都有对应的x值

        // 初始化控制点
        const auto& p0 = controlPoints[0];
        const auto& p1 = controlPoints[1];
        const auto& p2 = controlPoints[2];
        const auto& p3 = controlPoints[3];

        double t = 0.0;
        double dt = 0.1; // 0.1精度足够越30格高度的贝塞尔计算
        int lastY = round(p0.y);

        // 初步计算曲线点
        while (t <= 1.0) {
            double x = pow(1 - t, 3) * p0.x +
                3 * pow(1 - t, 2) * t * p1.x +
                3 * (1 - t) * pow(t, 2) * p2.x +
                pow(t, 3) * p3.x;
            double y = pow(1 - t, 3) * p0.y +
                3 * pow(1 - t, 2) * t * p1.y +
                3 * (1 - t) * pow(t, 2) * p2.y +
                pow(t, 3) * p3.y;

            int roundedY = round(y);
            int roundedX = round(x);

            // 只存储第一次达到该 y 值的 x
            if (yToX.find(roundedY) == yToX.end()) {
                yToX[roundedY] = roundedX;
            }
            // 更新 t
            t += dt;
        }
        // 确保填充所有 y 值
        int minY = min(p0.y, p3.y);
        int maxY = max(p0.y, p3.y);
        for (int y = minY; y <= maxY; ++y) 
        {
            if (yToX.find(y) == yToX.end()) {
                // 对于缺失的 y值，执行线性插值
                    auto it = yToX.lower_bound(y);
                if (it == yToX.begin()) {
                    // 如果 y 值小于所有已知点的 y，直接取最小点
                    yToX[y] = it->second;
                }
                else if (it == yToX.end()) {
                    // 如果 y 值大于所有已知点的 y，直接取最大点
                    yToX[y] = prev(it)->second;
                }
                else {
                    auto high = it;
                    auto low = prev(it);
                    // 执行线性插值
                    double dy = high->first - low->first;
                    double dx = high->second - low->second;
                    double ratio = (y - low->first) / dy;
                    int interpolatedX = round(low->second + ratio * dx);
                    yToX[y] = interpolatedX;
                }
            }
        }
        // 将map中的点添加到曲线点集
        for (const auto& kv : yToX) {
            curvePoints.emplace_back(kv.second, kv.first);
        }

        return curvePoints;
    }
    
    // vector<cv::Point> calculateBezierCurve(const vector<cv::Point>& controlPoints) // 贝塞尔曲线计算函数
    // {
    //     vector<cv::Point> curvePoints;
    //     for (double t = 0; t <= 1; t += 0.001) {  // 精度为0.001
    //         double x = pow(1 - t, 3) * controlPoints[0].x +
    //             3 * pow(1 - t, 2) * t * controlPoints[1].x +
    //             3 * (1 - t) * pow(t, 2) * controlPoints[2].x +
    //             pow(t, 3) * controlPoints[3].x;
    //         double y = pow(1 - t, 3) * controlPoints[0].y +
    //             3 * pow(1 - t, 2) * t * controlPoints[1].y +
    //             3 * (1 - t) * pow(t, 2) * controlPoints[2].y +
    //             pow(t, 3) * controlPoints[3].y;
    //         curvePoints.push_back(cv::Point(round(x), round(y)));
    //     }
    //     return curvePoints;
    // }
    
    cv::Point limitPoint(int x, int y) // 限制点坐标
    {
        // 限制x坐标在0到185之间
        x = max(0, min(x, 185));
        // 限制y坐标在0到69之间
        y = max(0, min(y, 69));
        return cv::Point(x, y);
    }

    int yT(int high)
    {
        return PHIGH - 1 - high;
    }
    int xT(int width)
    {
        return PWIDTH - 1 - width;
    }

    #pragma endregion
    #pragma region 可视化
    // 图像 img 上为检测到的每个对象绘制边界框和标签
    void drawCone()
    {

        // 检查输入图像是否为空
        if (_ConeMask.empty()) {
            std::cerr << "Error: _ConeMask is empty!" << std::endl;
            return;
        }

        cv::cvtColor(_ConeMask, _ConeMaskRGB, cv::COLOR_GRAY2BGR); // 灰度->RGB
        for (int i = 0; i < results.size(); i++)
        {
            ConeResult result = results[i];

            cv::Rect rect(xT(result.left_up.x), yT(result.left_up.y), result.width, result.height);
            cv::rectangle(_ConeMaskRGB, rect, cv::Scalar(0, 250, 250), 0.5);
        }
    }
    // 图像打印到窗口
    void ImageWindows(roadType roadType, Mat& _VideoResize, Mat& _VideoBinaryZation, int* L_black, int* R_black, int* LCenter) {

        Mat _VideoCombine;     // 锥桶+赛道二值化图
        // 障碍区
        if (roadType == DangerScene) {

            cv::Mat mask_inv;
            cv::bitwise_not(_ConeMask, mask_inv);  // 对掩模取反
            cv::bitwise_and(_VideoBinaryZation, _VideoBinaryZation, _VideoCombine, mask_inv);
        }
        // 停车区
        if (roadType == DangerScene || roadType == RescueScene) {

            cv::bitwise_or(_VideoBinaryZation, _ConeMask, _VideoCombine);
        }

        Mat _VideoMerged1;
        Mat _VideoMerged2;
        cv::cvtColor(_VideoCombine, _VideoRGB, cv::COLOR_GRAY2BGR); // 灰度->RGB
        show_buxian(L_black, R_black, LCenter);                      // 补线结果可视化
        vconcat(_ConeMaskRGB, _VideoRGB, _VideoMerged1); // 锥桶 + (锥+赛道)
        vconcat(_VideoResize, _VideoMerged1, _VideoMerged2); // 彩图 + 锥桶 + (锥+赛道)
        imshow("Image", _VideoMerged2);
    }
    // 图像保存
    void ImageSave(Mat& _VideoResize, Mat& _VideoBinaryZation, int* L_black, int* R_black, int* LCenter){

        Mat _VideoCombine;     // 锥桶+赛道二值化图
        cv::Mat mask_inv;

        // 检查输入图像是否为空
        if (_ConeMask.empty()) {
            std::cerr << "Error: 图像保存时 _ConeMask 为空" << std::endl;
            return;
        }

        cv::bitwise_not(_ConeMask, mask_inv);  // 对掩模取反
        cv::bitwise_and(_VideoBinaryZation, _VideoBinaryZation, _VideoCombine, mask_inv);

        // 障碍区
        // if (roadType == DangerScene) {

        //     cv::Mat mask_inv;
        //     cv::bitwise_not(_ConeMask, mask_inv);  // 对掩模取反
        //     cv::bitwise_and(_VideoBinaryZation, _VideoBinaryZation, _VideoCombine, mask_inv);
        // }
        // 停车区
        // if (roadType == DangerScene || roadType == RescueScene) {

        //     cv::bitwise_or(_VideoBinaryZation, _ConeMask, _VideoCombine);
        // }

        Mat _VideoMerged1;
        Mat _VideoMerged2;
        cv::cvtColor(_VideoCombine, _VideoRGB, cv::COLOR_GRAY2BGR); // 灰度->RGB
        show_buxian(L_black, R_black, LCenter);                      // 补线结果可视化
        vconcat(_ConeMaskRGB, _VideoRGB, _VideoMerged1); // 锥桶 + (锥+赛道)
        vconcat(_VideoResize, _VideoMerged1, _VideoMerged2); // 彩图 + 锥桶 + (锥+赛道)

        // string filename = "../photo/cone_buxian/" + to_string(steps) + ".jpg";
        // imwrite(filename, _VideoMerged2);
        
        // 存图
        string folder_path = "../photo/cone_photo/";
        string name = ".jpg";
        static int counter = 0;
        counter++;
        name = folder_path + to_string(counter) + ".jpg";
        cout << "保存锥桶图像:" << name << endl;
        imwrite(name, _VideoMerged2);
    }

    // 补线结果打印到二值化图像
    void show_buxian(int* L_black, int* R_black, int* LCenter) {
        for (int i = 0; i < PHIGH; i++) {
            // 确保索引在图像的有效范围内
            if (L_black[i] < _VideoRGB.cols && R_black[i] < _VideoRGB.cols && LCenter[i] < _VideoRGB.cols && i < _VideoRGB.rows) {
                // 将左边的黑线赋值为红色
                _VideoRGB.at<cv::Vec3b>(yT(i), xT(L_black[i])) = cv::Vec3b(0, 0, 255); // 红色 (在OpenCV中颜色顺序是BGR)

                // 将右边的黑线赋值为蓝色
                _VideoRGB.at<cv::Vec3b>(yT(i), xT(R_black[i])) = cv::Vec3b(255, 0, 0); // 蓝色

                // 将中心线赋值为绿色
                _VideoRGB.at<cv::Vec3b>(yT(i), xT(LCenter[i])) = cv::Vec3b(0, 255, 0); // 绿色
            }
        }
        // 前瞻
        _VideoRGB.at<cv::Vec3b>(yT(38), xT(LCenter[38])) = cv::Vec3b(247, 43, 113); // 紫色

    }
    #pragma endregion 
};
