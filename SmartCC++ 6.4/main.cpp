#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <iostream>
#include <fstream>
#include "src/utils/json.hpp"
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <signal.h>
#include <csignal>
#include <unistd.h>
#include <chrono>
#include "include/MyUart.hpp"    //串口通信驱动
#include "ImageProcess.hpp"      //图像处理
#include "include/detection.hpp" //Paddle框架移动端部署
#include "common.hpp"            //通用函数

#include "include/Detection/bomb.hpp"
#include "include/Detection/rescue.hpp"
#include "include/Detection/ramp.hpp"

using namespace cv;
using namespace std;

static std::shared_ptr<Driver> driver = nullptr; // 初始化串口驱动
uint8_t temp = 0;
int steps = 0;                   // 记录图像帧数
shared_ptr<Detection> detection; // 目标检测类
ImageProcess Img;                // 图像识别类

BombDetection bombdetection;
RescueDetection rescuedetection;
RampDetection rampdetection;

void read_json() // 读取json文件
{
    nlohmann::json j; // 创建 json 对象
    ifstream jfile("../config.json");
    jfile >> j; // 以文件流形式s读取 json 文件、

#pragma region 元素表提取
    cout << "element_number:" << endl;
    int element_number = j["element_chart"].size();
    for (int i = 0; i < element_number; i++)
    {
        int member = j["element_chart"][i];
        cout << list_name[member] << " ";
        element_list.push_back(list_name[member]);
    }
    cout << endl;
#pragma endregion

    /******前瞻******/
    Anchor = j.at("Anchor_Now");
    Anchor_Now = j.at("Anchor_Now");
    Anchor_Bridge = j.at("Anchor_Bridge");
    Anchor_Blocks = j.at("Anchor_Blocks");
    Anchor_Roundabout = j.at("Anchor_Roundabout");
    cout << "Anchor:" << Anchor << endl;
    cout << "Anchor_Blocks:" << Anchor_Blocks << endl;
    /******前瞻******/

    /******存图******/
    erzhi_photo_flag = j.at("erzhi_photo_flag");
    cone_photo_flag = j.at("cone_photo_flag");
    yuan_photo_flag = j.at("yuan_photo_flag");
    image_AfterBuxian_flag = j.at("image_AfterBuxian_flag");
    image_resize_rgb = j.at("image_resize_rgb");
    BBoxImage_SaveFlag = j.at("BBoxImage_SaveFlag");
    note_flag = j.at("note_flag");

    cout << "erzhi_photo_flag:" << erzhi_photo_flag << endl;
    cout << "cone_photo_flag" << cone_photo_flag << endl;
    cout << "yuan_photo_flag:" << yuan_photo_flag << endl;
    cout << "image_AfterBuxian_flag:" << image_AfterBuxian_flag << endl;
    cout << "image_resize_rgb:" << image_resize_rgb << endl;
    cout << "BBoxImage_SaveFlag:" << BBoxImage_SaveFlag << endl;
    cout << "note_flag:" << note_flag << endl;

    /******存图******/

    detection = std::make_shared<Detection>(j.at("model_path"));
    cout << "成功加载模型:" << j.at("model_path") << endl;

    Img.debug_video = j.at("debug_video");
    if (Img.debug_video)
    {
        cout << "启用本地视频模拟" << endl;
        Img.video = j.at("video_path");
        cout << "加载视频路径:" << Img.video << endl;
    }

    /******置信度设置******/
    cout << "读取置信度阈值" << endl;
    const auto &thres_json = j.at("thresholds"); // 获取 "thresholds" 字段
    for (auto &el : thres_json.items())
    {
        detection->thresholds[el.key()] = el.value();
        cout << el.key() << ": " << el.value() << endl;
    }
    /******置信度设置******/

    /******模型参数******/
    NearestConeBeginDaoJiao = j.at("NearestConeBeginDaoJiao");
    cout << "开始打角锥桶位置:" << NearestConeBeginDaoJiao << endl;
    /******模型参数******/

    ramp_step = j.at("ramp_step");
    ramp_sec = j.at("ramp_sec");
    Ramp_point = j.at("Ramp_point");
}

void Detection_Thread()
{
    cout << "预测线程启用" << endl;
    thread thd_detection;
    thd_detection = thread(&Detection::inference, detection);
    cout << "预测线程调用成功" << endl;
    if (thd_detection.joinable())
    {
        thd_detection.detach();
    }
    cout << "预测线程加入成功" << endl;
}

void Recive_Thread()
{
    cout << "通讯线程启用" << endl;
    thread thd_recive(&Driver::receive_runner, driver.get());
    cout << "通讯线程调用成功" << endl;
    if (thd_recive.joinable())
    {
        thd_recive.detach();
    }
    cout << "通讯线程加入成功" << endl;
}

int main()
{
    element_list.clear(); // 元素表清除
    read_json();          // 读取json文件
    Gram_init();          // 元素表初始化
    make_dir();           // 创建文件夹,用于存图

#pragma region 串口初始化
    driver = make_shared<Driver>("/dev/ttyUSB0", BaudRate::BAUD_115200);
    if (driver == nullptr)
    {
        cout << "Create Uart-Driver Error!" << std::endl;
        return -1;
    }
    int ret = driver->open();
    if (ret != 0)
    {
        cout << "Uart Open failed!" << std::endl;
        return -1;
    }
#pragma endregion

#pragma region 摄像头设置
    VideoCapture cap;
    // 读取本地图像
    if (Img.debug_video)
        cap = VideoCapture(Img.video);
    // 读取摄像头图像
    else
        cap = VideoCapture("/dev/video0");
    camera_set(cap);
    cap.read(_Video);               // 摄像头读取图像
    unique_lock<mutex> lock1(mtx1); // 加锁保护frame变量
    _Frame = _Video.clone();        // 读取当前帧图像
    lock1.unlock();                 // 解锁
    cond.notify_one();              // 发送信号
#pragma endregion

#pragma region 启用多线程
    Detection_Thread(); // 启用模型线程
    Recive_Thread();    // 通信接受多线程
#pragma endregion

    // while(Key_press == 0) // 下位机按下发车键往下执行
    // {
    //     unique_lock<mutex> lock1(mtx1); // 加锁保护frame变量
    //     Key_press = Run_flag;
    //     cout << "---------------[等待按键发车]---------------" << endl;
    //     lock1.unlock();                 // 解锁
    //     cond.notify_one();              // 发送信号
    // }

    while (true)
    {
        // driver->recvdata(temp, 100);
        // cout << "串口接收:--------" << temp << endl;
        cap.read(_Video); // 摄像头读取图像

        unique_lock<mutex> lock1(mtx1); // 加锁保护frame变量
        _Frame = _Video.clone();        // 读取当前帧图像
        lock1.unlock();                 // 解锁
        cond.notify_one();              // 发送信号

#pragma region 传统赛道处理
        if (!_Video.empty())
        {

#pragma region 图像预处理
            if (bombdetection.ResizeBombimg == true)
                Tail_PhotoForDanger(_Video, _VideoTail); // 裁剪危险区图像
            else
                Tail_PhotoForTraditionalTrack(_Video, _VideoTail); // 裁剪常规赛道图像
            Resize_Photo(_VideoTail, _VideoResize);                // 修改图片为186*70
            OTSU_BinaryZation(_VideoResize, _VideoBinaryZation);   // 大津法二值化处理
            Photo2Array(ImageArray, _VideoBinaryZation);           // 图像转数组
#pragma endregion
            model_main.clear(); // 清除主要标志位容器
            model_main.push_back(Point(0, 0));
            model_main.clear();
            Airesult.size = 0;
            unique_lock<mutex> lock2(mtx2); // 加锁保护predictmember_tran变量
            Airesult = predictmember_tran;
            cout << "Airesult[0]获取中" << Airesult.type[0] << endl;
            cout << "Airesult[0]位置"
                 << "(" << Airesult.x_center[0] << "," << Airesult.y_center[0] << ")" << endl;
            predictmember_tran.size = 0;
            lock2.unlock();    // 解锁
            cond.notify_one(); // 发送信号

#pragma region 模型标志位使能
            if (Airesult.size > 0)
            {
                switch (element_number_list.back())
                {
                case 0: // 预测出危险区--bomb
                    for (int i = 0; i < Airesult.size; i++)
                    {
                        if (Airesult.type[i] == LABEL_BOMB && Airesult.y_center[i] < 68 && Airesult.x_center[i] < 93)
                        {
                            int j_point = 0;
                            for (int i = 0; i <= 60; i = i + 5)
                            {
                                if (ImageArray[i][93] == White)
                                {
                                    j_point++;
                                }
                            }

                            if (j_point > 10)
                            {
                                model_main.push_back(Point(Airesult.x_center[i], Airesult.y_center[i]));
                                bombdetection.BombEnable = true;
                                cout << "检测到了危险区" << endl;
                            }

                            break;
                        }
                    }
                    break;

                case 1: // 预测出救援区--evil--右转
                    for (int i = 0; i < Airesult.size; i++)
                    {
                        if (Airesult.type[i] == LABEL_EVIL && Airesult.y_center[i] < 65 && Airesult.x_center[i] < 93)
                        {
                            int j_point = 0;
                            for (int i = 0; i <= 60; i = i + 5)
                            {
                                if (ImageArray[i][93] == White)
                                {
                                    j_point++;
                                }
                            }

                            if (j_point > 10)
                            {
                                model_main.push_back(Point(Airesult.x_center[i], Airesult.y_center[i]));
                                rescuedetection.RescueEnable = true;
                                rescuedetection.Direction = 2;
                                cout << "检测到了evil" << endl;
                            }

                            break;
                        }
                    }
                    break;

                case 2: // 预测出救援区--thief--右转
                    for (int i = 0; i < Airesult.size; i++)
                    {
                        if (Airesult.type[i] == LABEL_THIEF && Airesult.y_center[i] < 65 && Airesult.x_center[i] < 93)
                        {
                            int j_point = 0;
                            for (int i = 0; i <= 60; i = i + 5)
                            {
                                if (ImageArray[i][93] == White)
                                {
                                    j_point++;
                                }
                            }

                            if (j_point > 10)
                            {
                                model_main.push_back(Point(Airesult.x_center[i], Airesult.y_center[i]));
                                rescuedetection.RescueEnable = true;
                                rescuedetection.Direction = 2;
                                cout << "检测到了thief" << endl;
                            }

                            break;
                        }
                    }
                    break;

                case 3: // 预测出救援区--patient--左转
                    for (int i = 0; i < Airesult.size; i++)
                    {
                        if (Airesult.type[i] == LABEL_PATIENT && Airesult.y_center[i] < 65 && Airesult.x_center[i] < 93)
                        {
                            int j_point = 0;
                            for (int i = 0; i <= 60; i = i + 5)
                            {
                                if (ImageArray[i][93] == White)
                                {
                                    j_point++;
                                }
                            }

                            if (j_point > 10)
                            {
                                model_main.push_back(Point(Airesult.x_center[i], Airesult.y_center[i]));
                                rescuedetection.RescueEnable = true;
                                rescuedetection.Direction = 1;
                                cout << "检测到了patient" << endl;
                            }

                            break;
                        }
                    }
                    break;

                case 4: // 预测出救援区--tumble--左转
                    for (int i = 0; i < Airesult.size; i++)
                    {
                        if (Airesult.type[i] == LABEL_TUMBLE && Airesult.y_center[i] < 65 && Airesult.x_center[i] < 93)
                        {
                            int j_point = 0;
                            for (int i = 0; i <= 60; i = i + 5)
                            {
                                if (ImageArray[i][93] == White)
                                {
                                    j_point++;
                                }
                            }

                            if (j_point > 10)
                            {
                                model_main.push_back(Point(Airesult.x_center[i], Airesult.y_center[i]));
                                rescuedetection.RescueEnable = true;
                                rescuedetection.Direction = 1;
                                cout << "检测到了tumble" << endl;
                            }

                            break;
                        }
                    }
                    break;

                case 6: // 预测出坡道
                    for (int i = 0; i < Airesult.size; i++)
                    {
                        if (Airesult.type[i] == LABEL_BRIDGE && Airesult.y_center[i] < Ramp_point && Airesult.x_center[i] < 93) // 预测出坡道
                        {
                            model_main.push_back(Point(Airesult.x_center[i], Airesult.y_center[i]));
                            rampdetection.RampEnable = true;
                            cout << "检测到了坡道" << endl;
                            break;
                        }
                    }
                    break;
                }
            }
#pragma endregion

#pragma region 模型状态机
            if (bombdetection.BombEnable == true || bombdetection.Slowrun == true) // 危险区
            {
                bombdetection.bomb_judge(); // 更新状态
            }

            if (rampdetection.RampEnable == true || RoadType == Ramp || RoadType == Ramp_fly) // 坡道
            {
                rampdetection.ramp_judge(); // 更新状态
            }

            if (rescuedetection.RescueEnable == true || RoadType == RescueHandle_L || RoadType == RescueHandle_R || rescuedetection.Slowrun == true)
            {
                cout << ImageArray[0][93] << endl;
                cout << ImageArray[10][93] << endl;
                cout << ImageArray[20][93] << endl;
                cout << ImageArray[25][93] << endl;
                cout << ImageArray[40][93] << endl;
                cout << ImageArray[50][93] << endl;
                
                rescuedetection.receiveFlag = 0;
                if (rescuedetection.RescueStep == 2)
                {
                    unique_lock<mutex> lock_recive(mtx1_recive);
                    cout << "等待停车完毕中!!!!!!!!!!!!!!!" << endl;
                    rescuedetection.receiveFlag = Rescue_finish_flag;
                    Rescue_finish_flag = 0;
                    lock_recive.unlock();     // 解锁
                    cond_recive.notify_one(); // 发送信号
                    if (rescuedetection.receiveFlag == 1)
                    {
                        Uart_rescueflag++;
                        cout << "Uart_rescueflag:" << Uart_rescueflag << endl;
                        cout << "接受到了信息___________________________________________" << endl;
                    }
                }
                // if (rescuedetection.RescueStep == 3)
                // {
                //     driver->clean_inputBuffer();
                // }
                rescuedetection.rescue_judge(); // 更新状态
            }

            if (rampdetection.RampEnable == true)
            {
                rampdetection.ramp_judge();
            }
#pragma endregion

#pragma region 控制策略
            cout << "前瞻为" << Anchor << endl;
            cout << "这是第" << steps << "张图片" << endl;
            switch (RoadType)
            {
            case BaseHandle:
                TraditionalTrack_Process();
                cout << "err" << ErrArray[Anchor] << endl;
                _StateNow = Judge_TrackState();
                switch (_StateNow)
                {
                case BaseHandle:
                {
                    if (abs(ErrArray[Anchor]) < 25)
                    {
                        SL_Variance = 0;
                        SR_Variance = 0;
                        wwlVariance_Calculation(30, 60);
                        if (SR_Variance < 10000 && SL_Variance < 10000)
                        {
                            if (Straight_Type == 1)
                            {
                                SL_count++;

                                if (SL_count >= 4)
                                {
                                    SL_count = 4;
                                    driver->carControl(BaseHandle_speedup, ErrArray[Anchor]);
                                }
                                else
                                {
                                    driver->carControl(BaseHandle, ErrArray[Anchor]);
                                }
                            }

                            else
                            {
                                driver->carControl(BaseHandle, ErrArray[Anchor]);
                            }

                            break;
                        }
                        else
                        {
                            SL_count = 0;
                            driver->carControl(BaseHandle_down, ErrArray[Anchor]);
                            break;
                        }
                    }
                    else
                    {
                        SL_count = 0;
                        driver->carControl(BaseHandle_wan, ErrArray[Anchor]);
                        break;
                    }
                }
                    driver->carControl((signed short)BaseHandle, (signed short)ErrArray[Anchor]);
                    break;

                case BaseHandle_speedup:
                    driver->carControl((signed short)BaseHandle_speedup, (signed short)ErrArray[Anchor]);
                    break;

                case BigRCurve:
                    driver->carControl((signed short)BigRCurve, (signed short)ErrArray[Anchor]);
                    break;

                case RuHuan:
                    driver->carControl((signed short)RuHuan, (signed short)ErrArray[Anchor_Roundabout]);
                    break;

                case HuanZhong:
                    driver->carControl((signed short)HuanZhong, (signed short)ErrArray[Anchor_Roundabout]);
                    break;

                case ChuHuan:
                    driver->carControl((signed short)ChuHuan, (signed short)ErrArray[Anchor_Roundabout]);
                    break;

                case ZebraCrossing:
                    driver->carControl((signed short)ZebraCrossing, (signed short)ErrArray[Anchor]);
                    Island_State = 0;
                    Island_direction_flag = 0;
                    Bottomline_flag = 1;
                    Roadblock_flag = 0;
                    break;

                case Stop:
                    driver->carControl((signed short)Stop, (signed short)ErrArray[Anchor]);
                    Island_State = 0;
                    Island_direction_flag = 0;
                    Bottomline_flag = 1;
                    Roadblock_flag = 0;
                    break;
                }
                break;

            case DangerScene:
                bombdetection.bomb_plan();
                driver->carControl((signed short)DangerScene, (signed short)ErrArray[Anchor]);
                break;

            case RescueScene:
                rescuedetection.rescue_plan();
                driver->carControl((signed short)RescueScene, (signed short)ErrArray[Anchor]);
                break;

            case RescueHandle_L:
                driver->carControl((signed short)RescueHandle_L, (signed short)ErrArray[Anchor]);
                break;

            case RescueHandle_R:
                driver->carControl((signed short)RescueHandle_R, (signed short)ErrArray[Anchor]);
                break;

            case Ramp:
                rampdetection.ramp_plan();
                // driver->carControl((signed short)Ramp, (signed short)ErrArray[Anchor]);
                driver->carControl((signed short)Ramp, 0);
                break;

            case Ramp_fly:
                rampdetection.ramp_plan();
                // driver->carControl((signed short)Ramp_fly, (signed short)ErrArray[Anchor]);
                driver->carControl((signed short)Ramp_fly, 0);
                break;

            default:
                TraditionalTrack_Process();
                driver->carControl((signed short)BaseHandle, (signed short)ErrArray[Anchor]);
                break;
            }
#pragma endregion

#pragma region 保存图像
            if (image_resize_rgb) // 保存186*70的彩图
            {
                strcpy(Path_all, Path_resize_rgb);
                sprintf(Path_save, "/%d.jpg", steps);
                strcat(Path_all, Path_save);
                imwrite(Path_all, _VideoResize);
            }
            if (erzhi_photo_flag) // 保存二值化图
            {
                string erzhiPath = "../photo/erzhi_photo/" + to_string(steps) + ".bmp";
                imwrite(erzhiPath, _VideoBinaryZation);
                // strcpy(Path_all, Path_erzhi);
                // sprintf(Path_save, "/%d.bmp", steps);
                // strcat(Path_all, Path_save);
                // imwrite(Path_all, _VideoBinaryZation);
            }
            if (yuan_photo_flag) // 保存原图
            {
                strcpy(Path_all, Path_yuan);
                sprintf(Path_save, "/%d.jpg", steps);
                strcat(Path_all, Path_save);
                imwrite(Path_all, _Video);
            }
            if (image_AfterBuxian_flag) // 保存补线后图像
            {
                // Get_FinalImageArray();
                // TArray2Mat();
                ImgVisul(ImageArray);                      // 边线可视化(上色)
                Array2Mat(ImageArray, _ImageAfterBuxian);  // 数组转图像
                strcpy(Path_all, Path_AfterBuxian);
                sprintf(Path_save, "/%d.jpg", steps);
                strcat(Path_all, Path_save);
                imwrite(Path_all, _ImageAfterBuxian);
            }
            if(note_flag)   // debug 信息记录
            {
                string txtPath = "../photo/note/" + to_string(steps) + ".txt";
                ofstream f(txtPath, std::ios::out | std::ios::binary);
                f.write(note_txt.c_str(), note_txt.size());
                f.close();
                note_txt.clear();
            }

            // if (Img.degbug_buxian)
            // {
            //     // Img.drawCone();
            //     // Img.ImageSave(BlocksScene, _VideoResize, _VideoBinaryZation,
            //     //                  L_black, R_black, LCenter, steps);
            //     // Img.ImageWindows(BlocksScene, _VideoResize, _VideoBinaryZation,
            //     //                  L_black, R_black, LCenter);
            // }

#pragma endregion
        }
        else
        {
            cout << "无图像" << endl;
        }
        steps++;
#pragma endregion
    }
    return 0;
}
