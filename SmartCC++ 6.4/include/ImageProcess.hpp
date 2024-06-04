#ifndef IMAGE_PROCESS_H
#define IMAGE_PROCESS_H

#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <sys/stat.h>
#include <sys/types.h>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <iostream>
#include <fstream>
#include <dirent.h>
#include <unistd.h>
#include "common.hpp"
#include <vector>

using namespace cv;
using namespace std;

#define PWIDTH 186
#define PHIGH 70

class ImageProcess
{
public:
    int debug_video;                            // 读取本地图片
    string video = "../res/samples/sample.mp4";


};

extern mutex mtx1,mtx2,mtx3,mtx4;
extern mutex mtx1_recive,mtx2_recive;
extern condition_variable cond,cond_recive; // 条件变量，用于线程同步
extern Mat _Frame, _Frame1;


//速度策略
extern int SL_count;
extern int Straight_Line_Counter;
extern double k_Center;
extern int Straight_Type;
extern int SL_Variance, SR_Variance;

//通讯变量
extern uint8_t Rescue_finish_flag;
extern uint8_t Reset_flag;
extern signed short recive_speed;
extern uint8_t Run_flag;
extern uint8_t Key_press;

//救援区变量
extern int Uart_rescueflag;
extern int NearestConeBeginDaoJiao;

//坡道帧数
extern int ramp_step;
extern int ramp_sec;
extern uint8_t Ramp_point;

//模型部分
extern vector<Point> model_main;
extern vector<string> element_list;
extern vector<int> element_number_list;
extern string list_name[7];
extern struct predictlist Airesult ;
extern struct predictlist predictmember_tran;

struct  predictlist
{
    int size = 0; // 预测目标数量
    int type[50] = {-1}; // 预测类别
    float score[50] = {-1};
    int x_center[50] = {-1};
    int y_center[50] = {-1};
} ;



/**************************图像预处理变量以及函数****************************/
extern Mat _Video;
extern Mat _VideoTail;
extern Mat _VideoResize;
extern Mat _VideoBinaryZation;
extern Mat _ImageAfterBuxian;

void Tail_PhotoForTraditionalTrack(Mat &_Video, Mat &_VideoTail);
void Tail_PhotoForDanger(Mat &_Video, Mat &_VideoTail);
void Resize_Photo(Mat &_Video, Mat &_VideoResize);
void OTSU_BinaryZation(Mat &_VideoResize, Mat &_VideoBinaryZation);
void Photo2Array(int ImageArray[][PWIDTH], Mat &_VideoBinaryZation);
void camera_set(VideoCapture cap);
/**************************图像预处理变量以及函数****************************/


/**************************存图变量以及函数****************************/
enum color
{
    black,
    white,
    blue,
    green,
    red,
    orange
};

extern int steps;                                   // 记录图像帧数
extern int yuan_photo_flag;                         // 原图图像录制
extern int erzhi_photo_flag;                        // 二值化图像录制
extern int cone_photo_flag;                         // 锥桶滤波图像录制
extern int image_AfterBuxian_flag;                  // 补线图像录制
extern int image_resize_rgb;                        // 裁剪图像录制
extern int BBoxImage_SaveFlag;                      // 模型识别框录制
extern int note_flag;                               // debug信息记录
extern string note_txt;                             // debug信息内容
extern char Path_save[100];
extern char Path_all[100];
extern char Path_erzhi[100];                         // 二值化图像
extern char Path_yuan[100];                          // 原图
extern char Path_AfterBuxian[100];                   // 补线后图像
extern char Path_resize_rgb[100];                    // 186*70 RGB图
extern unsigned char FinalImageArray[PHIGH][PWIDTH]; // 补线后的二维数组

void make_dir();                                    // 创建存图文件夹
void delete_directory(const char* dir_path);        // 删除文件夹及其内容
void ImgVisul(int imgArray[][PWIDTH]);              // 边线可视化(上色)
void Array2Mat(int imgArray[][PWIDTH], Mat& img);   // 数组转图像
void Get_FinalImageArray(); // 得到补线后的二维数组
void TArray2Mat();          // 二维数组转Mat类型
void savePicture(Mat &image, string folder_path); // 保存图像
/**************************存图变量以及函数****************************/

/*******************************************************传统图像变量以及函数*****************************************************/
#define White 1
#define Black 0
#define Image_H 70
#define Image_W 186

extern int ImageArray[PHIGH][PWIDTH]; // 创建一个 int 类型的二维数组
extern int Anchor;                    // 赛道锚点
extern int Anchor_Now;
extern int Anchor_Blocks;
extern int Anchor_Bridge;
extern int AnchorError;               // 锚点处偏差
extern int Anchor_Roundabout;
extern int ErrArray[100]; 
extern int LastErrArray[100];
extern int Length;
extern int OutRoadFlag;
extern int Up_missline;
extern int Island_State;
extern int Island_direction_flag;
extern int Bottomline_flag;
extern int LCenter[100];
extern int Zebra_flag;
extern int Ramp_flag;
extern int Roadblock_flag;
extern signed short _StateNow;
extern signed short AIstateReceive;
extern int L_Variance;
extern int R_Variance;
extern int L_black[100];
extern int R_black[100];
extern int Small_curvature_curve_flag;
extern char RoadType;

int Prevent_Overflow(int Num);                                                                                        // 防数组溢出函数
void Least_square_method(int Start, int End, char Direction);                                                         // 最小二乘法拟合直线斜率
void All_init();                                                                                                      // 初始化函数
void Mid_Horizontal_line();                                                                                           // 水平扫线
int Get_Longest_column();                                                                                             // 得到最长白列
void Mid_Vertical_line();                                                                                             // 最长白列垂直扫线
void Get_midline();                                                                                                   // 得到中线及路宽
void Get_Miss_Line();                                                                                                 // 得到左右丢线行数
void Oblique_Crossroad();                                                                                             // 斜入十字元素处理
void Crossroad_Judge();                                                                                               // 十字元素类型判断
void Crossroad_findpoints();                                                                                          // 十字元素处理
void Crossroad_repairline();                                                                                          // 十字补线处理
void Find_leftdown_point(int lower_boundary, int upper_boundary);                                                     // 找左下拐点
void Find_leftup_point(int lower_boundary, int upper_boundary);                                                       // 找左上拐点
void Find_rightdown_point(int lower_boundary, int upper_boundary);                                                    // 找右下拐点
void Find_rightup_point(int lower_boundary, int upper_boundary);                                                      // 找右上拐点
void Find_LeftIsland_Midpoint(int lower_boundary, int upper_boundary);                                                // 找左环岛中点
void Find_RightIsland_Midpoint(int lower_boundary, int upper_boundary);                                               // 找右环岛中点
void Repair_Line(int UpPointX, int UpPointY, int DownPointX, int DownPointY, int Uprow, int Downrow, char Direction); // 补线函数
void Get_err();                                                                                                       // 中线误差计算
void Variance_Calculation(int start, int end);                                                                        // 偏方差计算
void wwlVariance_Calculation(int start, int end); // 偏方差计算
void Island_judge();                                                                                                  // 环岛元素判断（小环岛）
void Island_state_change();                                                                                           // 环岛状态切换（小环岛）
void Island_find_points();                                                                                            // 环岛找点
void Island_repairLine();                                                                                             // 环岛补线
void Err_Filter();                                                                                                    // 中线滤波
void Get_err();                                                                                                       // 中线误差计算
void Zebra_judge();                                                                                                   // 斑馬綫
void TraditionalTrack_Process();                                                                                      // 传统赛道处理
signed short Judge_TrackState();
signed short CommonCurveHandle();                                                                                     // 出弯加速
void  Gram_init();
void Podao_Judge();
/*******************************************************传统图像变量以及函数*****************************************************/



#endif // IMAGE_PROCESS_H