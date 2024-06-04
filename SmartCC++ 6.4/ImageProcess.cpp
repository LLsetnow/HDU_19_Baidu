#include "ImageProcess.hpp"

/*******************************************************传统图像参数*****************************************************/
int L_black[100];
int R_black[100];
int LCenter[100];
int Road_Width[100];
int Original_Road_Width[100];
int ErrArray[100];
int LastErrArray[100];
int LLastErrArray[100];
int OutRoadFlag = 0;
signed short _StateNow = 0;
signed short AIstateReceive = 0;
char RoadType = BaseHandle;
/*******************************************************传统图像参数*****************************************************/

/**************************图像预处理变量****************************/
Mat _Video;
Mat _VideoTail;
Mat _VideoResize;
Mat _VideoBinaryZation;
Mat _ImageAfterBuxian;
/**************************图像预处理变量****************************/

/**************************存图变量****************************/
int yuan_photo_flag = 0;
int erzhi_photo_flag = 0;
int cone_photo_flag = 0;
int image_AfterBuxian_flag = 0;
int image_resize_rgb = 0;
int BBoxImage_SaveFlag = 0;
int note_flag = 0;                  // debug信息记录标志位
string note_txt;                    // debug信息记录
char Path_save[100];
char Path_all[100];
char Path_erzhi[100];
char Path_yuan[100];
char Path_AfterBuxian[100];
char Path_resize_rgb[100];
/**************************存图变量****************************/

// 速度策略
int SL_count = 0;
int SL_Variance = 0, SR_Variance = 0;

// 通讯变量
uint8_t Rescue_finish_flag = 0;
uint8_t Reset_flag = 0;
uint8_t Run_flag = 0;
uint8_t Key_press = 0;
signed short recive_speed = 0;

// 救援区变量
int Uart_rescueflag = 1;
int NearestConeBeginDaoJiao = 0;

// 坡道帧数
int ramp_step = 50;
int ramp_sec = 5;
uint8_t Ramp_point = 60;

// 模型部分
vector<Point> model_main;
vector<string> element_list;
vector<int> element_number_list;
string list_name[7] = {"bomb", "evil", "thief", "patient", "tumble", "Roundabout", "Ramp"};
struct predictlist Airesult;
struct predictlist predictmember_tran;

// 扫线参数定义
uint Up_missline_flag = 0;
int Bottomline_flag = 1;
int Up_missline = 0;
int L_missline_num = 0, R_missline_num = 0;
int Prospect = 40;
int L_Variance = 0, R_Variance = 0;
int L_Variance_aftercurve = 0;
int R_Variance_aftercurve = 0;
int R_Var = 0, L_Var = 0;
int Last_center = 0;

// 十字参数定义
int Vertical_Left_Line[100];
int Vertical_Right_Line[100];
uint Crossroad_flag = 0;
uint Left_up_flag = 0, Left_down_flag = 0, Right_up_flag = 0, Right_down_flag = 0;
uint Left_Overflow = 0, Right_Overflow = 0;
int CrossroadNum1 = 0;
int CrossroadNum2 = 0;
int CrossroadNum_threshold = 1000;
int Longest_column = 0, Length = 0;
int miss_left_flag = 0, miss_right_flag = 0;
int row1 = 0, row2 = 0, row3 = 0, row4 = 0, line1 = 0, line2 = 0, line3 = 0, line4 = 0;
double Slope = 0, Slope1 = 0, Slope2 = 0;
double Least_square_method_A, Least_square_method_B = 0;

// 环岛参数定义
int row = 69;
int Island_State = 0;
int Island_open_flag = 1;
int L_Midpoint_flag = 0;
int R_Midpoint_flag = 0;
int Island_direction_flag = 0;
int LX_Midpoint = 0, RX_Midpoint = 0, LY_Midpoint = 0, RY_Midpoint = 0;

// 停车参数定义
int Zebra_count = 0;
int Zebra_flag = 0;
int ZebraRegion = 0;
int Roadblock_flag = 0;
int ZebraRegion_jump = 0;
int ZebraRegion_narrow = 0;

// 其他
int Bug_flag = 0;
int MidLine = 0;
int Turn_SumError = 0;
int Turn_Pre1_Error[4];

// 坡道参数定义
int countpodao = 0;
int Ramp_flag = 0;
double LK020 = 0.0;
double LK0end = 0.0;
double RK020 = 0.0;
double RK0end = 0.0;

// 小曲率弯参数定义
int xqcnt = 0;
double Centerline_deviation = 0.0;

// 特殊元素
int dist = 5;
int Gradient_of_Leftpoint[70];
int Gradient_of_rightpoint[70];
int Small_curvature_curve_flag = 0;
int Small_curvature_curve_num = 0;
double Arithmetic_mean_value_of_Leftline = 0.0;
double Arithmetic_mean_value_of_Rightline = 0.0;

int Anchor = 38; // 距离车头29cm
int Anchor_Now = 38;
int Anchor_Bridge = 15;
int Anchor_Blocks = 2;
int AnchorError = 0;
int Anchor_Roundabout = 40;
// y = 0.01753x^2 + 0.09318x + 8.616;  x为行序，y为实际距离（离车头）

std::mutex mtx1, mtx2, mtx3, mtx4;
std::mutex mtx1_recive, mtx2_recive;
condition_variable cond, cond_recive; // 条件变量，用于线程同步
Mat _Frame, _Frame1;
int ImageArray[PHIGH][PWIDTH] = {0};
unsigned char FinalImageArray[PHIGH][PWIDTH] = {1};

/**************************************存图函数*****************************************/

void delete_directory(const char* dir_path) // 删除文件夹及其内容
{
    DIR* dir = opendir(dir_path);
    if (dir == nullptr) {
        return;
    }

    struct dirent* entry;
    while ((entry = readdir(dir)) != nullptr) {
        if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0) {
            continue;
        }

        char path[1024];
        snprintf(path, sizeof(path), "%s/%s", dir_path, entry->d_name);

        if (entry->d_type == DT_DIR) {
            // 递归删除子文件夹
            delete_directory(path);
        } else {
            // 删除文件
            remove(path);
        }
    }
    closedir(dir);
    // 删除空文件夹
    rmdir(dir_path);
}


void make_dir() // 创建存图文件夹
{
    strcpy(Path_erzhi, "../photo/erzhi_photo");
    mkdir(Path_erzhi, 777);

    strcpy(Path_yuan, "../photo/yuan_photo");
    mkdir(Path_yuan, 777);

    strcpy(Path_AfterBuxian, "../photo/AfterBuxian_photo");
    mkdir(Path_AfterBuxian, 777);

    strcpy(Path_resize_rgb, "../photo/resizeRGB_photo");
    mkdir(Path_resize_rgb, 777);

    mkdir("../photo/cone_photo", 777);
    mkdir("../photo/note", 777);
    mkdir("../photo/model_photo", 777);

}

void ImgVisul(int imgArray[][Image_W]) // 边线可视化(上色)
{
    int i;
    for (i = 0; i < Image_H; i++)
    {
        imgArray[i][L_black[i]] = orange;
        imgArray[i][LCenter[i]] = red;
        imgArray[i][R_black[i]] = green;
    }
}

void Array2Mat(int imgArray[][Image_W], Mat& img) // 数组转图像
{

    // 创建一个三通道图像
    img = Mat::zeros(Image_H, Image_W, CV_8UC3);

    for (int i = 0; i < Image_H; i++)
    {
        for (int j = 0; j < Image_W; j++)
        {
            int value = imgArray[i][j];
            switch (value)
            {
            case white:
                img.at<Vec3b>(i, j) = Vec3b(255, 255, 255); 
                break;
            case black:
                img.at<Vec3b>(i, j) = Vec3b(0, 0, 0); 
                break;
            case blue:
                img.at<Vec3b>(i, j) = Vec3b(255, 0, 0); 
                break;
            case green:
                img.at<Vec3b>(i, j) = Vec3b(0, 255, 0);
                break;
            case red:
                img.at<Vec3b>(i, j) = Vec3b(0, 0, 255);
                break;
            case orange:
                img.at<Vec3b>(i, j) = Vec3b(0, 165, 255);
                break;    
            }
        }
    }

    flip(img, img, -1); // 将图像旋转180度
}

void Get_FinalImageArray() // 得到补线后的二维数组
{
    for (int temp = 0; temp < PHIGH; temp++)
    {
        FinalImageArray[temp][LCenter[temp]] = White;
        FinalImageArray[temp][L_black[temp]] = White;
        FinalImageArray[temp][R_black[temp]] = White;
    }
}
void TArray2Mat()
{
    _ImageAfterBuxian = Mat(PHIGH, PWIDTH, CV_8UC1, Scalar(White));
    for (int i = 0; i < PHIGH; i++)
    {
        for (int j = 0; j < PWIDTH; j++)
        {
            _ImageAfterBuxian.at<uchar>(i, j) = FinalImageArray[i][j];
            FinalImageArray[i][j] = 1;
        }
    }
    flip(_ImageAfterBuxian, _ImageAfterBuxian, -1); // 将图像旋转180度
}
void savePicture(Mat &image, string folder_path) // 保存图像
{
    // 存图
    string name = ".jpg";
    static int counter = 0;
    counter++;
    // string img_path = "../res/samples/train/";
    name = folder_path + to_string(counter) + ".jpg";
    cout << "成功保存图像:" << name << endl;
    imwrite(name, image);
}
/**************************************存图函数*****************************************/

void Tail_PhotoForTraditionalTrack(Mat &_Video, Mat &_VideoTail) // 裁剪图像
{
    _VideoTail = _Video(Range(15, 145), Range(10, 310)); // 50 180    30,160     5,135
}
void Tail_PhotoForDanger(Mat &_Video, Mat &_VideoTail) // 裁剪图像
{
    _VideoTail = _Video(Range(45, 175), Range(10, 310)); // 50 180    30,160     5,135
}
void Resize_Photo(Mat &_Video, Mat &_VideoResize) // 修改图片为186*70
{
    Size dsize = Size(186, 70);
    resize(_Video, _VideoResize, dsize, 0, 0, INTER_AREA);
}
void OTSU_BinaryZation(Mat &ImageArray, Mat &_VideoBinaryZation) // 大津法二值化处理
{
    Mat gray;
    Mat save;

    cvtColor(ImageArray, gray, COLOR_BGR2GRAY); // 先转为灰度图

    double thresh = threshold(gray, save, 0, White, THRESH_OTSU);

    if (thresh > 110)
        thresh = 110;
    if (thresh < 90)
        thresh = 90;

    threshold(gray, _VideoBinaryZation, thresh, White, THRESH_BINARY); // 大津法二值化处理
}
void Photo2Array(int array[][Image_W], Mat &img) // 图像转数组
{
    Mat save;
    uchar *ptmp = NULL;
    int i, j;

    for (i = 0; i < Image_H; i++)
    {
        ptmp = img.ptr<uchar>(Image_H - 1 - i);
        for (j = 0; j < Image_W; j++)
        {
            array[i][j] = ptmp[Image_W - 1 - j];
        }
    }

    for (i = 0; i < Image_H; i++)
    {
        for (j = 0; j < Image_W; j++)
        {
            if (array[i][j])
                array[i][j] = 1;
        }
    }
}
void camera_set(VideoCapture cap)
{
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 320);  // 图像宽度
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 240); // 图像高度
    cap.set(cv::CAP_PROP_FPS, 100);          // 帧率
    //    cap.set(cv::CAP_PROP_BRIGHTNESS, 1);     // 亮度
    //    cap.set(cv::CAP_PROP_CONTRAST, 40);      // 对比度
    //    cap.set(cv::CAP_PROP_SATURATION, 50);    // 饱和度
    //    cap.set(cv::CAP_PROP_HUE, 50);           // 色调
    // cap.set(cv::CAP_PROP_EXPOSURE, -3); // 曝光

    // cout << "FRAME_WIDTH:" << cap.get(cv::CAP_PROP_FRAME_WIDTH) << endl;   // 图像宽度
    // cout << "FRAME_HEIGHT:" << cap.get(cv::CAP_PROP_FRAME_HEIGHT) << endl; // 图像高度
    // cout << "FPS:" << cap.get(cv::CAP_PROP_FPS) << endl;                   // 帧率
    // cout << "BRIGHTNESS:" << cap.get(cv::CAP_PROP_BRIGHTNESS) << endl;     // 亮度
    // cout << "CONTRAST:" << cap.get(cv::CAP_PROP_CONTRAST) << endl;         // 对比度
    // cout << "SATURATION:" << cap.get(cv::CAP_PROP_SATURATION) << endl;     // 饱和度
    // cout << "HUE:" << cap.get(cv::CAP_PROP_HUE) << endl;                   // 色调
    // cout << "EXPOSURE:" << cap.get(cv::CAP_PROP_EXPOSURE) << endl;         // 曝光
}
#pragma region 其他函数(初始化，防溢出，补线，保护)
void All_init() // 初始化函数
{
    Length = 0;
    row = 0;
    Slope = Slope1 = Slope2 = 0;
    row1 = row2 = row3 = row4 = line1 = line2 = line3 = line4 = 0;
    LX_Midpoint = LY_Midpoint = RX_Midpoint = RY_Midpoint = 0;
    Left_down_flag = 0;
    Right_down_flag = 0;
    Left_up_flag = 0;
    Right_up_flag = 0;
    Zebra_count = 0;
    Zebra_flag = 0;
    Small_curvature_curve_flag = 0;
    Arithmetic_mean_value_of_Leftline = 0.0;
    Arithmetic_mean_value_of_Rightline = 0.0;
}
int Prevent_Overflow(int Num) // 防数组溢出函数
{
    if (0 <= Num && Num <= 69)
    {
        return Num;
    }
    else if (Num < 0)
    {
        return 0;
    }
    else if (Num > 69)
    {
        return 69;
    }
    else
    {
        return 0;
    }
}

void Repair_Line(int UpPointX, int UpPointY, int DownPointX, int DownPointY, int Uprow, int Downrow, char Direction) // 补线函数
{
    int i = 0, j = 0;
    Left_Overflow = 0;
    Right_Overflow = 0;

    Slope = 1.0 * (UpPointX - DownPointX) / (UpPointY - DownPointY); // 斜率正负和左右补线无关

    if (Direction == 'L')
    {
        Slope1 = Slope;
        if (Crossroad_flag == 0 || Crossroad_flag == 1)
        {
            if (Left_down_flag == 1 || Island_State == 3 || Island_State == 4 || Island_State == 6 || Island_State == 7)
            {
                for (i = Downrow + 1; i <= Uprow; i++) // 从下往上拉线
                {
                    if (((L_black[Downrow] + Slope * (i - Downrow)) >= 185) || ((L_black[Downrow] + Slope * (i - Downrow)) <= 0))
                    {
                        Left_Overflow = 1;
                        break;
                    }
                    else
                    {
                        L_black[i] = ((L_black[Downrow] + Slope * (i - Downrow)));
                    }
                }
            }
            else if (Left_down_flag == 0)
            {
                for (i = Uprow - 1; i >= Downrow; i--) // 从上往下拉线（路障先要这个）
                {
                    if ((L_black[Uprow] - Slope * (Uprow - i)) >= 185 || ((L_black[Downrow] + Slope * (i - Downrow)) <= 0))
                    {
                        Left_Overflow = 1;
                        break;
                    }
                    else
                    {
                        L_black[i] = ((L_black[Uprow] - Slope * (Uprow - i)));
                    }
                }
            }
        }
        else if (Crossroad_flag == 2)
        {
            if (Downrow == 0)
            {
                for (i = Uprow - 1; i >= Downrow; i--)
                {
                    if ((L_black[Uprow] - Slope * (Uprow - i)) >= 185 || ((L_black[Downrow] + Slope * (i - Downrow)) <= 0))
                    {
                        Left_Overflow = 1;
                        break;
                    }
                    else
                    {
                        L_black[i] = ((L_black[Uprow] - Slope * (Uprow - i)));
                    }
                }
            }
            {
                for (i = Downrow + 1; i <= Uprow; i++)
                {
                    if (((L_black[Downrow] + Slope * (i - Downrow)) >= 185) || ((L_black[Downrow] + Slope * (i - Downrow)) <= 0))
                    {
                        Left_Overflow = 1;
                        break;
                    }
                    else
                    {
                        L_black[i] = ((L_black[Downrow] + Slope * (i - Downrow)));
                    }
                }
            }
        }
    }
    else if (Direction == 'R')
    {
        Slope2 = Slope;
        if (Crossroad_flag == 0 || Crossroad_flag == 1) // 条件可能有bug
        {
            if (Right_down_flag == 1 || Island_State == 3 || Island_State == 4 || Island_State == 6 || Island_State == 7) // 根据上下拐点的情况补线，需要连续
            {
                for (i = Downrow + 1; i <= Uprow; i++)
                {
                    if ((R_black[Downrow] + Slope * (i - Downrow)) <= 0 || (R_black[Downrow] + Slope * (i - Downrow)) >= 185)
                    {
                        Right_Overflow = 1;
                        break;
                    }
                    else
                    {
                        R_black[i] = (R_black[Downrow] + Slope * (i - Downrow));
                    }
                }
            }
            else if (Right_down_flag == 0) // 从上拐点拉线
            {
                for (i = Uprow - 1; i >= Downrow; i--)
                {
                    if ((R_black[Uprow] - Slope * (Uprow - i)) <= 0 || (R_black[Downrow] + Slope * (i - Downrow)) >= 185)
                    {
                        Right_Overflow = 1;
                        break;
                    }
                    else
                    {
                        R_black[i] = ((R_black[Uprow] - Slope * (Uprow - i)));
                    }
                }
            }
        }
        else if (Crossroad_flag == 2)
        {
            if (Downrow == 0)
            {
                for (i = Uprow - 1; i >= Downrow; i--)
                {
                    if ((R_black[Uprow] - Slope * (Uprow - i)) <= 0 || (R_black[Downrow] + Slope * (i - Downrow)) >= 185)
                    {
                        Right_Overflow = 1;
                        break;
                    }
                    else
                    {
                        R_black[i] = ((R_black[Uprow] - Slope * (Uprow - i)));
                    }
                }
            }
            else
            {
                for (i = Downrow + 1; i <= Uprow; i++)
                {
                    if ((R_black[Downrow] + Slope * (i - Downrow)) <= 0 || (R_black[Downrow] + Slope * (i - Downrow)) >= 185)
                    {
                        Right_Overflow = 1;
                        break;
                    }
                    else
                    {
                        R_black[i] = (R_black[Downrow] + Slope * (i - Downrow));
                    }
                }
            }
        }
    }
    if (Left_Overflow == 1) // 溢出保护
    {
        if ((L_black[Downrow] + Slope * (i - Downrow)) >= 185)
        {
            for (j = i; j <= Image_H - 1; j++)
            {
                L_black[j] = 185;
            }
        }
        else if ((L_black[Downrow] + Slope * (i - Downrow)) <= 0)
        {
            for (j = i; j <= Image_H - 1; j++)
            {
                L_black[j] = 0;
            }
        }
    }
    else if (Right_Overflow == 1)
    {
        if ((R_black[Downrow] + Slope * (i - Downrow)) <= 0)
        {
            for (j = i; j <= Image_H - 1; j++)
            {
                R_black[j] = 0;
            }
        }
        else if ((R_black[Downrow] + Slope * (i - Downrow)) >= 185)
        {
            for (j = i; j <= Image_H - 1; j++)
            {
                R_black[j] = 185;
            }
        }
    }
}
void Image_Filter() // 图像噪点滤波
{
    int i;
    int j;

    for (i = 1; i < Image_H - 1; i++)
    {
        for (j = 1; j < Image_W - 1; j = j + 1)
        {
            if ((ImageArray[i][j] == Black) && (ImageArray[i - 1][j] + ImageArray[i + 1][j] + ImageArray[i][j + 1] + ImageArray[i][j - 1] > White * 2))
            {
                ImageArray[i][j] = White;
            }
            else if ((ImageArray[i][j] == White) && (ImageArray[i - 1][j] + ImageArray[i + 1][j] + ImageArray[i][j + 1] + ImageArray[i][j - 1] < White * 2))
            {
                ImageArray[i][j] = Black;
            }
        }
    }
}
void protect(void) // 冲出赛道保护
{
    int i = 0, j = 0, protect_cnt = 0;
    for (i = 0; i < 10; i++)
    {
        for (j = 0; j <= 185; j++)
        {
            if (ImageArray[i][j] == Black)
            {
                protect_cnt++;
            }
        }
    }
    if (protect_cnt >= 1600) // 出赛道
    {
        OutRoadFlag = 1;
    }
    else
        OutRoadFlag = 0;
}
#pragma endregion 其他函数(初始化，防溢出，补线，保护)

#pragma region 扫线函数
void Mid_Horizontal_line() // 水平扫线
{
    Up_missline = 69;
    Up_missline_flag = 0;
    int i, j;
    // 得到最后一行的中线
    if (Bottomline_flag == 1)
    {
        LCenter[0] = 94;
        Bottomline_flag = 0;
    }
    else
    {
        LCenter[0] = Last_center;
    }
    // 得到最后一行边线
    for (j = LCenter[0]; j >= 0; j--)
    {
        if (ImageArray[0][j] == 0 || j == 0)
        {
            R_black[0] = (j);
            break;
        }
    }
    for (j = LCenter[0]; j <= Image_W - 1; j++)
    {
        if (ImageArray[0][j] == 0 || j == Image_W - 1)
        {
            L_black[0] = (j);
            break;
        }
    }
    Last_center = ((L_black[0] + R_black[0]) / 2);
    Original_Road_Width[0] = (L_black[0] - R_black[0]);
    // 从倒数第二行依次扫边线
    for (i = 1; i <= 69; i++)
    {
        for (j = LCenter[i - 1]; j >= 0; j--)
        {
            if (ImageArray[i][j] == 0 || j == 0)
            {
                R_black[i] = (j);
                break;
            }
        }
        for (j = LCenter[i - 1]; j <= Image_W - 1; j++)
        {
            if (ImageArray[i][j] == 0 || j == Image_W - 1)
            {
                L_black[i] = (j);
                break;
            }
        }
        LCenter[i] = ((L_black[i] + R_black[i]) / 2);
        Original_Road_Width[i] = (L_black[i] - R_black[i]);

        // 归线
        if (10 < i && i < 69 && ImageArray[i + 1, LCenter[i]] == 0)
        {
            Up_missline = i + 1; // 记录上丢线行
            Up_missline_flag = 1;
            for (j = i + 1; j <= 69; j++)
            {
                LCenter[j] = LCenter[i];
                L_black[j] = LCenter[i];
                R_black[j] = LCenter[i];
            }
            break;
        }
    }
} // 水平扫线(归线)
void Boundary_find_line() // 从外向里扫线
{
    int i, j;
    for (i = 0; i <= 69; i++)
    {
        for (j = 0; j <= Image_W / 2 + 1; j++)
        {
            if (ImageArray[i][j] == White || j == Image_W / 2 + 1)
            {
                R_black[i] = (j);
                break;
            }
        }
        for (j = 185; j >= Image_W / 2 + 1; j--)
        {
            if (ImageArray[i][j] == White || j == Image_W / 2 + 1)
            {
                L_black[i] = (j);
                break;
            }
        }
        LCenter[i] = ((L_black[i] + R_black[i]) / 2);
        Original_Road_Width[i] = (L_black[i] - R_black[i]);
    }
}
void Mid_Vertical_line() // 最长白列垂直扫线
{
    int i, j;

    for (i = 0; i <= Length - 1; i++)
    {
        for (j = Longest_column; j >= 0; j--)
        {
            if (ImageArray[i][j] == 0 || j == 0)
            {
                // Vertical_Right_Line[i]=j;
                R_black[i] = j;
                break;
            }
        }
        for (j = Longest_column; j <= Image_W - 1; j++)
        {
            if (ImageArray[i][j] == 0 || j == Image_W - 1)
            {
                // Vertical_Left_Line[i]=j;
                L_black[i] = j;
                break;
            }
        }
    }
    Up_missline = i; // 记录上丢线行
    Up_missline_flag = 1;
    for (j = i; j <= 69; j++)
    {
        LCenter[j] = LCenter[i];
        L_black[j] = LCenter[i];
        R_black[j] = LCenter[i];
    }
}
int Get_Longest_column() // 得到最长白列
{
    int i, j, max = 0, num, Flag = 0;
    Longest_column = 0;
    for (j = 0; j <= 185; j++) // 列循环
    {
        num = 0;
        for (i = 0; i <= Image_H - 1; i++) // 行循环
        {
            if (ImageArray[i][j] == White)
            {
                num++;
                if (num == Image_H)
                {
                    max = num;
                    Longest_column = j;
                    Flag = 1;
                    break;
                }
            }
            else
            {
                if (num > max)
                {
                    max = num;
                    Longest_column = j;
                }
                break;
            }
        }
        if (Flag == 1)
        {
            break;
        }
    }
    return max;
}
void Get_midline() // 得到中线及路宽
{
    int i, j;

    if (Island_State == 6 && row != 0) // 出环归线
    {
        for (i = 0; i <= row; i++)
        {
            LCenter[i] = ((L_black[i] + R_black[i]) / 2);
            Road_Width[i] = (L_black[i] - R_black[i]);
        }
        for (j = row; j <= 69; j++)
        {
            LCenter[j] = LCenter[row - 1];
            L_black[j] = LCenter[row - 1];
            R_black[j] = LCenter[row - 1];
        }
    }
    else if (Island_State == 7 && row != 0)
    {
        if (L_missline_num != 0 && R_missline_num != 0)
        {
            for (i = 0; i <= row; i++)
            {
                LCenter[i] = ((L_black[i] + R_black[i]) / 2);
                Road_Width[i] = (L_black[i] - R_black[i]);
            }
            for (j = row; j <= 69; j++)
            {
                LCenter[j] = LCenter[row - 1];
                L_black[j] = LCenter[row - 1];
                R_black[j] = LCenter[row - 1];
            }
        }
        else
        {
            for (i = 0; i < 69; i++)
            {
                LCenter[i] = ((L_black[i] + R_black[i]) / 2);
                Road_Width[i] = (L_black[i] - R_black[i]);
            }
        }
    }
    else
    {
        for (i = 0; i < 69; i++)
        {
            LCenter[i] = ((L_black[i] + R_black[i]) / 2);
            Road_Width[i] = (L_black[i] - R_black[i]);
        }
    }
}
void Get_Miss_Line() // 得到左右丢线行数
{
    L_missline_num = 0;
    R_missline_num = 0;
    int i;
    if (Up_missline_flag == 1 && Island_State != 4)
    {
        for (i = 0; i < Up_missline; i++)
        {
            if (L_black[i] == 185)
                L_missline_num++;
            if (R_black[i] == 0)
                R_missline_num++;
        }
    }
    else
    {
        for (i = 0; i < Image_H; i++)
        {
            if (L_black[i] == 185)
                L_missline_num++;
            if (R_black[i] == 0)
                R_missline_num++;
        }
    }
} // 得到左右丢线行数

void Secondfindline() // 入环二次扫线（入环前做了垂直扫线找上拐点）
{
    if (Island_State == 4)
    {
        int i = 0, j = 0;
        if (Island_direction_flag == 1)
            i = row2;
        else if (Island_direction_flag == -1)
            i = row4;
        if (i != 0)
        {
            for (; i <= 69; i++)
            {
                for (j = LCenter[i - 1]; j >= 0; j--)
                {
                    if (ImageArray[i][j] == 0 || j == 0)
                    {
                        R_black[i] = (j);
                        break;
                    }
                }
                for (j = LCenter[i - 1]; j <= Image_W - 1; j++)
                {
                    if (ImageArray[i][j] == 0 || j == Image_W - 1)
                    {
                        L_black[i] = (j);
                        break;
                    }
                }
                LCenter[i] = ((L_black[i] + R_black[i]) / 2);
                Original_Road_Width[i] = (L_black[i] - R_black[i]);

                // 归线
                if (i < 69 && ImageArray[i + 1][LCenter[i]] == 0)
                {
                    Up_missline = i + 1; // 记录上丢线行
                    Up_missline_flag = 1;
                    for (j = i + 1; j <= 69; j++)
                    {
                        LCenter[j] = LCenter[i];
                        L_black[j] = LCenter[i];
                        R_black[j] = LCenter[i];
                    }
                    break;
                }
            }
        }
    }
}
void Side_line_image_AddingLine(int choice, int startX, int startY, int endX, int endY, int draw_startY, int draw_endY) // 补线
{
    int i = 0;
    /* 直线 x = ky + b*/
    float k, b;
    switch (choice)
    {
    case 1: // 左补线
    {
        k = (float)((float)endX - (float)startX) / (float)((float)endY - (float)startY);
        b = (float)startX - (float)startY * k;

        for (i = draw_startY; i < draw_endY; i++)
        {
            L_black[i] = (k * i + b);
        }
        break;
    }
    case 2: // 右补线
    {
        k = (float)((float)endX - (float)startX) / (float)((float)endY - (float)startY);
        b = (float)startX - (float)startY * k;

        for (i = draw_startY; i < draw_endY; i++)
        {
            R_black[i] = (k * i + b);
        }
        break;
    }
    }
}
#pragma endregion 扫线函数

#pragma region 十字处理
void Oblique_Crossroad() // 斜入十字元素处理
{
    int i, j;
    Find_leftdown_point(5, 64);
    Find_rightdown_point(5, 64);
    if (Island_State == 0)
    {
        if (Left_down_flag == 1 && R_black[row1] <= 1)
        {
            Repair_Line(line1, row1, L_black[Prevent_Overflow(row1 - 10)], (row1 - 10), 69, row1, 'L');
            for (i = 0; i <= 69; i++)
            {
                if (R_black[i] == 0)
                {
                    for (j = i + 1; j <= 69; j++)
                    {
                        R_black[j] = 0;
                    }
                }
            }
        }
        else if (Right_down_flag == 1 && L_black[row3] >= 184)
        {
            Repair_Line(line3, row3, R_black[Prevent_Overflow(row3 - 10)], (row3 - 10), 69, row3, 'R');
            for (i = 0; i <= 69; i++)
            {
                if (L_black[i] == 185)
                {
                    for (j = i + 1; j <= 69; j++)
                    {
                        L_black[j] = 185;
                    }
                }
            }
        }
    }
    else if (Island_State == 6)
    {
        if (Island_direction_flag == -1 && Left_down_flag == 1 && R_black[row1] <= 1)
        {
            Repair_Line(line1, row1, L_black[Prevent_Overflow(row1 - 10)], (row1 - 10), 69, row1, 'L');
            for (i = 0; i <= 69; i++)
            {
                if (R_black[i] == 0)
                {
                    for (j = i + 1; j <= 69; j++)
                    {
                        R_black[j] = 0;
                    }
                }
            }
        }
        else if (Island_direction_flag == 1 && Right_down_flag == 1 && L_black[row3] >= 184)
        {
            Repair_Line(line3, row3, R_black[Prevent_Overflow(row3 - 10)], (row3 - 10), 69, row3, 'R');
            for (i = 0; i <= 69; i++)
            {
                if (L_black[i] == 185)
                {
                    for (j = i + 1; j <= 69; j++)
                    {
                        L_black[j] = 185;
                    }
                }
            }
        }
    }
}
void Crossroad_Judge() // 十字元素判断
{
    int i, j;
    CrossroadNum1 = 0;
    CrossroadNum2 = 0;

    if ((L_missline_num == 0 || R_missline_num == 0) && Crossroad_flag == 1) // 退出十字状态
    {
        Crossroad_flag = 0;
    }
    else if (Island_State == 0)
    {
        for (i = 60; i <= 69; i++) // 区域白像素点数判断十字
        {
            for (j = 0; j <= Image_W - 1; j++)
            {
                if (ImageArray[i][j] == White)
                    CrossroadNum1++;
            }
        }

        if (CrossroadNum1 >= CrossroadNum_threshold && Crossroad_flag == 0) // 优化：环岛判断可以提到前面
        {
            Crossroad_flag = 1;
        }
    }
}

void Crossroad_findpoints() // 十字找点
{
    if (Island_State == 0)
    {
        if (Crossroad_flag == 2) // 双十字全域找点
        {
            Find_leftdown_point(5, 64);
            Find_rightdown_point(5, 64);
            Find_leftup_point(3, 64);
            Find_rightup_point(3, 64);
        }
        else if (Crossroad_flag == 1 && Original_Road_Width[0] != 185) // 十字找点，那么判断十字的条件只有矩形区域
        {
            Find_leftdown_point(5, 64); // 找两个下拐点
            Find_rightdown_point(5, 64);
            if (row1 != 0 && row3 != 0 && ((row1 - row3) >= 35 || (row1 - row3) <= -35)) // 保证两下拐点距离合理性
            {
                if (row1 > row3)
                {
                    row1 = 0;
                    line1 = 0;
                    Left_down_flag = 0;
                }
                else
                {
                    row3 = 0;
                    line3 = 0;
                    Right_down_flag = 0;
                }
            }
            Find_leftup_point((row1 > 0 ? row1 + 1 : 3), 64); // 找两个上拐点
            Find_rightup_point((row3 > 0 ? row3 + 1 : 3), 64);
        }
        else if (Crossroad_flag == 1 && Original_Road_Width[0] == 185) // 十字位置在下面，只找上拐点
        {
            Find_leftup_point(3, 64);
            Find_rightup_point(3, 64);
        }
    }
}

void Crossroad_repairline() // 十字补线处理
{
    if (Crossroad_flag == 1) // 正常十字补线
    {
        if ((Left_up_flag == 1 && Left_down_flag == 1) && (Right_up_flag == 1 && Right_down_flag == 1)) // 四拐点补线
        {
            Repair_Line(line2, row2, line1, row1, row2, row1, 'L');
            Repair_Line(line4, row4, line3, row3, row4, row3, 'R');
        }
        else if ((Left_up_flag == 1 && Left_down_flag == 1) || (Right_up_flag == 1 && Right_down_flag == 1)) // 三拐点与两拐点补线,补线范围！
        {
            if (Left_up_flag == 1 && Left_down_flag == 1)
            {
                if (Right_up_flag == 1)
                {
                    Repair_Line(R_black[Prevent_Overflow(row4 + 10)], (row4 + 10), line4, row4, row4, 0, 'R');
                    Repair_Line(line2, row2, line1, row1, row2, row1, 'L');
                }
                else if (Right_down_flag == 1)
                {
                    Repair_Line(line3, row3, R_black[Prevent_Overflow(row3 - 10)], (row3 - 10), 69, row3, 'R');
                    Repair_Line(line2, row2, line1, row1, row2, row1, 'L');
                }
                else
                {
                    Repair_Line(line2, row2, line1, row1, row2, row1, 'L');
                }
            }
            else if (Right_up_flag == 1 && Right_down_flag == 1)
            {
                if (Left_up_flag == 1)
                {
                    Repair_Line(L_black[Prevent_Overflow(row2 + 10)], (row2 + 10), line2, row2, row2, 0, 'L');
                    Repair_Line(line4, row4, line3, row3, row4, row3, 'R');
                }
                else if (Left_down_flag == 1)
                {
                    Repair_Line(line1, row1, L_black[Prevent_Overflow(row1 - 10)], (row1 - 10), 69, row1, 'L');
                    Repair_Line(line4, row4, line3, row3, row4, row3, 'R');
                }
                else
                {
                    Repair_Line(line4, row4, line3, row3, row4, row3, 'R');
                }
            }
        }
        else // 两拐点补线
        {
            // 两下
            if (Left_down_flag == 1 && Right_down_flag == 1)
            {
                Repair_Line(line1, row1, L_black[Prevent_Overflow(row1 - 10)], (row1 - 10), 69, row1, 'L');
                Repair_Line(line3, row3, R_black[Prevent_Overflow(row3 - 10)], (row3 - 10), 69, row3, 'R');
            }
            // 两上
            else if (Left_up_flag == 1 && Right_up_flag == 1)
            {
                Repair_Line(L_black[Prevent_Overflow(row2 + 10)], (row2 + 10), line2, row2, row2, 0, 'L');
                Repair_Line(R_black[Prevent_Overflow(row4 + 10)], (row4 + 10), line4, row4, row4, 0, 'R');
            }
            // 一上一下
            else if (Left_down_flag == 1 && Right_up_flag == 1)
            {
                Repair_Line(line1, row1, L_black[Prevent_Overflow(row1 - 10)], (row1 - 10), 69, row1, 'L');
                Repair_Line(R_black[Prevent_Overflow(row4 + 10)], (row4 + 10), line4, row4, row4, 0, 'R');
            }
            else if (Right_down_flag == 1 && Left_up_flag == 1)
            {
                Repair_Line(line3, row3, R_black[Prevent_Overflow(row3 - 10)], (row3 - 10), 69, row3, 'R');
                Repair_Line(L_black[Prevent_Overflow(row2 + 10)], (row2 + 10), line2, row2, row2, 0, 'L');
            }
            else if (Left_up_flag == 1 && row2 >= 94)
            {
                Repair_Line(L_black[Prevent_Overflow(row2 + 10)], (row2 + 10), line2, row2, row2, 0, 'L');
            }
            else if (Right_up_flag == 1 && row4 <= 94)
            {
                Repair_Line(R_black[Prevent_Overflow(row4 + 10)], (row4 + 10), line4, row4, row4, 0, 'R');
            }
        }
    }
    else if (Crossroad_flag == 2) // 双十字补线处理
    {
        Repair_Line(line1, row1, L_black[Prevent_Overflow(row1 - 10)], (row1 - 10), 69, row1, 'L');
        Repair_Line(line3, row3, R_black[Prevent_Overflow(row3 - 10)], (row3 - 10), 69, row3, 'R');
        Repair_Line(L_black[Prevent_Overflow(row2 + 10)], (row2 + 10), line2, row2, row2, 0, 'L');
        Repair_Line(R_black[Prevent_Overflow(row4 + 10)], (row4 + 10), line4, row4, row4, 0, 'R');
    }
}
void Find_leftdown_point(int lower_boundary, int upper_boundary) // 找左下拐点
{
    int i;
    for (i = lower_boundary; i <= upper_boundary; i++)
    {
        if ((L_black[i + 1] >= L_black[i]) && (L_black[i + 3] - L_black[i] > 5) && (L_black[i - 5] >= L_black[i]))
        {
            row1 = i;
            line1 = L_black[i];
            Left_down_flag = 1;
            break;
        }
        else
        {
            Left_down_flag = 0;
            row1 = line1 = 0;
        }
    }
}
void Find_leftup_point(int lower_boundary, int upper_boundary) // 左上拐点
{
    int i = 0;
    if (upper_boundary > Length)
        upper_boundary = (int)(Length - 2);
    for (i = lower_boundary; i <= upper_boundary; i++)
    {
        if (L_black[i - 3] - L_black[i] >= 10 && L_black[i] - L_black[i + 5] <= 6 && L_black[i] - L_black[i + 5] >= -3) //((L_black[i-1]-L_black[i]>=3)&&(L_black[i-3]-L_black[i]>=10)&&(L_black[i]-L_black[i+5]<=4))
        {
            row2 = i;
            line2 = L_black[i];
            Left_up_flag = 1;
            break;
        }
        else
        {
            Left_up_flag = 0;
            row2 = line2 = 0;
        }
    }
}
void Find_rightdown_point(int lower_boundary, int upper_boundary) // 找右下拐点
{
    int i;
    for (i = lower_boundary; i <= upper_boundary; i++)
    {
        if ((R_black[i] >= R_black[i + 1]) && (R_black[i] - R_black[i + 3] > 5) && (R_black[i - 5] <= R_black[i]))
        {
            row3 = i;
            line3 = R_black[i];
            Right_down_flag = 1;
            break;
        }
        else
        {
            Right_down_flag = 0;
            row3 = line3 = 0;
        }
    }
}
void Find_rightup_point(int lower_boundary, int upper_boundary) // 找右上拐点
{
    int i;
    if (upper_boundary > Length)
        upper_boundary = (int)(Length - 2);
    for (i = lower_boundary; i <= upper_boundary; i++)
    {
        if (R_black[i] - R_black[i - 3] >= 10 && R_black[i + 5] - R_black[i] <= 6 && R_black[i + 5] - R_black[i] >= -3) //((R_black[i]-R_black[i-1]>=3)&&(R_black[i]-R_black[i-3]>=10)&&(R_black[i+5]-R_black[i]<=4))
        {
            row4 = i;
            line4 = R_black[i];
            Right_up_flag = 1;
            break;
        }
        else
        {
            Right_up_flag = 0;
            row4 = line4 = 0;
        }
    }
}
void Find_LeftIsland_Midpoint(int lower_boundary, int upper_boundary) // 找左环岛中点（10，60）
{
    int i, min = 185;
    int flag = 0;
    for (i = lower_boundary; i <= upper_boundary; i++)
    {
        if (L_black[i] == 185)
            flag = 1;
        if (flag == 1)
        {
            if (L_black[i] >= min && min != 185)
            {
                break;
            }
            else
            {
                min = L_black[i];
            }
        }
    }
    if (min != 185)
    {
        LX_Midpoint = L_black[i];
        LY_Midpoint = i;
        L_Midpoint_flag = 1;
    }
    else // 此部分可能无用
    {
        LX_Midpoint = LY_Midpoint = 0;
        L_Midpoint_flag = 0;
    }
}
void Find_RightIsland_Midpoint(int lower_boundary, int upper_boundary) // 找右环岛中点
{
    int i, max = 0;
    int flag = 0;
    for (i = lower_boundary; i <= upper_boundary; i++)
    {
        if (R_black[i] == 0)
            flag = 1;
        if (flag == 1)
        {
            if (R_black[i] <= max && max != 0)
            {
                break;
            }
            else
            {
                max = R_black[i];
            }
        }
    }
    if (max != 0)
    {
        RX_Midpoint = R_black[i];
        RY_Midpoint = i;
        R_Midpoint_flag = 1;
    }
    else // 此部分可能无用
    {
        RX_Midpoint = RY_Midpoint = 0;
        R_Midpoint_flag = 0;
    }
}
#pragma endregion 找特殊点(拐点，环岛中点)

#pragma region 小环岛处理(偏方差，判断，状态切换，找点，补线)
void Variance_Calculation(int start, int end) // 偏方差计算
{
    int i;
    double k1, k2;
    R_Variance = 0;
    L_Variance = 0;
    for (i = start; i <= end; i++) // 计算偏方差
    {
        k1 = (double)((end - start) * 1.0 / (L_black[end] - L_black[start]));
        Slope1 = k1;
        L_Variance += (int)((L_black[i] - (L_black[15] + (i - 15) / k1)) * (L_black[i] - (L_black[15] + (i - 15) / k1)));
        k2 = (double)((end - start) * 1.0 / (R_black[end] - R_black[start]));
        Slope2 = k2;
        R_Variance += (int)((R_black[i] - (R_black[15] + (i - 15) / k2)) * (R_black[i] - (R_black[15] + (i - 15) / k2)));
    }
}

void wwlVariance_Calculation(int start, int end) // 偏方差计算
{
    int i;
    double k1, k2;
    SR_Variance = 0;
    SL_Variance = 0;
    for (i = start; i <= end; i++) // 计算偏方差
    {
        k1 = (double)((end - start) * 1.0 / (L_black[end] - L_black[start]));
        SL_Variance += (int)((L_black[i] - (L_black[15] + (i - 15) / k1)) * (L_black[i] - (L_black[15] + (i - 15) / k1)));
        k2 = (double)((end - start) * 1.0 / (R_black[end] - R_black[start]));
        SR_Variance += (int)((R_black[i] - (R_black[15] + (i - 15) / k2)) * (R_black[i] - (R_black[15] + (i - 15) / k2)));
    }
}

void Variance_Calculation_aftercurve(int start, int end) // 弯道接环偏方差计算
{
    int i;
    double k1, k2;
    L_Variance_aftercurve = 0;
    R_Variance_aftercurve = 0;
    for (i = start; i <= end; i++) // 计算偏方差
    {
        k1 = (double)((end - start) * 1.0 / (L_black[end] - L_black[start]));
        Slope1 = k1;
        L_Variance_aftercurve += (int)((L_black[i] - (L_black[15] + (i - 15) / k1)) * (L_black[i] - (L_black[15] + (i - 15) / k1)));
        k2 = (double)((end - start) * 1.0 / (R_black[end] - R_black[start]));
        Slope2 = k2;
        R_Variance_aftercurve += (int)((R_black[i] - (R_black[15] + (i - 15) / k2)) * (R_black[i] - (R_black[15] + (i - 15) / k2)));
    }
}
void Island_judge() // 小环岛判断
{
    if (Island_open_flag == 1)
    {
        Find_leftdown_point(5, 64);
        Find_rightdown_point(5, 64);
        if (Island_State == 0 && (L_missline_num >= 12 && R_missline_num == 0) && ((L_Variance >= 200 && R_Variance <= 10)) && Left_down_flag == 1 && L_black[0] <= 180 && R_black[0] >= 5) // 左环岛 || (L_Variance >= 200 && R_Variance_aftercurve <= 10)
        {
            Island_State = 1;
            Island_direction_flag = 1;
        }
        else if (Island_State == 0 && (R_missline_num >= 12 && L_missline_num == 0) && ((R_Variance >= 200 && L_Variance <= 10)) && Right_down_flag == 1 && L_black[0] <= 180 && R_black[0] >= 5) // 右环岛 || (R_Variance >= 200 && L_Variance_aftercurve <= 10)
        {
            Island_State = 1;
            Island_direction_flag = -1;
        }
        { // 清空拐点标志
            row1 = 0;
            line1 = 0;
            Left_down_flag = 0;
            row3 = 0;
            line3 = 0;
            Right_down_flag = 0;
        }
    }
}

void Island_state_change() // 环岛状态切换（小环岛）
{
    if (Island_State == 1)
    {
        if (Island_direction_flag == 1)
        {
            if (L_black[69] != 185)
                Island_State = 2;
        }
        else if (Island_direction_flag == -1)
        {
            if (R_black[69] != 0)
                Island_State = 2;
        }
    }
    else if (Island_State == 2)
    {
        if (Island_direction_flag == 1)
        {
            if (20 <= LY_Midpoint && LY_Midpoint <= Prospect)
                Island_State = 3;
        }
        else if (Island_direction_flag == -1)
        {
            if (20 <= RY_Midpoint && RY_Midpoint <= Prospect)
                Island_State = 3;
        }
    }
    else if (Island_State == 3)
    {
        if (Island_direction_flag == 1)
        {
            if (LY_Midpoint <= 5)
                Island_State = 4;
        }
        else if (Island_direction_flag == -1)
        {
            if (RY_Midpoint <= 5)
                Island_State = 4;
        }
    }
    else if (Island_State == 4)
    {
        if (Island_direction_flag == 1)
        {
            // 需要检验，垂直扫线需要判断
            if (R_missline_num >= 60)
                Island_State = 5;
        }
        else if (Island_direction_flag == -1)
        {
            // 需要检验，垂直扫线需要改判断
            if (L_missline_num >= 60)
                Island_State = 5;
        }
    }
    else if (Island_State == 5)
    {
        if (Island_direction_flag == 1)//左环
        {
            if (R_missline_num == 0)
                Island_State = 6;
        }
        else if (Island_direction_flag == -1)//左环
        {
            if (L_missline_num == 0)
                Island_State = 6;
        }

    }
    else if (Island_State == 6) // 在环岛中
    {
        if (Island_direction_flag == 1 && Right_down_flag == 0 && L_missline_num >= 25 && R_missline_num >= 25)
        {
            Island_State = 7;
        }
        else if (Island_direction_flag == -1 && Left_down_flag == 0 && L_missline_num >= 25 && R_missline_num >= 25)
        {
            Island_State = 7;
        }
    }
    else if (Island_State == 7) // 全白
    {
        if (Island_direction_flag == 1 && R_missline_num == 0)
        {
            Island_State = 8;
        }
        else if (Island_direction_flag == -1 && L_missline_num == 0)
        {
            Island_State = 8;
        }
    }
    else if (Island_State == 8)
    {
        if (L_missline_num <= 15 && R_missline_num <= 15)
            Island_State = 0;
    }
}

void Island_find_points() // 环岛找点
{
    if (Island_State == 1)
    {
        if (Island_direction_flag == 1)
        {
            Find_leftdown_point(5, 64);
        }
        else if (Island_direction_flag == -1)
        {
            Find_rightdown_point(5, 64);
        }
    }
    else if (Island_State == 2) // 拉线防止进第一个环岛口
    {
        if (Island_direction_flag == 1)
        {
            Find_leftdown_point(5, 50);
            Find_LeftIsland_Midpoint(0, 60);
            if (Left_down_flag == 1 && L_Midpoint_flag == 1 && LY_Midpoint < row1) // 防止把环岛突出部分当成拐点
            {
                // Left_down_flag = 0;
                // row1 = line1 = 0;
            }
        }
        else if (Island_direction_flag == -1)
        {
            Find_rightdown_point(5, 50);
            Find_RightIsland_Midpoint(0, 60);
            if (Right_down_flag == 1 && R_Midpoint_flag == 1 && RY_Midpoint < row3)
            {
                // Right_down_flag = 0;
                // row3 = line3 = 0;
            }
        }
    }
    else if (Island_State == 3) // 最长白列找左上拐点
    {
        if (Island_direction_flag == 1)
        {
            Find_leftup_point(5, 64);
            Find_LeftIsland_Midpoint(3, 40);
        }
        else if (Island_direction_flag == -1)
        {
            Find_rightup_point(5, 64);
            Find_RightIsland_Midpoint(3, 40);
        }
    }
    else if (Island_State == 4) // TODO:入环找点有误
    {
        if (Island_direction_flag == 1) // find L_uprow
        {
            Find_leftup_point(5, 64);
        }
        else if (Island_direction_flag == -1)
        {
            Find_rightup_point(5, 64);
        }
    }
    else if (Island_State == 6)
    {
        if (Island_direction_flag == 1)
        {
            Find_rightdown_point(5, 64);
        }
        else if (Island_direction_flag == -1)
        {
            Find_leftdown_point(5, 64);
        }
    }
    else if (Island_State == 7) // 找矩形的对角线
    {
    }
    else if (Island_State == 8)
    {
        if (Island_direction_flag == 1)
        {
            Find_leftup_point(5, 64);
        }
        else if (Island_direction_flag == -1)
        {
            Find_rightup_point(5, 64);
        }
    }
}
void Island_repairLine() // 环岛补线
{
    int i, j, flag = 0;
    if (Island_State == 1) // 左下拐点拉线
    {
        if (Island_direction_flag == 1 && Left_down_flag == 1)
        {
            Repair_Line(line1, row1, L_black[Prevent_Overflow(row1 - 10)], (row1 - 10), 69, row1, 'L');
        }
        else if (Island_direction_flag == -1 && Right_down_flag == 1)
        {
            Repair_Line(line3, row3, R_black[Prevent_Overflow(row3 - 10)], (row3 - 10), 69, row3, 'R');
        }
    }
    else if (Island_State == 2) // 环岛中点拉线
    {
        if (Island_direction_flag == 1) // 左环
        {

            if (Left_down_flag == 1)
            {
                Repair_Line(line1, row1, L_black[Prevent_Overflow(row1 - 10)], (row1 - 10), 69, row1, 'L');
            }
            else if (L_Midpoint_flag == 1)
            {
                Repair_Line(LX_Midpoint, LY_Midpoint, (int)(L_black[0] < 185 ? L_black[0] : LX_Midpoint), 0, LY_Midpoint, 0, 'L');
            }
        }
        else if (Island_direction_flag == -1) // 右环
        {
            if (Right_down_flag == 1)
            {
                Repair_Line(line3, row3, R_black[Prevent_Overflow(row3 - 10)], (row3 - 10), 69, row3, 'R');
            }
            else if (R_Midpoint_flag == 1)
            {
                Repair_Line(RX_Midpoint, RY_Midpoint, (int)(R_black[0] > 0 ? R_black[0] : RX_Midpoint), 0, RY_Midpoint, 0, 'R');
            }
        }
    }
    else if (Island_State == 3)
    {
        if (Island_direction_flag == 1)
        {
            if (Left_up_flag == 1 && L_Midpoint_flag == 1)
            {
                Repair_Line(line2, row2, R_black[LY_Midpoint], LY_Midpoint, row2, LY_Midpoint, 'R');
            }
        }
        else if (Island_direction_flag == -1)
        {
            if (Right_up_flag == 1 && R_Midpoint_flag == 1)
            {
                Repair_Line(line4, row4, L_black[RY_Midpoint], RY_Midpoint, row4, RY_Midpoint, 'L');
            }
        }
    }
    else if (Island_State == 4)
    {
        if (Island_direction_flag == 1)
        {
            if (Left_up_flag == 1)
            {
                Repair_Line(line2, row2, R_black[0], 0, row2, 0, 'R');
            }
        }
        else if (Island_direction_flag == -1)
        {
            if (Right_up_flag == 1)
            {
                Repair_Line(line4, row4, L_black[0], 0, row4, 0, 'L');
            }
        }
    }
    else if (Island_State == 7) // 全白之后
    {
        if (Island_direction_flag == 1)
        {
            if (R_missline_num != 0)
            {
                for (i = 0; i < 69; i++)
                {
                    if (flag == 0)
                    {
                        if (L_black[i] == 185)
                        {
                            flag = 1;
                        }
                    }
                    else if (flag == 1)
                    {
                        if (L_black[i] == 185)
                        {
                            row = i;
                        }
                        else
                        {
                            break;
                        }
                    }
                }
                Repair_Line(185, row, R_black[10], 10, row, 10, 'R');
            }
        }
        else if (Island_direction_flag == -1) // 右环岛出环
        {
            if (L_missline_num != 0)
            {
                for (i = 0; i < 69; i++)
                {
                    if (flag == 0)
                    {
                        if (R_black[i] == 0)
                        {
                            flag = 1;
                        }
                    }
                    else if (flag == 1)
                    {
                        if (R_black[i] == 0)
                        {
                            row = i;
                        }
                        else
                        {
                            break;
                        }
                    }
                }
                Repair_Line(0, row, L_black[10], 10, row, 10, 'L');
            }
        }
    }
    else if (Island_State == 8) // 一边边线全得到
    {
        if (Island_direction_flag == 1)
        {
            if (Left_up_flag == 1)
            {
                Repair_Line(L_black[Prevent_Overflow(row2 + 10)], (row2 + 10), line2, row2, row2, 0, 'L');
            }
        }
        else if (Island_direction_flag == -1)
        {
            if (Right_up_flag == 1)
            {
                Repair_Line(R_black[Prevent_Overflow(row4 + 10)], (row4 + 10), line4, row4, row4, 0, 'R');
            }
        }
    }
}
#pragma endregion 小环岛处理(偏方差，判断，状态切换，补线)

#pragma region 中线处理(滤波误差计算)
void Err_Filter() // 中线滤波
{
    Turn_Pre1_Error[3] = Turn_Pre1_Error[2];
    Turn_Pre1_Error[2] = Turn_Pre1_Error[1];
    Turn_Pre1_Error[1] = Turn_Pre1_Error[0];
    Turn_Pre1_Error[0] = LCenter[38];
    MidLine = (int)(Turn_Pre1_Error[0] * 0.8 + Turn_Pre1_Error[1] * 0.1 + Turn_Pre1_Error[2] * 0.06 + Turn_Pre1_Error[3] * 0.04);
}
void Get_err() // 中线误差计算
{
    int i;
    for (i = 0; i <= 69; i++)
    {
        LastErrArray[i] = ErrArray[i]; // 记录上次的err
        ErrArray[i] = 93 - LCenter[i];
    }
}
#pragma endregion 中线处理(滤波误差计算)

#pragma region 特殊元素处理
void Zebra_judge()
{
    int Change_flag = 0, Last_Change_flag = 0, flag = 0;
    ZebraRegion_jump = 0;
    ZebraRegion_narrow = 0;
    for (int i = 0; i < 69; i++)
    {
        Zebra_count = 0;
        for (int j = 35; j < 150; j++)
        {
            if (ImageArray[i][j] == White)
            {
                Change_flag = 2;
            }
            else
            {
                Change_flag = 3;
            }

            if (Change_flag != Last_Change_flag)
            {
                Zebra_count++;
            }
            if (Zebra_count > 10)
            {
                ZebraRegion_jump++;
                break;
            }
            Last_Change_flag = Change_flag;
        }
    }

    if (Island_State == 0 && 20 <= Longest_column && Longest_column <= 165)
    {
        for (int i = 0; i <= Up_missline - 1; i++)
        {
            for (int j = Longest_column; j >= 0; j--)
            {
                if (ImageArray[i][j] == 0 || j == 0)
                {
                    Vertical_Right_Line[i] = j;
                    break;
                }
            }
            for (int j = Longest_column; j <= Image_W - 1; j++)
            {
                if (ImageArray[i][j] == 0 || j == Image_W - 1)
                {
                    Vertical_Left_Line[i] = j;
                    break;
                }
            }
            if (Vertical_Left_Line[i] - Vertical_Right_Line[i] <= 7)
            {
                ZebraRegion_narrow++;
            }
        }
    }

    // if (ZebraRegion_narrow >= 3 && ZebraRegion_jump > 15) // 弯道接斑马线
    // {
    //     Zebra_flag = 1;
    //     // break;
    // }
    if (ZebraRegion_narrow >= 7 && ZebraRegion_jump > 7) // 正常斑马线
    {
        Zebra_flag = 1;
        // break;
    }
}
double Cal_centerline_variance(int start, int end) // 中线偏方差
{
    double num = 0;
    for (int i = end; i >= start; i--)
    {
        num += (94 - LCenter[i]) * (94 - LCenter[i]);
    }
    num /= (end - start + 1);
    return num / 100;
}
void Smallcurvature_curve_Judge() // 小曲率弯元素判断
{
    int miss_row = 0;
    if (L_missline_num == 0 && R_missline_num == 0)
        ;
    else if (R_missline_num == 0)
    {
        for (int i = 0; i < Image_H; i++)
        {
            if (L_black[i] == Image_W - 1)
            {
                miss_row = i;
                break;
            }
        }
    }
    else if (L_missline_num == 0)
    {
        for (int i = 0; i < Image_H; i++)
        {
            if (R_black[i] == 0)
            {
                miss_row = i;
                break;
            }
        }
    }
    if (Island_State == 0 && L_missline_num == 0 && R_missline_num <= 5 && 10.0 >= Centerline_deviation && Up_missline >= 69 && L_Variance >= 100 && R_Variance >= 300)
    {
        double sum = 0.0;
        // 计算区间[dist,length-dist-1]点集的角度变化率与0的偏方差
        for (int i = dist; i < Length - dist; i++)
        {
            sum += (Gradient_of_Leftpoint[i] * Gradient_of_Leftpoint[i]);
        }
        Arithmetic_mean_value_of_Leftline = sqrt(sum / (Length - 2 * dist));
        if (Arithmetic_mean_value_of_Leftline <= 0.15)
        {
            Small_curvature_curve_num++;
        }
    }
    else if (Island_State == 0 && L_missline_num <= 5 && R_missline_num == 0 && 10.0 >= Centerline_deviation && Up_missline >= 69 && L_Variance >= 300 && R_Variance >= 100)
    {
        double sum = 0.0;
        // 计算区间[dist,length-dist-1]点集的角度变化率与0的偏方差
        for (int i = dist; i < Length - dist; i++)
        {
            sum += (Gradient_of_rightpoint[i] * Gradient_of_rightpoint[i]);
        }
        Arithmetic_mean_value_of_Rightline = sqrt(sum / (Length - 2 * dist));
        if (Arithmetic_mean_value_of_Rightline <= 0.15)
        {
            Small_curvature_curve_num++;
        }
    }
    else
    {
        Small_curvature_curve_num = 0;
    }
    if (Small_curvature_curve_flag == 1)
    {
        xqcnt++;
        if (xqcnt > 50)
        {
            if (Small_curvature_curve_flag == 1 && (L_missline_num >= 20 || R_missline_num >= 20 || (L_Variance <= 100 && R_Variance <= 100)))
            {
                Small_curvature_curve_num = 0;
                Small_curvature_curve_flag = 0;
                xqcnt = 0;
            }
        }
    }
    if (Small_curvature_curve_num >= 20)
    {
        Small_curvature_curve_flag = 1;
    }
}
void Calculation_of_left_angular_change_ratevoid()
{
    for (int i = 0; i < Image_H; i++)
    {
        Gradient_of_Leftpoint[i] = 0;
    }
    for (int i = dist; i <= Image_H - dist - 1; i++)
    {
        double dx1 = L_black[i] - L_black[i - dist];
        double dy1 = dist;
        double dn1 = sqrt(dx1 * dx1 + dy1 * dy1);
        double dx2 = L_black[i + dist] - L_black[i];
        double dy2 = dist;
        double dn2 = sqrt(dx2 * dx2 + dy2 * dy2);
        double c1 = dx1 / dn1;
        double s1 = dy1 / dn1;
        double c2 = dx2 / dn2;
        double s2 = dy2 / dn2;
        Gradient_of_Leftpoint[i] = (atan2(c1 * s2 - c2 * s1, c2 * c1 + s2 * s1));
    }
}
void Calculation_of_right_angular_change_ratevoid()
{
    for (int i = 0; i < Image_H; i++)
    {
        Gradient_of_rightpoint[i] = 0;
    }
    for (int i = dist; i <= Image_H - dist - 1; i++)
    {
        double dx1 = R_black[i] - R_black[i - dist];
        double dy1 = dist;
        double dn1 = sqrt(dx1 * dx1 + dy1 * dy1);
        double dx2 = R_black[i + dist] - R_black[i];
        double dy2 = dist;
        double dn2 = sqrt(dx2 * dx2 + dy2 * dy2);
        double c1 = dx1 / dn1;
        double s1 = dy1 / dn1;
        double c2 = dx2 / dn2;
        double s2 = dy2 / dn2;
        Gradient_of_rightpoint[i] = (atan2(c1 * s2 - c2 * s1, c2 * c1 + s2 * s1));
    }
}
double Slope_Cal(int start, int end, char dir)
{
    double slope = 0.0;
    if (dir == 'L')
    {
        slope = 1.0 * (end - start) / (L_black[end] - L_black[start]);
    }
    else if (dir == 'R')
    {
        slope = 1.0 * (end - start) / (R_black[end] - R_black[start]);
    }
    return slope;
}

void Podao_Judge()
{
    if (Ramp_flag == 0)
    {
        LK020 = Slope_Cal(0, 20, 'L');
        LK0end = Slope_Cal(0, 69, 'L');
        RK020 = Slope_Cal(0, 20, 'R');
        RK0end = Slope_Cal(0, 69, 'R');
        if (Length == 70 && -3 <= LK020 && LK020 <= 1.5 && 1.2 <= RK020 && RK020 <= 2 && (LK020 - LK0end >= 0.1) && (LK020 - LK0end <= 1.0) && (RK0end - RK020 >= 0.1) && (RK0end - RK020 <= 1.0)) //&&L_Variance_aftercurve<=2000 && R_Variance_aftercurve <= 2000)
        {
            countpodao = countpodao + 1;
        }
        else
        {
            countpodao = 0;
        }
        if (countpodao >= 3)
        {
            Ramp_flag = 1;
            countpodao = 0;
        }
    }
    else if (Ramp_flag == 1)
    {
        for (int i = 0; i <= 60; i++)
        {
            if (Road_Width[i + 1] - Road_Width[i] >= 20)
            {
                Ramp_flag = 2;
            }
        }
    }
    else if (Ramp_flag == 2)
    {
        if (Length == 70 && L_Variance <= 10 && R_Variance <= 10)
        {
            Ramp_flag = 0;
        }
    }
}
#pragma endregion 特殊元素处理

int Straight_Line_Counter = 0;
double k_Center = 0;
int Straight_Type = 0;

void Judge_StraightWay(int start, int end)
{
    if (Length == 70 || Length >= end)
    {
        for (int j = start; j < end; j++)
        {
            if (LCenter[j] - LCenter[0] == 0) // 防止分母为0
            {
                Straight_Line_Counter++;
            }
            else // 分母不为0
            {
                k_Center = (double)(j / (LCenter[j] - LCenter[0]));
                if (k_Center > 0 && k_Center >= 4)
                {
                    Straight_Line_Counter++;
                }
                else if (k_Center < 0 && k_Center <= -4)
                {
                    Straight_Line_Counter++;
                }
                else
                {
                    cout << "k_Center不符合条件" << "		  " << j << "         " << k_Center << endl;
                    break;
                }
            }
        }
    }
    for (int i = start; i < end; i++)
    {
        if (LCenter[i] > 80 && LCenter[i] < 104 && ImageArray[i, LCenter[0] + 10] == Black && ImageArray[i, LCenter[0] - 10] == Black)
            Straight_Line_Counter = 0;
    }
    if (Straight_Line_Counter == end - start)
    {
        Straight_Type = 1; // 长直道
        Straight_Line_Counter = 0;
    }
    else
    {
        Straight_Type = 0; // 非直道
        Straight_Line_Counter = 0;
    }
}

signed short Judge_TrackState()
{
    int LongFlag = 0, MidFlag = 0, ShortFlag = 0, CommonFlag = 0;
    int RuHuanFlag = 0, ChuHuanFlag = 0, HuanZhongFlag = 0;
    int ZebraFlag = 0;
    int ProtectFlag = 0;
    int BigRcurveFlag = 0;

    /*********************冲出赛道判断******************/
    if (OutRoadFlag == 1)
    {
        ProtectFlag = 1;
    }
    /*********************冲出赛道判断******************/

    /*********************长中短弯判断******************/
    if (Length == 70 && L_Variance < 50 && R_Variance < 50) // 长直道
    {
        LongFlag = 1;
    }
    else if (Length >= 60 && ErrArray[60] <= 15 && ErrArray[60] >= -15) // 中直道
    {
        MidFlag = 1;
    }
    else if (Length >= 50 && ErrArray[50] <= 15 && ErrArray[50] >= -15) // 短直道
    {
        ShortFlag = 1;
    }
    else
    {
        CommonFlag = 1;
    }
    /*********************长中短弯判断******************/

    /*********************环岛判断*********************/
    if (Island_State == 1 || Island_State == 2 || Island_State == 3 || Island_State == 4 || Island_State == 5)
    {
        RuHuanFlag = 1;
    }
    else if (Island_State == 6)
    {
        HuanZhongFlag = 1;
    }
    else if (Island_State == 7 || Island_State == 8)
    {
        ChuHuanFlag = 1;
    }
    /*********************环岛判断*********************/

    /*********************斑马线判断*********************/
    if (Zebra_flag != 0)
    {
        ZebraFlag = 1;
    }
    /*********************斑马线判断*********************/

    if (Small_curvature_curve_flag == 1)
    {
        BigRcurveFlag = 1;
    }

    /*********************状态归一化*********************/
    if (ProtectFlag == 1) // 优先级最高
    {
        return Stop;
    }
    else if (Island_State != 0)
    {
        if (RuHuanFlag == 1)
            return RuHuan;
        else if (HuanZhongFlag == 1)
            return HuanZhong;
        else if (ChuHuanFlag == 1)
            return ChuHuan;
    }
    else if (ZebraFlag == 1)
    {
        return ZebraCrossing;
    }
    else if (BigRcurveFlag == 1)
    {
        return BigRCurve;
    }
    else
    {
        return BaseHandle;
    }
    /*********************状态归一化*********************/
}

signed short CommonCurveHandle() // 出弯加速
{
    if (ErrArray[Anchor - 10] < LastErrArray[Anchor - 10] &&
        ErrArray[Anchor - 11] < LastErrArray[Anchor - 11] &&
        ErrArray[Anchor - 12] < LastErrArray[Anchor - 12])
    {
        return BaseHandle; // LeaveCommonCurve;
    }
    else
        return BaseHandle;
}

void Gram_init()
{
    for (int i = element_list.size(); i > 0; i--)
    {
        for (int j = 0; j < 7; j++)
        {
            if (element_list[i - 1] == list_name[j])
            {
                element_number_list.push_back(j);
                break;
            }
        }
    }

    for (int i = 0; i < element_number_list.size(); i++)
    {
        cout << element_number_list[i] << endl;
    }
}

void TraditionalTrack_Process()
{
    protect();                     // 出赛道保护
    All_init();                    // 初始化
    Image_Filter();                // 图像噪点滤波
    Length = Get_Longest_column(); // 寻找最长白列
    Zebra_judge();                 // 斑马线检测

    if (Zebra_flag == 0) // 连续中点左右扫线
    {
        Mid_Horizontal_line();
    }
    else if (Zebra_flag == 1) // 迷宫法巡线
    {
        Boundary_find_line(); // 边界扫线
    }

    Get_Miss_Line();                                        // 得到左右丢线行数
    Variance_Calculation(0, 69);                            // 偏方差计算
    Calculation_of_left_angular_change_ratevoid();          // 计算左
    Calculation_of_right_angular_change_ratevoid();         // 计算右
    Centerline_deviation = Cal_centerline_variance(30, 50); // 中线偏方差
    Podao_Judge();                                          // 坡道判断

    // 加元素代码在下面，上面的条件要用
    if (Zebra_flag == 0) // 斑马线状态下不判定十字和环岛
    {
        Island_judge();               // 小环岛判断
        Crossroad_Judge();            // 十字元素判断  ps:进入环岛状态后可忽略
        Smallcurvature_curve_Judge(); // 小曲率弯

        if (Crossroad_flag == 1 || Crossroad_flag == 2 || Island_State == 2 || Island_State == 3 || Island_State == 4 || Island_State == 8) // 垂直扫线  (十字区域和环岛部分状态)
        {
            Mid_Vertical_line();
            Get_Miss_Line(); // 垂直扫线后重新得到左右丢线行数
        }
        Crossroad_findpoints(); // 十字找点
        Crossroad_repairline(); // 十字补线
        Oblique_Crossroad();    // 斜入十字
        if (Island_State != 0)  // 小环岛与中环岛
        {
            Island_find_points(); // 环岛找特殊点
            Island_repairLine();  // 环岛补线
            Secondfindline();     // 入环二次扫线(入环前做了垂直扫线找上拐点)
        }
        Island_state_change(); // 环岛状态切换
        Get_midline();         // 补中线(归线)
    }
    Judge_StraightWay(10, 65);
    Get_err(); // 得到中线误差
}
