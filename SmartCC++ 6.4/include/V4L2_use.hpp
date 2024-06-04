#include <opencv2/opencv.hpp>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <fcntl.h>

class V4L2_USE
{
    public:
        void get_frame() // 使用V4L2获取摄像头图像
        {
            // 打开视频设备
            int fd = open("/dev/video0", O_RDWR);
            if (fd < 0) 
            {
                perror("Open camera failed!");
                return -1;
            }

            // 设置视频格式
            struct v4l2_format format;
            memset(&format, 0, sizeof(struct v4l2_format)); // memset函数是在一段内存块中填充某个给定的值，它是对较大的结构体或数组进行清零操作的一种最快方法
            format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            format.fmt.pix.width = 640;
            format.fmt.pix.height = 480;
            format.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
            if (ioctl(fd, VIDIOC_S_FMT, &format) < 0)  // 使用ioctl系统调用来设置视频设备的格式信息，VIDIOC_S_FMT是一个ioctl命令，用于设置视频设备的格式
            {
                perror("Set video format failed!");
                close(fd);
                return -1;
            }

            // 读取摄像头数据
            cv::Mat frame;
            while (true) 
            {
                // 申请一块缓存用于存放摄像头数据
                struct v4l2_buffer buffer; // v4l2_buffer 结构体中包含了缓冲区的地址、长度、时间戳等信息，它描述了一个视频帧或一段视频数据在缓冲区中的位置和相关属性
                memset(&buffer, 0, sizeof(struct v4l2_buffer));
                buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                buffer.memory = V4L2_MEMORY_MMAP; // 表示使用内存映射方式访问缓冲区
                if (ioctl(fd, VIDIOC_DQBUF, &buffer) < 0) // 使用ioctl系统调用来从视频设备中取出一帧视频数据，VIDIOC_DQBUF是一个ioctl命令，用于从视频缓冲区中取出一帧视频数据
                {
                    perror("VIDIOC_DQBUF failed!");
                    break;
                }

                // 将摄像头数据拷贝到OpenCV的Mat对象中
                cv::Mat tmp(format.fmt.pix.height, format.fmt.pix.width, CV_8UC2, buffer.m.userptr);
                cv::cvtColor(tmp, frame, cv::COLOR_YUV2BGR_YUYV);

                // 将Mat对象显示出来
                cv::imshow("Camera", frame);

                // 重新放回缓存队列
                if (ioctl(fd, VIDIOC_QBUF, &buffer) < 0) // 使用ioctl系统调用将一帧视频数据放回到视频缓冲区中，VIDIOC_QBUF是一个ioctl命令，用于将一帧视频数据放回到视频缓冲区中
                {
                    perror("VIDIOC_QBUF failed!");
                    break;
                }

                // 等待用户按下ESC键
                if (cv::waitKey(1) == 27) 
                {
                    break;
                }
            }

            // 关闭视频设备
            close(fd);
        };
};