#include "stop_watch.hpp"
#include <iostream>
#include <libserial/SerialPort.h>
#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include <thread>
#include <termios.h>
#include <unistd.h>
#include "ImageProcess.hpp"

using namespace LibSerial;
using namespace std;

#define UsbFrameHead 0x42    // USB通信帧头_t
#define UsbFrameLengthMin 4  // USB通信帧最短长度（字节）
#define UsbFrameLengthMax 30 // USB通信帧最长长度（字节）

typedef union
{
    uint8_t U8_Buff[2];
    int16_t U16;
} BintERR_Union;

typedef union
{
    uint8_t U8_Buff[2];
    int16_t U16;
} BintTYPE_Union; // 该数组用于存储赛道类型

typedef union
{
    uint8_t U8_Buff[2];
    int16_t Intspeed;
} BintSPEED_Union;

typedef struct
{
    bool receiveStart;                              // 数据接收开始标志
    uint8_t receiveIndex;                           // 接收序列号
    bool receiveFinished;                           // 接收并校验成功
    uint8_t receiveBuff[UsbFrameLengthMax];         // 临时接收数据区
    uint8_t receiveBuffFinished[UsbFrameLengthMax]; // 校验完成数据区
} Usb_Struct;

class Driver
{
private:
    std::shared_ptr<SerialPort> _serial_port = nullptr;
    std::string _port_name; // 端口名字
    BaudRate _bps;          // 波特率
    bool isOpen = false;
    Usb_Struct usb_Struct;

private:
    int recv(unsigned char &charBuffer, size_t msTimeout = 0)
    {
        /*try检测语句块有没有异常。如果没有发生异常,就检测不到。
        如果发生异常，則交给 catch 处理，执行 catch 中的语句* */
        try
        {
            /*从串口读取一个数据,指定msTimeout时长内,没有收到数据，抛出异常。
            如果msTimeout为0，则该方法将阻塞，直到数据可用为止。*/
            _serial_port->ReadByte(charBuffer, msTimeout); // 可能出现异常的代码段
        }
        catch (const ReadTimeout &) // catch捕获并处理 try 检测到的异常。
        {
            //  std::cerr << "The ReadByte() call has timed out." << std::endl;
            return -2;
        }
        catch (const NotOpen &) // catch()中指明了当前 catch 可以处理的异常类型
        {
            std::cerr << "Port Not Open ..." << std::endl;
            return -1;
        }
        return 0;
    };

    int send(unsigned char charbuffer)
    {

        // try检测语句块有没有异常
        try
        {
            _serial_port->WriteByte(charbuffer); // 写数据到串口
        }
        catch (const std::runtime_error &) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "The Write() runtime_error." << std::endl;
            return -2;
        }
        catch (const NotOpen &) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "Port Not Open ..." << std::endl;
            return -1;
        }
        _serial_port->DrainWriteBuffer(); // 等待，直到写缓冲区耗尽，然后返回。
        return 0;
    }

public:
    // 定义构造函数
    Driver(const std::string &port_name, BaudRate bps) : _port_name(port_name), _bps(bps){};
    // 定义析构函数
    ~Driver() { close(); };

public:
    int open()
    {
        _serial_port = std::make_shared<SerialPort>();
        if (_serial_port == nullptr)
        {
            std::cerr << "Serial Create Failed ." << std::endl;
            return -1;
        }
        // try检测语句块有没有异常
        try
        {
            _serial_port->Open(_port_name);                               // 打开串口
            _serial_port->SetBaudRate(_bps);                              // 设置波特率
            _serial_port->SetCharacterSize(CharacterSize::CHAR_SIZE_8);   // 8位数据位
            _serial_port->SetFlowControl(FlowControl::FLOW_CONTROL_NONE); // 设置流控
            _serial_port->SetParity(Parity::PARITY_NONE);                 // 无校验
            _serial_port->SetStopBits(StopBits::STOP_BITS_1);             // 1个停止位
        }
        catch (const OpenFailed &) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "Serial port: " << _port_name << "open failed ..."
                      << std::endl;

            isOpen = false;
            return -2;
        }
        catch (const AlreadyOpen &) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "Serial port: " << _port_name << "open failed ..."
                      << std::endl;
            isOpen = false;
            return -3;
        }
        catch (...) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "Serial port: " << _port_name << " recv exception ..."
                      << std::endl;
            isOpen = false;
            return -4;
        }

        usb_Struct.receiveStart = false;
        usb_Struct.receiveIndex = 0;
        usb_Struct.receiveFinished = false;

        isOpen = true;
        return 0;
    };

    int senddata(unsigned char charbuffer) { return send(charbuffer); }
    int recvdata(unsigned char &charBuffer, size_t msTimeout) { return recv(charBuffer, msTimeout); }

    /**
     * @brief 智能车速度与方向控制
     *
     * @param type 速度单位：m/s
     * @param servoErr 舵机方向：500~2500/PWM
     */

    void BitReset(void)
    {
        usb_Struct.receiveStart = false;    // 数据接收开始标志
        usb_Struct.receiveIndex = 0;        // 接收序列号
        usb_Struct.receiveFinished = false; // 接收并校验成功
        for (int i = 1; i <= UsbFrameLengthMax; i++)
        {
            usb_Struct.receiveBuff[i] = 0;         // 临时接收数据区
            usb_Struct.receiveBuffFinished[i] = 0; // 校验完成数据区
        }
        //    usb_Struct.receiveBuff[UsbFrameLengthMax] = 0 ;         //临时接收数据区
        //    usb_Struct.receiveBuffFinished[UsbFrameLengthMax] = 0; //校验完成数据区
        //    usb_Struct.receiveBuffFinished[1] = 0 ;
    }
    void carControl(int16_t type, int16_t servoErr)
    {
        if (isOpen)
        {
            BintTYPE_Union bintTYPE_Union;
            BintERR_Union bintERR_Union;
            unsigned char sendBuff[8];
            unsigned char check = 0;

            bintTYPE_Union.U16 = type;
            bintERR_Union.U16 = servoErr;

            sendBuff[0] = 0x42; // 帧头
            sendBuff[1] = 0x01; // 地址

            sendBuff[2] = bintERR_Union.U8_Buff[0];
            sendBuff[3] = bintERR_Union.U8_Buff[1];

            sendBuff[4] = bintTYPE_Union.U8_Buff[0];
            sendBuff[5] = bintTYPE_Union.U8_Buff[1];

            for (size_t i = 2; i < 6; i++)
            {
                check += sendBuff[i];
            }

            sendBuff[6] = check;
            sendBuff[7] = 0x10; // 帧尾

            // 循环发送数据
            for (size_t i = 0; i < 8; i++)
                send(sendBuff[i]);
        }
        else
        {
            std::cout << "Error: Uart Open failed!!!!" << std::endl;
        }
    }

    bool receiverRescueSignal(void)
    {
        uint8_t resByte;
        int ret = 0;

        ret = recvdata(resByte, 3000);
        if (ret == 0)
        {
            if (resByte == UsbFrameHead && !usb_Struct.receiveStart) // 帧头检测
            {
                usb_Struct.receiveStart = true;
                usb_Struct.receiveBuff[0] = resByte;
                usb_Struct.receiveBuff[2] = UsbFrameLengthMin;
                usb_Struct.receiveIndex = 1;
            }
            else if (usb_Struct.receiveIndex == 2) // 数据长度
            {
                usb_Struct.receiveBuff[usb_Struct.receiveIndex] = resByte;
                usb_Struct.receiveIndex++;

                if (resByte > UsbFrameLengthMax ||
                    resByte < UsbFrameLengthMin) // 帧长校验
                {
                    usb_Struct.receiveBuff[2] = UsbFrameLengthMin;
                    usb_Struct.receiveIndex = 0;
                    usb_Struct.receiveStart = false;
                }
            }
            else if (usb_Struct.receiveStart &&
                     usb_Struct.receiveIndex < UsbFrameLengthMax)
            {
                usb_Struct.receiveBuff[usb_Struct.receiveIndex] = resByte;
                usb_Struct.receiveIndex++;
            }

            // 帧接收完毕
            if ((usb_Struct.receiveIndex >= UsbFrameLengthMax ||
                 usb_Struct.receiveIndex >= usb_Struct.receiveBuff[2]) &&
                usb_Struct.receiveIndex > UsbFrameLengthMin)
            {
                uint8_t check = 0;
                uint8_t length = UsbFrameLengthMin;

                length = usb_Struct.receiveBuff[2];
                for (int i = 0; i < length - 1; i++)
                    check += usb_Struct.receiveBuff[i];

                if (check == usb_Struct.receiveBuff[length - 1]) // 校验位
                {
                    memcpy(usb_Struct.receiveBuffFinished, usb_Struct.receiveBuff,
                           UsbFrameLengthMax);
                    usb_Struct.receiveFinished = true;

                    // 任务开始指令
                    if (usb_Struct.receiveBuffFinished[1] == 0x06 && usb_Struct.receiveBuffFinished[3] == Uart_rescueflag)
                    {
                        // Uart_tracflag ++ ;  //从一开始加
                        return true;
                    }
                }

                usb_Struct.receiveIndex = 0;
                usb_Struct.receiveStart = false;
            }
        }

        return false;
    }

    bool receiveNoneSignal(void)
    {
        uint8_t resByte;
        int ret = 0;

        ret = recvdata(resByte, 3000);
        if (ret == 0)
        {
            if (resByte == UsbFrameHead && !usb_Struct.receiveStart) // 帧头检测
            {
                usb_Struct.receiveStart = true;
                usb_Struct.receiveBuff[0] = resByte;
                usb_Struct.receiveBuff[2] = UsbFrameLengthMin;
                usb_Struct.receiveIndex = 1;
            }
            else if (usb_Struct.receiveIndex == 2) // 数据长度
            {
                usb_Struct.receiveBuff[usb_Struct.receiveIndex] = resByte;
                usb_Struct.receiveIndex++;

                if (resByte > UsbFrameLengthMax ||
                    resByte < UsbFrameLengthMin) // 帧长校验
                {
                    usb_Struct.receiveBuff[2] = UsbFrameLengthMin;
                    usb_Struct.receiveIndex = 0;
                    usb_Struct.receiveStart = false;
                }
            }
            else if (usb_Struct.receiveStart &&
                     usb_Struct.receiveIndex < UsbFrameLengthMax)
            {
                usb_Struct.receiveBuff[usb_Struct.receiveIndex] = resByte;
                usb_Struct.receiveIndex++;
            }

            // 帧接收完毕
            if ((usb_Struct.receiveIndex >= UsbFrameLengthMax ||
                 usb_Struct.receiveIndex >= usb_Struct.receiveBuff[2]) &&
                usb_Struct.receiveIndex > UsbFrameLengthMin)
            {
                uint8_t check = 0;
                uint8_t length = UsbFrameLengthMin;

                length = usb_Struct.receiveBuff[2];
                for (int i = 0; i < length - 1; i++)
                    check += usb_Struct.receiveBuff[i];

                if (check == usb_Struct.receiveBuff[length - 1]) // 校验位
                {
                    memcpy(usb_Struct.receiveBuffFinished, usb_Struct.receiveBuff,
                           UsbFrameLengthMax);
                    usb_Struct.receiveFinished = true;

                    // 任务开始指令
                    if (0x04 == usb_Struct.receiveBuffFinished[1])
                    {
                        return true;
                    }
                }

                usb_Struct.receiveIndex = 0;
                usb_Struct.receiveStart = false;
            }
        }

        return false;
    }

    void receive_runner(void) // usb_Struct.receiveBuffFinished[1]存的是处理哪种路段信息
    {
        BintSPEED_Union speed_union;
        uint8_t resByte;
        int ret = 0;
        while (true)
        {
            //cout << "通讯线程——————————————————————————————————" << endl;
            //cout << "Uart_rescueflag:" << Uart_rescueflag << endl;
            //Show_BufferSize();
            ret = 0;
            ret = recvdata(resByte, 0);
            if (ret == 0)
            {   
                if (resByte == UsbFrameHead && !usb_Struct.receiveStart) // 帧头检测
                {
                    //cout << "1帧头检测成功！！！" << endl;
                    usb_Struct.receiveStart = true;
                    usb_Struct.receiveBuff[0] = resByte;
                    usb_Struct.receiveBuff[2] = UsbFrameLengthMin;
                    usb_Struct.receiveIndex = 1;
                }
                else if (usb_Struct.receiveIndex == 2) // 数据长度
                {
                    //cout << "2帧长校验！！！" << endl;
                    usb_Struct.receiveBuff[usb_Struct.receiveIndex] = resByte;
                    usb_Struct.receiveIndex++;

                    if (resByte > UsbFrameLengthMax ||
                        resByte < UsbFrameLengthMin) // 帧长校验
                    {
                        usb_Struct.receiveBuff[2] = UsbFrameLengthMin;
                        usb_Struct.receiveIndex = 0;
                        usb_Struct.receiveStart = false;
                    }
                }
                else if (usb_Struct.receiveStart &&
                         usb_Struct.receiveIndex < UsbFrameLengthMax)
                {
                    usb_Struct.receiveBuff[usb_Struct.receiveIndex] = resByte;
                    usb_Struct.receiveIndex++;
                    //cout << "3接收数据！！！" << endl;
                }

                // 帧接收完毕
                if ((usb_Struct.receiveIndex >= UsbFrameLengthMax ||
                     usb_Struct.receiveIndex >= usb_Struct.receiveBuff[2]) &&
                    usb_Struct.receiveIndex > UsbFrameLengthMin)
                {
                    //cout << "帧接收完毕！！！" << endl;
                    uint8_t check = 0;
                    uint8_t length = UsbFrameLengthMin;

                    length = usb_Struct.receiveBuff[2];
                    for (int i = 0; i < length - 1; i++)
                        check += usb_Struct.receiveBuff[i];

                    if (check == usb_Struct.receiveBuff[length - 1]) // 校验位
                    {
                        //cout << "校验位正确！！！" << endl;
                        memcpy(usb_Struct.receiveBuffFinished, usb_Struct.receiveBuff,
                               UsbFrameLengthMax);
                        usb_Struct.receiveFinished = true;
                        //cout << "开始输出得到的值" << endl;
                        // for (int i = 0; i < usb_Struct.receiveBuffFinished[2]; i++)
                        // {
                        //     cout << "第" << i << "个是  " << (int)usb_Struct.receiveBuffFinished[i] << endl;
                        // }
                        // 任务开始指令
                        unique_lock<mutex> lock_recive(mtx1_recive);
                        Rescue_finish_flag = 0;
                        switch (usb_Struct.receiveBuffFinished[1])
                        {
                        case 0x02:
                            if (usb_Struct.receiveBuffFinished[3] == 0x10)
                            {
                                Reset_flag = 1;
                            }
                            break;
                        case 0x05:
                        {
                            cout << "收到速度******************************************************************" << endl;
                            speed_union.U8_Buff[0] = usb_Struct.receiveBuffFinished[3];
                            speed_union.U8_Buff[1] = usb_Struct.receiveBuffFinished[4];
                            recive_speed = speed_union.Intspeed;
                            cout << "收到速度:" << speed_union.Intspeed << endl;
                        }
                        break;
                        case 0x06:
                            if (usb_Struct.receiveBuffFinished[3] == Uart_rescueflag)
                            {
                                Rescue_finish_flag = 1;
                                //cout << "下位机停车完毕" << endl;
                                //clean_inputBuffer();
                            }
                            break;
                        case 0x08:
                            if (usb_Struct.receiveBuffFinished[3] == 1)
                            {
                                Run_flag = 1;
                            }
                            break;
                        }
                        lock_recive.unlock();     // 解锁
                        cond_recive.notify_one(); // 发送信号
                    }
                    for (int i = 0; i < UsbFrameLengthMax; i++)
                    {
                        usb_Struct.receiveBuffFinished[i] = 0;
                    }
                    usb_Struct.receiveIndex = 0;
                    usb_Struct.receiveStart = false;
                    clean_inputBuffer();
                }
            }
        }
    }

    void Show_BufferSize()
    {
        cout << "串口接收缓冲区大小:" << _serial_port->GetNumberOfBytesAvailable() << endl;
    }

    void clean_inputBuffer()
    {
        if (_serial_port->GetNumberOfBytesAvailable() >= 30)
        {
            if (tcflush(_serial_port->GetFileDescriptor(), TCIFLUSH) == 0)
                //cout << "清除串口接收缓冲区成功///////" << endl;
                return;
            else
                //cout << "清除串口接收缓冲区失败！！！！！" << endl;
                return;
        }
        else
            return;
    }

    void close()
    {
        if (_serial_port != nullptr)
        {
            /*关闭串口。串口的所有设置将会丢失，并且不能在串口上执行更多的I/O操作。*/
            _serial_port->Close();
            _serial_port = nullptr;
        }
    };
};
