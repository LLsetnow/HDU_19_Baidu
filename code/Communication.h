#ifndef CODE_COMMUNICATION_H_
#define CODE_COMMUNICATION_H_

#include "zf_common_headfile.h"

#define USB_FRAME_HEAD              0x42            //USB通信序列帧头
#define USB_FRAME_END               0x10            //USB通信序列帧尾
#define USB_FRAME_LENGTH            12              //USB通信序列字节长度
extern uint8 TData;
typedef struct
{
    bool ReceiveStart;                              //数据接收开始
    uint8 ReceiveIndex;                           //接收序列
    bool ReceiveFinished;                           //数据队列接收并校验完成
    uint8 ReceiveBuff[USB_FRAME_LENGTH];          //USB接收队列：临时接收
    uint8 ReceiveBuffFinished[USB_FRAME_LENGTH];  //USB接收队列：校验成功
}USB_STRUCT;
extern USB_STRUCT usbStr;

typedef union
{
    uint8  U8_Buff[4];
    float       Float;
}UNION_BIT32;

void uart_receiveVerify(uint8 data);
void Init_usbStr(void);
int Uint8ToInt(uint8 error);

#endif
