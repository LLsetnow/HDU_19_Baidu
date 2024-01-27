#include<code/Communication.h>

USB_STRUCT usbStr;
uint8 TData;

int Uint8ToInt(uint8 error)
{
    if(error >= 95) return error-256;
    else return error;
}

void Init_usbStr()
{
    usbStr.ReceiveStart=0;
    usbStr.ReceiveFinished=0;
}

void uart_receiveVerify(uint8 data)
{
    if(data == USB_FRAME_HEAD && !usbStr.ReceiveStart)//监测帧头
    {
        usbStr.ReceiveStart = true;
        usbStr.ReceiveBuff[0] = data;
        usbStr.ReceiveIndex = 1;
    }
    else if(usbStr.ReceiveStart && usbStr.ReceiveIndex<USB_FRAME_LENGTH)//通信开始|接收队列数据
    {
        usbStr.ReceiveBuff[usbStr.ReceiveIndex] = data;
        usbStr.ReceiveIndex++;
    }

    if(usbStr.ReceiveIndex>=USB_FRAME_LENGTH)
    {
        if(usbStr.ReceiveBuff[USB_FRAME_LENGTH-1] == USB_FRAME_END)//帧尾
        {
            uint8 check = 0;
            for(int i=0;i<10;i++)
                check += usbStr.ReceiveBuff[i];

            if(check == usbStr.ReceiveBuff[10])//校验位
            {
                memcpy(usbStr.ReceiveBuffFinished,usbStr.ReceiveBuff,USB_FRAME_LENGTH);
                usbStr.ReceiveFinished = true;

                //通信成功！！！速度和方向控制特殊处理----------------------------------------------------------------------
                uint8 Addr = (uint8_t)(usbStr.ReceiveBuffFinished[1] & 0xFF);
                uint8 BuffData[8] = {0};
                UNION_BIT32 UnionBit32;
                for(int i=0;i<8;i++)
                {
                    BuffData[i] = usbStr.ReceiveBuffFinished[2+i];
                }
                switch(Addr)
                {
                        case 0x01:
                            UnionBit32.U8_Buff[0] = BuffData[4];
                            UnionBit32.U8_Buff[1] = BuffData[5];
                            UnionBit32.U8_Buff[2] = BuffData[6];
                            UnionBit32.U8_Buff[3] = BuffData[7];
                            DirError = UnionBit32.Float;         //舵机方向

                            UnionBit32.U8_Buff[0] = BuffData[0];
                            UnionBit32.U8_Buff[1] = BuffData[1];
                            UnionBit32.U8_Buff[2] = BuffData[2];
                            UnionBit32.U8_Buff[3] = BuffData[3];

                            break;
                }
                //---------------------------------------------------------------------------------------------------
            }
        }

        usbStr.ReceiveIndex = 0;
        usbStr.ReceiveStart = false;
    }
}
