#ifndef CODE_TRACKINFORMATION_H_
#define CODE_TRACKINFORMATION_H_

#include "zf_common_headfile.h"

#define EdgeboardUart UART_0
extern uint8 DirError[70];
extern uint8 TrackState;//0：弯道   1：短直道   2：中直道   3：长直道
extern uint8 RoundaboutFlag;
extern uint8 ContinuousSCurveFlag;
extern uint8 RMaxCurveFlag;

#endif
