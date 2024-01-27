#ifndef CODE_MENU_H_
#define CODE_MENU_H_

#include "zf_common_headfile.h"

typedef struct MenuTree* MT;
struct MenuTree
{
     uint8 Level;
     void(*PValue)(void);
     MT Father;
     MT FirstChild;
     MT NextSibling;
};
extern MT Root;//¸ù½Úµã
extern MT FirstLevelMenu[8];
extern MT Iterator;

void MainFunc(void);
void Menu_Init(void);
void MainMenu(void);
void PID(void);
void InitParameter(void);
void SpeedStrategy(void);
void Test_Hardware(void);
void Test_Key(void);
void Mode(void);

#endif
