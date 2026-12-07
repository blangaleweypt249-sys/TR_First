#ifndef __UP_CONTROL_H__
#define __UP_CONTROL_H__

#include "main.h"
#include "cmsis_os2.h"
#include "DJI.h"
#include "RS00.h"
#include "RS05.h"
#include "MG5010E.h"
#include "Interpolation.h"

/*--------------------------------- 类型 ---------------------------------*/
//一条臂的插值：4 个关节一起走一条 S 曲线，时长按最大误差算
typedef struct
{
    uint16_t ms;                //本次动作时长，0 = 直接到位不插值
    Interpolation_t joint[4];
    float last[4];              //上一拍下发的位置，下次插值的起点
}Arm_Interp;

//机械臂，一台臂 4 个关节 + 底座滑台 + 末端气路
typedef struct
{
    uint8_t id;             //0 左臂 1 右臂，也是姿态表的第一维

    MG5010E joint1;         //大臂
    RS00 joint2;            //小臂
    RS05 joint3;            //腕部臂转
    RS05 joint4;            //腕部偏航

    uint8_t has_slide;      //只有右臂有滑台
    DJI_Motor slide;
    float slide_target;     //右臂底座滑台目标

    float target[4];        //关节1~4 目标：关节1 度，后 3 个弧度
    Arm_Interp interp;
    uint8_t vertical;       //1 竖直动作，关节2 换大 kp
    uint8_t suction;        //0 关 1 吸 2 放

    GPIO_TypeDef *pump_port;    //气泵
    uint16_t pump_pin;
    GPIO_TypeDef *vac_port;     //真空阀
    uint16_t vac_pin;
} Arm;

//机械臂动作状态
typedef enum
{
    eUpIdle = 0,
    eUpSuckSky2,        //取二个天空块
    eUpGround1,         //取大地一层块
    eUpGround2,         //取大地二层块
    eUpSpirit,          //取灵石
    eUpVertical,        //竖直摆放
}Up_State;

//一个关节的稳定判断：上一拍位置 + 连续稳定计数
typedef struct
{
    uint8_t still;      //连续稳定计数
    float last_pos;     //上一拍位置
}Arm_JointWait;

//一段等待：4 个关节各判各的，4 个都稳了才算
typedef struct
{
    Arm_JointWait joint[4];     //关节1~4
    uint32_t tick;              //开始等的时刻，3 秒超时
}Arm_Wait;

/*--------------------------------- 句柄 ---------------------------------*/
extern Arm left_arm;
extern Arm right_arm;

/*-------------------------------- 姿态表 ---------------------------------*/
//关节 1~4 目标：关节1 单位度，关节2~4 弧度；第一维 0 左臂 1 右臂
extern const float suck_block_pos[2][4];    //吸取1层地块(从前面抓)
extern const float sky_block_pos[2][4];     //取两个天空块(横着吸)
extern const float layer2_pos[2][4];        //吸取二层地块
extern const float vertical_pos[2][4];      //竖直放置等待
extern const float vertical_put_pos[4];     //竖直放置：只有右臂
extern const float suck_ball_pos[4];        //吸球：只有左臂动
extern const float ball_done_pos[4];        //取球完毕：只有左臂动

/*--------------------------------- 接口 ---------------------------------*/
void Up_Init(void);                         //关节+滑台初始化、使能、回零

void Arm_PosTick(void);                     //10ms 调一次，内部 200ms 读一次大臂位置
void Arm_StageTick(void);                   //分段状态机，10ms 调一次
void Arm_Suction_Off(void);                 //放下 100ms 后关气路

void Arm_Send(Arm *arm);                    //按目标下发 4 个关节 + 滑台，10ms 调一次
void Arm_MoveTo(Arm *arm, const float *pos);//改目标，直接到位，不插值
void Arm_Home(Arm *arm);                    //回零：4 个关节目标都置 0
void Arm_Hold(Arm *arm);                    //停动作，目标同步实际位置，微调用
void Arm_Suction(Arm *arm, uint8_t cmd);    //0 全关 1 吸取 2 放下
void Arm_SlideToggle(void);                 //右臂底座滑台两档：320 / 0

//按键动作入口，内部状态都留在本模块
void Arm_SuckGround1(void);                 //取大地一层块，两臂
void Arm_SuckSky2(void);                    //取二个天空块，两臂
void Arm_SuckGround2(void);                 //取大地二层块，两臂
void Arm_SuckSpirit(void);                  //取灵石，只有左臂
void Arm_HomeAll(void);                     //回零，按当前状态决定先等大臂还是直接回
void Arm_EnterVertical(void);               //竖直摆放：先摆等待位，稳了右臂抬关节1，再放末端
void Arm_Suction_Toggle(void);              //左右气路一起切
void Arm_Suction_Left(void);                //只切左吸盘
void Arm_Suction_Right(void);               //只切右吸盘
void Arm_Suction_One(void);                 //单侧松开：先右后左
void Arm_SlideHome(void);                   //滑台回 0

#endif
