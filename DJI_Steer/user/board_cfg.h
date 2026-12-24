#ifndef __BOARD_CFG_H__
#define __BOARD_CFG_H__

// 2026/12/24 大疆小板与舵轮小板混合 TYPE分舵轮和大疆 也就是HELM和DJI   
//一般舵轮数量都是一个 其它的根据电机数量进行更改即可

// 板型标识，供其他代码判断
#define BOARD_HELM   0
#define BOARD_DJI    1

#define HELM_1

#ifdef HELM_1
#define BOARD_TYPE      BOARD_HELM
#define BOARD_ID        1U
#define HELM_OFFSET_DEG 1.12f
#define HELM_RATIO      57.6f
#define DJI_MOTOR_NUM   1U

#elif defined(HELM_2)
#define BOARD_TYPE      BOARD_HELM
#define BOARD_ID        2U
#define HELM_OFFSET_DEG 90.14f
#define HELM_RATIO      57.6f
#define DJI_MOTOR_NUM   1U

#elif defined(HELM_3)
#define BOARD_TYPE      BOARD_HELM
#define BOARD_ID        3U
#define HELM_OFFSET_DEG 0.13f
#define HELM_RATIO      57.6f
#define DJI_MOTOR_NUM   1U

#elif defined(HELM_4)
#define BOARD_TYPE      BOARD_HELM
#define BOARD_ID        4U
#define HELM_OFFSET_DEG -90.25f
#define HELM_RATIO      57.6f
#define DJI_MOTOR_NUM   1U

#elif defined(DJI_1)
#define BOARD_TYPE      BOARD_DJI
#define BOARD_ID        5U
#define DJI_MODEL       DJI_MODEL_3508
#define DJI_RATIO       19.2032f
#define DJI_MOTOR_NUM   3U

#elif defined(DJI_2)
#define BOARD_TYPE      BOARD_DJI
#define BOARD_ID        6U
#define DJI_MODEL       DJI_MODEL_2006
#define DJI_RATIO       36.0f
#define DJI_MOTOR_NUM   3U
#endif

#endif


