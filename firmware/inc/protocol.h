/**
 * @file    protocol.h
 * @brief   两种串口帧（纯逻辑，不依赖任何硬件，可在 PC 上单测）
 *
 * 一、视觉帧：OpenMV → 前桥（master），6 字节
 *
 *   0     1     2      3      4       5
 *  0xAA  0x55  angleL angleH state  checksum
 *
 *  angle    : int16，单位 0.1°，正数表示线偏右
 *  state    : 位标志，见下方 ST_xxx
 *  checksum : 前 5 个字节逐字节异或
 *  固定 25Hz 发送，接收端超过 200ms 没收到就判定链路断开。
 *
 * 二、链路帧：前桥(master) → 后桥(slave)，8 字节
 *
 *   0     1     2      3      4      5     6      7
 *  0xAA  0x55  tgtLL tgtLH  tgtRL tgtRH state  checksum
 *
 *  tgtL/tgtR : int16，mm/s，这块板两个轮子的目标线速度
 *  state     : 原样转发视觉帧的 state，方便后桥调试时代替 LED 显示
 *  checksum  : 前 7 个字节逐字节异或
 *  固定 50Hz 发送，后桥超过 60ms 没收到就停车。
 *
 * 为什么链路帧直接发「轮速」而不是发 (vx, vy, ω)：
 *   逆解放在前桥做，后桥只管闭环，两块板之间少一层约定就少一处出错。
 *   后桥就算标定得跟前桥不一样也没关系——目标是 mm/s，PID 会自己补。
 *
 * 三、遥控帧：PC（或手柄）→ 前桥，9 字节
 *
 *   0     1     2     3     4     5     6     7     8
 *  0xAA  0x56  vxL   vxH   vyL   vyH   wL    wH  checksum
 *
 *  vx : int16，mm/s，正 = 前进
 *  vy : int16，mm/s，正 = 向左平移（麦轮的横移）
 *  w  : int16，度/秒，正 = 逆时针（左转）
 *  checksum : 前 8 个字节逐字节异或
 *
 *  帧头第二字节用 0x56 而不是 0x55，是为了和视觉帧在同一个串口上共存：
 *  解析器看到 AA 55 就知道是视觉帧（6 字节），看到 AA 56 就知道是遥控帧。
 *  这样「键盘开车」和「视觉巡线」可以插在同一个口上，谁在发就用谁。
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define PROTO_HEAD0         0xAAu
#define PROTO_HEAD1         0x55u
#define TELEOP_HEAD1        0x56u

/* ---- 视觉帧 ---- */
#define PROTO_BODY_LEN      5u      /* 帧头 2 + 数据 3，参与校验 */
#define PROTO_FRAME_LEN     6u

/* ---- 链路帧 ---- */
#define LINK_BODY_LEN       7u      /* 帧头 2 + 数据 5，参与校验 */
#define LINK_FRAME_LEN      8u

/* ---- 遥控帧 ---- */
#define TELEOP_BODY_LEN     8u      /* 帧头 2 + 数据 6，参与校验 */
#define TELEOP_FRAME_LEN    9u

/* ---- state 字段的位定义（两种帧共用） ---- */
#define ST_DIR_MASK         0x03u
#define ST_DIR_STRAIGHT     0x00u
#define ST_DIR_LEFT         0x01u
#define ST_DIR_RIGHT        0x02u
#define ST_DIR_UNKNOWN      0x03u

#define ST_TURN_AHEAD       0x04u   /* 即将进入急弯，请减速 */
#define ST_LINE_LOST        0x08u   /* 看不到线了 */
#define ST_TURN_DONE        0x10u   /* 出弯，可以恢复速度 */

/* ================================================================== */
/* 视觉帧                                                              */
/* ================================================================== */
typedef struct {
    int16_t  angle;         /* 最近一帧的角度（0.1°） */
    uint8_t  state;         /* 最近一帧的 state */
    uint8_t  has_frame;     /* 上电后是否成功收到过帧 */
    uint32_t last_ok_ms;    /* 最近一次正确帧的时间戳 */
    uint32_t frames_ok;
    uint32_t frames_bad;    /* 校验错/格式错的帧数 */

    /* 内部解析状态，外部不要动 */
    uint8_t  idx;
    uint8_t  buf[PROTO_BODY_LEN];
} proto_t;

void proto_init(proto_t *p);

/** 计算校验：对 data[0..len-1] 逐字节异或 */
uint8_t proto_checksum(const uint8_t *data, uint8_t len);

/** 组一帧，用于测试或主控回传 */
void proto_build(uint8_t out[PROTO_FRAME_LEN], int16_t angle, uint8_t state);

/**
 * @brief  喂一个字节进解析器
 * @return 1 = 收到一个完整且校验正确的帧（此时 p->angle/state 已更新）
 */
int proto_feed(proto_t *p, uint8_t byte, uint32_t now_ms);

/** 链路是否已超时 */
int proto_is_timed_out(const proto_t *p, uint32_t now_ms, uint32_t timeout_ms);

/* ================================================================== */
/* 链路帧                                                              */
/* ================================================================== */
typedef struct {
    int16_t  tgt_l;         /* 左轮目标 mm/s */
    int16_t  tgt_r;         /* 右轮目标 mm/s */
    uint8_t  state;
    uint8_t  has_frame;
    uint32_t last_ok_ms;
    uint32_t frames_ok;
    uint32_t frames_bad;

    uint8_t  idx;
    uint8_t  buf[LINK_BODY_LEN];
} link_t;

void link_init(link_t *p);

/** 组一帧链路帧（master 用） */
void link_build(uint8_t out[LINK_FRAME_LEN], int16_t tgt_l, int16_t tgt_r, uint8_t state);

/** 喂一个字节；返回 1 = 收到完整帧 */
int link_feed(link_t *p, uint8_t byte, uint32_t now_ms);

int link_is_timed_out(const link_t *p, uint32_t now_ms, uint32_t timeout_ms);

/* ================================================================== */
/* 遥控帧                                                              */
/* ================================================================== */
typedef struct {
    int16_t  vx;            /* mm/s，正 = 前进 */
    int16_t  vy;            /* mm/s，正 = 左移 */
    int16_t  w;             /* 度/秒，正 = 左转 */
    uint8_t  has_frame;
    uint32_t last_ok_ms;
    uint32_t frames_ok;
    uint32_t frames_bad;

    uint8_t  idx;
    uint8_t  buf[TELEOP_BODY_LEN];
} teleop_t;

void teleop_init(teleop_t *p);

/** 组一帧遥控帧（PC 端工具和测试用） */
void teleop_build(uint8_t out[TELEOP_FRAME_LEN], int16_t vx, int16_t vy, int16_t w);

/** 喂一个字节；返回 1 = 收到完整帧 */
int teleop_feed(teleop_t *p, uint8_t byte, uint32_t now_ms);

int teleop_is_timed_out(const teleop_t *p, uint32_t now_ms, uint32_t timeout_ms);

/* ================================================================== */
/* ASCII 帧（视觉A的 OpenMV 用这个）                                    */
/*                                                                    */
/*   <ang,off,flag>\n      50Hz，115200                                */
/*   ang  -45~45 度，正 = 车头偏右（需要往左打）                        */
/*   off  -60~60 像素，正 = 车偏赛道左侧（需要往右修正）                */
/*   flag 0 直道 / 1 左锐角 / 2 右锐角 / 3 左直角 / 4 右直角 / 99 丢线  */
/*                                                                    */
/* 固件同时支持二进制帧（AA 55，自家 vision/ 用）和这种 ASCII 帧。      */
/* 两个解析器各自只认自己的帧头，同一份字节流喂两遍即可，谁都不用改。   */
/* ================================================================== */
#define ASC_HEAD      '<'
#define ASC_END       '\n'
#define ASC_BUF_LEN   20

typedef struct {
    char     buf[ASC_BUF_LEN];
    uint8_t  len;
    uint8_t  active;
    int16_t  ang;
    int16_t  off;
    uint8_t  flag;
    uint32_t last_ms;
    uint32_t frames_ok;
    uint32_t frames_bad;
} asc_t;

void asc_init(asc_t *a);

/** 喂一个字节；返回 1 = 收到完整合法帧，-1 = 格式错，0 = 还没收完 */
int asc_feed(asc_t *a, uint8_t byte, uint32_t now_ms);

int asc_is_timed_out(const asc_t *a, uint32_t now_ms, uint32_t timeout_ms);

/** 最近一条被拒绝的 ASCII 行的原文（调试用，最多 ASC_BUF_LEN-1 字符）。
 *  正常情况下是空串；LED 一直中闪（收到字节但没有合法帧）时，
 *  把它打出来就能一眼看出视觉端到底发的是什么。 */
const char *asc_last_bad(void);

#endif /* PROTOCOL_H */
