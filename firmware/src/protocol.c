/**
 * @file    protocol.c
 * @brief   串口帧解析状态机（视觉帧 6 字节 / 链路帧 8 字节）
 *
 * 为什么用状态机而不是「找帧头 + 取 N 字节」：
 *   串口是字节流，可能断在半包、也可能把一个帧头当成数据。
 *   逐字节推进的状态机天然支持任意位置重新同步，不会因为丢一个字节
 *   就永久错位。
 *
 * 两种帧结构一样，只有长度不同，所以共用 frame_feed()。
 */
#include "protocol.h"

enum { FEED_MORE = 0, FEED_OK = 1, FEED_BAD = -1 };

/**
 * @param idx       解析进度（0=找帧头1，1=找帧头2，2..body_len-1=收数据，==body_len=等校验）
 * @param buf       帧缓冲
 * @param body_len  参与校验的字节数（含 2 个帧头）
 * @param head1     第二个帧头字节（视觉/链路是 0x55，遥控是 0x56）
 */
static int frame_feed(uint8_t *idx, uint8_t *buf, uint8_t body_len, uint8_t head1,
                      uint8_t byte)
{
    switch (*idx) {
    case 0:
        if (byte == PROTO_HEAD0) {
            buf[0] = byte;
            *idx = 1;
        }
        break;

    case 1:
        if (byte == head1) {
            buf[1] = byte;
            *idx = 2;
        } else if (byte != PROTO_HEAD0) {
            *idx = 0;           /* 不是帧头也不是重复的 AA，重新找 */
        }
        /* byte == 0xAA 时保持 idx=1，处理 AA AA 55 这种情况 */
        break;

    default:
        if (*idx < body_len) {
            buf[*idx] = byte;
            (*idx)++;
        } else {
            if (byte != proto_checksum(buf, body_len)) {
                /* 校验错说明错位了。如果这个字节恰好是帧头，就从它开始重新找，
                 * 能少丢一个字节；否则回到初始状态整体重来。 */
                if (byte == PROTO_HEAD0) {
                    buf[0] = byte;
                    *idx = 1;
                } else {
                    *idx = 0;
                }
                return FEED_BAD;
            }
            *idx = 0;
            return FEED_OK;
        }
        break;
    }
    return FEED_MORE;
}

/* ------------------------------------------------------------------ */
uint8_t proto_checksum(const uint8_t *data, uint8_t len)
{
    uint8_t x = 0;
    for (uint8_t i = 0; i < len; i++) {
        x ^= data[i];
    }
    return x;
}

static void put_i16(uint8_t *out, int16_t v)
{
    out[0] = (uint8_t) ((uint16_t) v & 0xFFu);
    out[1] = (uint8_t) (((uint16_t) v >> 8) & 0xFFu);
}

static int16_t get_i16(const uint8_t *in)
{
    return (int16_t) ((uint16_t) in[0] | ((uint16_t) in[1] << 8));
}

/* ================================================================== */
/* 视觉帧                                                              */
/* ================================================================== */
void proto_init(proto_t *p)
{
    p->angle = 0;
    p->state = ST_DIR_UNKNOWN;
    p->has_frame = 0;
    p->last_ok_ms = 0;
    p->frames_ok = 0;
    p->frames_bad = 0;
    p->idx = 0;
    for (uint8_t i = 0; i < PROTO_BODY_LEN; i++) {
        p->buf[i] = 0;
    }
}

void proto_build(uint8_t out[PROTO_FRAME_LEN], int16_t angle, uint8_t state)
{
    out[0] = PROTO_HEAD0;
    out[1] = PROTO_HEAD1;
    put_i16(&out[2], angle);
    out[4] = state;
    out[5] = proto_checksum(out, PROTO_BODY_LEN);
}

int proto_feed(proto_t *p, uint8_t byte, uint32_t now_ms)
{
    int r = frame_feed(&p->idx, p->buf, PROTO_BODY_LEN, PROTO_HEAD1, byte);

    if (r == FEED_BAD) {
        p->frames_bad++;
        return 0;
    }
    if (r == FEED_OK) {
        p->frames_ok++;
        p->last_ok_ms = now_ms;
        p->has_frame = 1;
        p->angle = get_i16(&p->buf[2]);
        p->state = p->buf[4];
        return 1;
    }
    return 0;
}

int proto_is_timed_out(const proto_t *p, uint32_t now_ms, uint32_t timeout_ms)
{
    if (!p->has_frame) {
        return 1;
    }
    return (uint32_t) (now_ms - p->last_ok_ms) > timeout_ms;
}

/* ================================================================== */
/* 链路帧                                                              */
/* ================================================================== */
void link_init(link_t *p)
{
    p->tgt_l = 0;
    p->tgt_r = 0;
    p->state = 0;
    p->has_frame = 0;
    p->last_ok_ms = 0;
    p->frames_ok = 0;
    p->frames_bad = 0;
    p->idx = 0;
    for (uint8_t i = 0; i < LINK_BODY_LEN; i++) {
        p->buf[i] = 0;
    }
}

void link_build(uint8_t out[LINK_FRAME_LEN], int16_t tgt_l, int16_t tgt_r, uint8_t state)
{
    out[0] = PROTO_HEAD0;
    out[1] = PROTO_HEAD1;
    put_i16(&out[2], tgt_l);
    put_i16(&out[4], tgt_r);
    out[6] = state;
    out[7] = proto_checksum(out, LINK_BODY_LEN);
}

int link_feed(link_t *p, uint8_t byte, uint32_t now_ms)
{
    int r = frame_feed(&p->idx, p->buf, LINK_BODY_LEN, PROTO_HEAD1, byte);

    if (r == FEED_BAD) {
        p->frames_bad++;
        return 0;
    }
    if (r == FEED_OK) {
        p->frames_ok++;
        p->last_ok_ms = now_ms;
        p->has_frame = 1;
        p->tgt_l = get_i16(&p->buf[2]);
        p->tgt_r = get_i16(&p->buf[4]);
        p->state = p->buf[6];
        return 1;
    }
    return 0;
}

int link_is_timed_out(const link_t *p, uint32_t now_ms, uint32_t timeout_ms)
{
    if (!p->has_frame) {
        return 1;
    }
    return (uint32_t) (now_ms - p->last_ok_ms) > timeout_ms;
}

/* ================================================================== */
/* 遥控帧                                                              */
/* ================================================================== */
void teleop_init(teleop_t *p)
{
    p->vx = 0;
    p->vy = 0;
    p->w = 0;
    p->has_frame = 0;
    p->last_ok_ms = 0;
    p->frames_ok = 0;
    p->frames_bad = 0;
    p->idx = 0;
    for (uint8_t i = 0; i < TELEOP_BODY_LEN; i++) {
        p->buf[i] = 0;
    }
}

void teleop_build(uint8_t out[TELEOP_FRAME_LEN], int16_t vx, int16_t vy, int16_t w)
{
    out[0] = PROTO_HEAD0;
    out[1] = TELEOP_HEAD1;
    put_i16(&out[2], vx);
    put_i16(&out[4], vy);
    put_i16(&out[6], w);
    out[TELEOP_BODY_LEN] = proto_checksum(out, TELEOP_BODY_LEN);
}

int teleop_feed(teleop_t *p, uint8_t byte, uint32_t now_ms)
{
    int r = frame_feed(&p->idx, p->buf, TELEOP_BODY_LEN, TELEOP_HEAD1, byte);

    if (r == FEED_BAD) {
        p->frames_bad++;
        return 0;
    }
    if (r == FEED_OK) {
        p->frames_ok++;
        p->last_ok_ms = now_ms;
        p->has_frame = 1;
        p->vx = get_i16(&p->buf[2]);
        p->vy = get_i16(&p->buf[4]);
        p->w  = get_i16(&p->buf[6]);
        return 1;
    }
    return 0;
}

int teleop_is_timed_out(const teleop_t *p, uint32_t now_ms, uint32_t timeout_ms)
{
    if (!p->has_frame) {
        return 1;
    }
    return (uint32_t) (now_ms - p->last_ok_ms) > timeout_ms;
}

/* ==================================================================== */
/* ASCII 帧：<ang,off,flag>\n                                           */
/*                                                                      */
/* 视觉A用 OpenMV 的 uart.write("<12,-3,0>\n") 发这种文本帧。文本帧没有 */
/* 校验，但它自带起止符，错帧最多影响一行，不会像二进制那样错位后连着 */
/* 解析出一串假帧，所以在这个场景里够用。                                */
/* ==================================================================== */

void asc_init(asc_t *a)
{
    a->len       = 0U;
    a->active    = 0U;
    a->ang       = 0;
    a->off       = 0;
    a->flag      = 0U;
    a->last_ms   = 0U;
    a->frames_ok = 0U;
    a->frames_bad = 0U;
    a->buf[0]    = '\0';
}

/** 跳过空格/制表符 */
static const char *asc_skip_space(const char *s)
{
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    return s;
}

/** 解析一个可带正负号的十进制整数；返回下一个字符位置，失败返回 NULL */
static const char *asc_parse_int(const char *s, int *out)
{
    int sign = 1;
    int val  = 0;
    int digits = 0;

    s = asc_skip_space(s);
    if (*s == '-') {
        sign = -1;
        s++;
    } else if (*s == '+') {
        s++;
    }
    while (*s >= '0' && *s <= '9') {
        val = val * 10 + (*s - '0');
        s++;
        digits++;
        if (digits > 6) {
            return 0;           /* 太长了，肯定不是合法数据 */
        }
    }
    if (digits == 0) {
        return 0;
    }
    *out = sign * val;
    return s;
}

/* 最近一条被拒绝的行，纯调试用 */
static char g_asc_bad[ASC_BUF_LEN];

const char *asc_last_bad(void)
{
    return g_asc_bad;
}

static void asc_remember_bad(const char *s)
{
    uint8_t i = 0;
    while (s[i] != '\0' && i < (ASC_BUF_LEN - 1U)) {
        g_asc_bad[i] = s[i];
        i++;
    }
    g_asc_bad[i] = '\0';
}

int asc_feed(asc_t *a, uint8_t byte, uint32_t now_ms)
{
    if (byte == (uint8_t) ASC_HEAD) {
        /* 收到 '<' 就重开一帧，之前半截的数据直接丢掉 */
        a->active = 1U;
        a->len    = 0U;
        return 0;
    }
    if (!a->active) {
        return 0;
    }

    if (byte == (uint8_t) ASC_END) {
        const char *p;
        int ang = 0;
        int off = 0;
        int flag = 0;

        a->active      = 0U;
        a->buf[a->len] = '\0';

        /* 视觉A的帧是 <ang,off,flag>，行尾还带一个 '>' 和可能的 '\r'，
         * 统一从尾部剥掉，剩下的就是三个用逗号隔开的整数。 */
        while (a->len > 0U) {
            const char c = a->buf[a->len - 1U];
            if (c == '\r' || c == ' ' || c == '\t' || c == '>') {
                a->len--;
                a->buf[a->len] = '\0';
            } else {
                break;
            }
        }

        p = asc_parse_int(a->buf, &ang);
        p = (p != 0) ? asc_skip_space(p) : 0;
        if (p != 0 && *p == ',') {
            p = asc_parse_int(p + 1, &off);
            p = (p != 0) ? asc_skip_space(p) : 0;
            if (p != 0 && *p == ',') {
                p = asc_parse_int(p + 1, &flag);
                p = (p != 0) ? asc_skip_space(p) : 0;
                if (p != 0 && (*p == '\0')) {
                    /* 限幅：视觉端万一算出离谱的数，也不能把控制环拉爆 */
                    if (ang > 60)  { ang = 60; }
                    if (ang < -60) { ang = -60; }
                    if (off > 80)  { off = 80; }
                    if (off < -80) { off = -80; }
                    if (flag < 0)  { flag = 0; }
                    if (flag > 127) { flag = 127; }

                    a->ang     = (int16_t) ang;
                    a->off     = (int16_t) off;
                    a->flag    = (uint8_t) flag;
                    a->last_ms = now_ms;
                    a->frames_ok++;
                    return 1;
                }
            }
        }

        a->frames_bad++;
        asc_remember_bad(a->buf);
        return -1;
    }

    if (a->len < (ASC_BUF_LEN - 1U)) {
        a->buf[a->len++] = (char) byte;
        return 0;
    }

    /* 超长：这行不要了，等下一个 '<' */
    a->buf[a->len] = '\0';
    asc_remember_bad(a->buf);
    a->active = 0U;
    a->frames_bad++;
    return -1;
}

int asc_is_timed_out(const asc_t *a, uint32_t now_ms, uint32_t timeout_ms)
{
    if (a->frames_ok == 0U) {
        return 1;
    }
    return (uint32_t) (now_ms - a->last_ms) > timeout_ms;
}
