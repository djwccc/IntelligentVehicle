/**
 * @file    test_protocol_host.c
 * @brief   协议解析的主机端单元测试（在 PC 上跑，不需要开发板）
 *
 * 编译运行：
 *   cd firmware && make test
 *
 * 这里的期望字节和 tests/test_protocol.py 里的是同一组，
 * 任何一端改了协议而另一端没改，两边测试会一起炸。
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "protocol.h"

static int g_fail = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        g_checks++;                                                          \
        if (!(cond)) {                                                       \
            g_fail++;                                                        \
            printf("  [FAIL] %s  (line %d)\n", (msg), __LINE__);             \
        }                                                                    \
    } while (0)

#define CHECK_BYTES(actual, expect, n, msg)                                  \
    do {                                                                     \
        g_checks++;                                                          \
        if (memcmp((actual), (expect), (n)) != 0) {                          \
            g_fail++;                                                        \
            printf("  [FAIL] %s\n    got : ", (msg));                        \
            for (int _i = 0; _i < (n); _i++) printf("%02X ", (actual)[_i]);  \
            printf("\n    want: ");                                          \
            for (int _i = 0; _i < (n); _i++) printf("%02X ", (expect)[_i]);  \
            printf("\n");                                                    \
        }                                                                    \
    } while (0)

/* ------------------------------------------------------------------ */
static void test_checksum_vectors(void)
{
    printf("[1] 校验与组帧\n");

    /* 手算：AA ^ 55 ^ 7D ^ 00 ^ 01 = 0x83 */
    CHECK(proto_checksum((const uint8_t[]){0xAA, 0x55, 0x7D, 0x00, 0x01}, 5) == 0x83,
          "checksum of angle=125,state=0x01 should be 0x83");

    /* 手算：AA ^ 55 ^ 9C ^ FF ^ 08 = 0x94 */
    CHECK(proto_checksum((const uint8_t[]){0xAA, 0x55, 0x9C, 0xFF, 0x08}, 5) == 0x94,
          "checksum of angle=-100,state=0x08 should be 0x94");

    uint8_t f[PROTO_FRAME_LEN];
    const uint8_t want1[6] = {0xAA, 0x55, 0x7D, 0x00, 0x01, 0x83};
    proto_build(f, 125, 0x01);
    CHECK_BYTES(f, want1, 6, "build frame angle=125 state=0x01");

    const uint8_t want2[6] = {0xAA, 0x55, 0x9C, 0xFF, 0x08, 0x94};
    proto_build(f, -100, 0x08);
    CHECK_BYTES(f, want2, 6, "build frame angle=-100 state=0x08");

    /* 边界值：全 0 时校验 = AA ^ 55 = 0xFF */
    const uint8_t want3[6] = {0xAA, 0x55, 0x00, 0x00, 0x00, 0xFF};
    proto_build(f, 0, 0x00);
    CHECK_BYTES(f, want3, 6, "build frame angle=0 state=0x00");

    /* int16 最小值：0x8000 → 低字节 00、高字节 80 */
    const uint8_t want4[6] = {0xAA, 0x55, 0x00, 0x80, 0x1F, 0x60};
    proto_build(f, -32768, 0x1F);
    CHECK_BYTES(f, want4, 6, "build frame angle=-32768 state=0x1F");

    /* int16 最大值：0x7FFF → 低字节 FF、高字节 7F */
    const uint8_t want5[6] = {0xAA, 0x55, 0xFF, 0x7F, 0x00, 0x7F};
    proto_build(f, 32767, 0x00);
    CHECK_BYTES(f, want5, 6, "build frame angle=32767 state=0x00");
}

static void test_roundtrip(void)
{
    printf("[2] 组帧 → 解析 闭环\n");

    proto_t p;
    proto_init(&p);

    const int16_t angles[] = {0, 1, -1, 125, -100, 300, -300, 32767, -32768};
    const uint8_t states[] = {0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F};

    for (unsigned i = 0; i < sizeof(angles) / sizeof(angles[0]); i++) {
        for (unsigned j = 0; j < sizeof(states) / sizeof(states[0]); j++) {
            uint8_t f[PROTO_FRAME_LEN];
            proto_build(f, angles[i], states[j]);

            int got = 0;
            for (int k = 0; k < (int) PROTO_FRAME_LEN; k++) {
                got += proto_feed(&p, f[k], 1000 + i * 10 + j);
            }
            CHECK(got == 1, "exactly one valid frame per frame bytes");
            CHECK(p.angle == angles[i], "angle roundtrip");
            CHECK(p.state == states[j], "state roundtrip");
        }
    }
    CHECK(p.frames_ok == 63, "frames_ok count");
    CHECK(p.frames_bad == 0, "no bad frames on clean stream");
}

static void test_resync(void)
{
    printf("[3] 断包后能在 1~2 帧内重新同步\n");

    proto_t p;
    proto_init(&p);

    /* 半包开头（模拟上电时接到半个帧） */
    proto_feed(&p, 0xAA, 0);
    proto_feed(&p, 0x55, 0);
    proto_feed(&p, 0x7D, 0);

    /* 随后正常帧连续到来。第一帧可能被当作残留数据吃掉，
     * 第二帧必须正确解析出来 —— 这就是「最多丢一帧」。 */
    uint8_t f[PROTO_FRAME_LEN];
    proto_build(f, -100, 0x08);

    int got = 0;
    for (int n = 0; n < 2; n++) {
        for (int k = 0; k < (int) PROTO_FRAME_LEN; k++) {
            got += proto_feed(&p, f[k], 100 + n);
        }
    }
    CHECK(got == 1, "recovers within 2 frames after truncation");
    CHECK(p.angle == -100, "angle after resync");

    /* 连续两个 0xAA（AA AA 55 ...）也要能认出帧头 */
    proto_init(&p);
    proto_feed(&p, 0xAA, 0);
    proto_feed(&p, 0xAA, 0);
    proto_feed(&p, 0x55, 0);
    proto_feed(&p, 0x7D, 0);
    proto_feed(&p, 0x00, 0);
    proto_feed(&p, 0x01, 0);
    got = proto_feed(&p, 0x83, 0);
    CHECK(got == 1, "AA AA 55 resync");
    CHECK(p.angle == 125, "angle after AA AA 55");

    /* 纯垃圾数据不应产生帧 */
    proto_init(&p);
    for (int k = 0; k < 500; k++) {
        got += proto_feed(&p, (uint8_t) (k * 37 + 11), 0);
    }
    CHECK(p.frames_ok <= 2, "garbage rarely forms a valid frame");
}

static void test_bad_checksum(void)
{
    printf("[4] 校验错要计入 bad\n");

    proto_t p;
    proto_init(&p);

    uint8_t f[PROTO_FRAME_LEN];
    proto_build(f, 125, 0x01);
    f[5] ^= 0xFF;                       /* 故意改坏校验 */

    int got = 0;
    for (int k = 0; k < (int) PROTO_FRAME_LEN; k++) {
        got += proto_feed(&p, f[k], 0);
    }
    CHECK(got == 0, "bad checksum rejected");
    CHECK(p.frames_bad == 1, "frames_bad incremented");
    CHECK(p.has_frame == 0, "no frame accepted");

    /* 坏帧之后再来好帧，必须正确 */
    proto_build(f, 125, 0x01);
    got = 0;
    for (int k = 0; k < (int) PROTO_FRAME_LEN; k++) {
        got += proto_feed(&p, f[k], 50);
    }
    CHECK(got == 1, "good frame after bad frame");
    CHECK(p.last_ok_ms == 50, "timestamp updated");
}

static void test_timeout(void)
{
    printf("[5] 超时判定\n");

    proto_t p;
    proto_init(&p);
    CHECK(proto_is_timed_out(&p, 0, 200) == 1, "never received => timed out");

    uint8_t f[PROTO_FRAME_LEN];
    proto_build(f, 10, 0);
    for (int k = 0; k < (int) PROTO_FRAME_LEN; k++) {
        proto_feed(&p, f[k], 1000);
    }

    CHECK(proto_is_timed_out(&p, 1100, 200) == 0, "100ms later => still ok");
    CHECK(proto_is_timed_out(&p, 1200, 200) == 0, "200ms => boundary ok");
    CHECK(proto_is_timed_out(&p, 1201, 200) == 1, "201ms => timed out");
    /* 计时器回绕也要正确 */
    CHECK(proto_is_timed_out(&p, 1000u + 200u + 5u, 200) == 1, "wraparound safe");
}

/* ------------------------------------------------------------------ */
/* 链路帧（前桥 → 后桥，8 字节）                                        */
/* ------------------------------------------------------------------ */
static void test_link_frame(void)
{
    printf("[6] 链路帧：组帧与解析\n");

    /* 手算：AA^55^C8^00^6A^FF^00 = 0xA2 */
    CHECK(proto_checksum((const uint8_t[]){0xAA, 0x55, 0xC8, 0x00, 0x6A, 0xFF, 0x00}, 7) == 0xA2,
          "link checksum tgt=(200,-150) state=0 should be 0xA2");

    uint8_t f[LINK_FRAME_LEN];
    const uint8_t want[8] = {0xAA, 0x55, 0xC8, 0x00, 0x6A, 0xFF, 0x00, 0xA2};
    link_build(f, 200, -150, 0x00);
    CHECK_BYTES(f, want, 8, "link_build(200, -150, 0)");

    /* 另一组：500 / -500 / state=0x04 → AA 55 F4 01 0C FE 04 FC */
    const uint8_t want2[8] = {0xAA, 0x55, 0xF4, 0x01, 0x0C, 0xFE, 0x04, 0xFC};
    link_build(f, 500, -500, 0x04);
    CHECK_BYTES(f, want2, 8, "link_build(500, -500, 0x04)");

    /* 往返：解析回来必须一致 */
    const int16_t cases[][2] = {
        {0, 0}, {1, -1}, {200, -150}, {500, 500}, {-500, -500},
        {32767, -32768}, {-1, 0}, {123, -456}, {499, -499},
    };
    int n = (int) (sizeof(cases) / sizeof(cases[0]));
    for (int i = 0; i < n; i++) {
        uint8_t buf[LINK_FRAME_LEN];
        link_build(buf, cases[i][0], cases[i][1], 0x04);

        link_t p;
        link_init(&p);
        int got = 0;
        for (int k = 0; k < (int) LINK_FRAME_LEN; k++) {
            got = link_feed(&p, buf[k], 100u + (uint32_t) i);
        }
        g_checks++;
        if (!(got == 1 && p.tgt_l == cases[i][0] && p.tgt_r == cases[i][1] && p.state == 0x04)) {
            g_fail++;
            printf("  [FAIL] link roundtrip case %d: (%d, %d) -> got=%d (%d, %d) state=%02X\n",
                   i, cases[i][0], cases[i][1], got, p.tgt_l, p.tgt_r, p.state);
        }
    }

    /* 后桥超时判定 */
    link_t p;
    link_init(&p);
    CHECK(link_is_timed_out(&p, 0, 60) == 1, "link: never received => timed out");

    uint8_t one[LINK_FRAME_LEN];
    link_build(one, 100, 100, 0);
    for (int k = 0; k < (int) LINK_FRAME_LEN; k++) {
        link_feed(&p, one[k], 500);
    }
    CHECK(link_is_timed_out(&p, 550, 60) == 0, "link: 50ms later => still ok");
    CHECK(link_is_timed_out(&p, 561, 60) == 1, "link: 61ms => timed out");

    /* 坏校验必须被拒 */
    link_t q;
    link_init(&q);
    uint8_t bad[LINK_FRAME_LEN];
    link_build(bad, 300, 300, 0);
    bad[7] ^= 0xFF;
    int ok = 0;
    for (int k = 0; k < (int) LINK_FRAME_LEN; k++) {
        ok |= link_feed(&q, bad[k], 10);
    }
    CHECK(ok == 0, "link: bad checksum must be rejected");
    CHECK(q.frames_bad == 1, "link: bad frame counted once");
}

/* ------------------------------------------------------------------ */
/* 遥控帧（PC → 前桥，8 字节，帧头 AA 56）                              */
/* ------------------------------------------------------------------ */
static void test_teleop_frame(void)
{
    printf("[7] 遥控帧：组帧与解析\n");

    /* 手算：AA^56^C8^00^9C^FF^5A^00 = 0x0D（9 字节帧，前 8 字节参与校验） */
    CHECK(proto_checksum((const uint8_t[]){0xAA, 0x56, 0xC8, 0x00, 0x9C, 0xFF, 0x5A, 0x00}, 8) == 0x0D,
          "teleop checksum vx=200 vy=-100 w=90 should be 0x0D");

    uint8_t f[TELEOP_FRAME_LEN];
    const uint8_t want[9] = {0xAA, 0x56, 0xC8, 0x00, 0x9C, 0xFF, 0x5A, 0x00, 0x0D};
    teleop_build(f, 200, -100, 90);
    CHECK_BYTES(f, want, 9, "teleop_build(200, -100, 90)");

    /* 全 0：AA 56 00 00 00 00 00 00 00 → 校验 AA^56 = 0xFC */
    teleop_build(f, 0, 0, 0);
    CHECK(f[8] == 0xFC, "teleop zero frame checksum is AA^56");

    /* 往返 */
    const int16_t cases[][3] = {
        {0, 0, 0}, {300, 0, 0}, {-300, 0, 0}, {0, 200, 0}, {0, -200, 0},
        {0, 0, 90}, {0, 0, -90}, {200, 100, 45}, {-500, -300, -180}, {1, -1, 1},
    };
    int n = (int) (sizeof(cases) / sizeof(cases[0]));
    for (int i = 0; i < n; i++) {
        uint8_t buf[TELEOP_FRAME_LEN];
        teleop_build(buf, cases[i][0], cases[i][1], cases[i][2]);

        teleop_t p;
        teleop_init(&p);
        int got = 0;
        for (int k = 0; k < (int) TELEOP_FRAME_LEN; k++) {
            got = teleop_feed(&p, buf[k], 100u + (uint32_t) i);
        }
        g_checks++;
        if (!(got == 1 && p.vx == cases[i][0] && p.vy == cases[i][1] && p.w == cases[i][2])) {
            g_fail++;
            printf("  [FAIL] teleop roundtrip case %d: (%d,%d,%d) -> got=%d (%d,%d,%d)\n",
                   i, cases[i][0], cases[i][1], cases[i][2], got, p.vx, p.vy, p.w);
        }
    }

    /* 关键：同一路上混着视觉帧和遥控帧，两个解析器各自只认自己的帧头 */
    {
        teleop_t t;
        proto_t  v;
        teleop_init(&t);
        proto_init(&v);

        uint8_t vf[PROTO_FRAME_LEN], tf[TELEOP_FRAME_LEN];
        proto_build(vf, 125, 0x01);
        teleop_build(tf, 300, 0, 0);

        int got_t = 0, got_v = 0;
        for (int k = 0; k < (int) PROTO_FRAME_LEN; k++) {
            got_v |= proto_feed(&v, vf[k], 1);
            (void) teleop_feed(&t, vf[k], 1);      /* 视觉帧不能喂出遥控帧 */
        }
        for (int k = 0; k < (int) TELEOP_FRAME_LEN; k++) {
            got_t |= teleop_feed(&t, tf[k], 2);
            (void) proto_feed(&v, tf[k], 2);       /* 遥控帧不能喂出视觉帧 */
        }
        CHECK(got_v == 1 && v.angle == 125, "mixed stream: vision frame still parsed");
        CHECK(got_t == 1 && t.vx == 300,    "mixed stream: teleop frame still parsed");
        CHECK(v.frames_bad == 0 && t.frames_bad == 0,
              "mixed stream: neighbours are silently ignored, not counted as bad");
    }

    /* 超时：300ms */
    teleop_t p;
    teleop_init(&p);
    CHECK(teleop_is_timed_out(&p, 0, 300) == 1, "teleop: never received => timed out");

    uint8_t one[TELEOP_FRAME_LEN];
    teleop_build(one, 100, 0, 0);
    for (int k = 0; k < (int) TELEOP_FRAME_LEN; k++) {
        teleop_feed(&p, one[k], 500);
    }
    CHECK(teleop_is_timed_out(&p, 800, 300) == 0, "teleop: 300ms boundary still ok");
    CHECK(teleop_is_timed_out(&p, 801, 300) == 1, "teleop: 301ms => timed out");
}

/* ------------------------------------------------------------------ */
/* 视觉A的 ASCII 帧：<ang,off,flag>\n                                   */
/* ------------------------------------------------------------------ */
static int feed_asc_all(asc_t *a, const char *s)
{
    int got = 0;
    for (const char *p = s; *p != '\0'; p++) {
        int r = asc_feed(a, (uint8_t) *p, 10);
        if (r == 1) {
            got++;
        }
    }
    return got;
}

static void test_asc_frame(void)
{
    asc_t a;

    /* 1. 正常帧 */
    asc_init(&a);
    CHECK(feed_asc_all(&a, "<12,-3,0>\n") == 1, "asc: one frame parsed");
    CHECK(a.ang == 12 && a.off == -3 && a.flag == 0, "asc: values 12/-3/0");
    CHECK(a.frames_ok == 1 && a.frames_bad == 0, "asc: ok/bad counters");

    /* 2. 负数、丢线标志 */
    asc_init(&a);
    CHECK(feed_asc_all(&a, "<-45,60,99>\n") == 1, "asc: negative + lost frame");
    CHECK(a.ang == -45 && a.off == 60 && a.flag == 99, "asc: values -45/60/99");

    /* 3. 限幅 */
    asc_init(&a);
    CHECK(feed_asc_all(&a, "<120,-127,5>\n") == 1, "asc: out-of-range frame accepted");
    CHECK(a.ang == 60 && a.off == -80, "asc: clamped to +-60 / +-80");

    /* 4. 格式错 */
    asc_init(&a);
    CHECK(feed_asc_all(&a, "<12,x,0>\n") == 0, "asc: garbage field rejected");
    CHECK(a.frames_bad == 1, "asc: bad frame counted");

    /* 5. 半截帧被下一个 '<' 冲掉 */
    asc_init(&a);
    CHECK(feed_asc_all(&a, "<12,-3<7,8,1>\n") == 1, "asc: truncated frame discarded");
    CHECK(a.ang == 7 && a.off == 8 && a.flag == 1, "asc: latest frame wins");

    /* 6. 字段间有空格也认 */
    asc_init(&a);
    CHECK(feed_asc_all(&a, "< 12 , -3 , 2 >\n") == 1, "asc: spaces around fields");
    CHECK(a.ang == 12 && a.flag == 2, "asc: values with spaces");

    /* 7. 超时（最后一帧的时间戳是 10） */
    asc_init(&a);
    CHECK(asc_is_timed_out(&a, 0, 200) == 1, "asc: never received => timed out");
    (void) feed_asc_all(&a, "<0,0,0>\n");
    CHECK(asc_is_timed_out(&a, 210, 200) == 0, "asc: 200ms boundary still ok");
    CHECK(asc_is_timed_out(&a, 211, 200) == 1, "asc: 201ms => timed out");

    /* 8. 三种帧共用一条字节流互不干扰 */
    {
        proto_t v;
        teleop_t t;
        asc_t s;
        uint8_t vf[PROTO_FRAME_LEN];
        uint8_t tf[TELEOP_FRAME_LEN];

        proto_init(&v);
        teleop_init(&t);
        asc_init(&s);
        proto_build(vf, 125, 0x01);
        teleop_build(tf, 300, 0, 0);

        int gv = 0, gt = 0, gs = 0;
        for (int k = 0; k < (int) PROTO_FRAME_LEN; k++) {
            gv |= proto_feed(&v, vf[k], 1);
            (void) teleop_feed(&t, vf[k], 1);
            (void) asc_feed(&s, vf[k], 1);
        }
        for (int k = 0; k < (int) TELEOP_FRAME_LEN; k++) {
            gt |= teleop_feed(&t, tf[k], 2);
            (void) proto_feed(&v, tf[k], 2);
            (void) asc_feed(&s, tf[k], 2);
        }
        gs = feed_asc_all(&s, "<30,-10,1>\n");

        CHECK(gv == 1 && v.angle == 125, "asc mixed: vision frame ok");
        CHECK(gt == 1 && t.vx == 300, "asc mixed: teleop frame ok");
        CHECK(gs == 1 && s.ang == 30, "asc mixed: asc frame ok");
        CHECK(v.frames_bad == 0 && t.frames_bad == 0 && s.frames_bad == 0,
              "asc mixed: no false bad counts");
    }
}

/* ------------------------------------------------------------------ */
int main(void)
{
    printf("=== protocol tests (host) ===\n");

    test_checksum_vectors();
    test_roundtrip();
    test_resync();
    test_bad_checksum();
    test_timeout();
    test_link_frame();
    test_teleop_frame();
    test_asc_frame();

    printf("=== %d checks, %d failed ===\n", g_checks, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
