#ifndef __LINK_PROTO_H
#define __LINK_PROTO_H

#include <stdint.h>

/* ============================================================================
 * ESP32-S31 -> STM32F103CBT6 热成像画面传输协议（SPI 版，两端必须逐字一致）
 *
 * 一包 = 一整行「伪彩索引」，共 166 字节（ESP32 一次 SPI 事务发完，CS 包住整包）：
 *   [0]   0xA5        magic1
 *   [1]   0x5A        magic2（双 magic，便于错位后重新同步）
 *   [2]   frame_id    帧号 0~255 循环，仅调试用
 *   [3]   row         行号
 *   [4]   dir         当前显示方向 0~3（见下方 LINK_DIR_* 定义）
 *   [5]   xor         magic1 ^ magic2 ^ frame_id ^ row ^ dir ^ 160 字节索引
 *                      —— 凑成「整包 166 字节异或 == 0」，STM32 端按此校验
 *   [6..165]          160 个 8bit 调色板索引（0~255，不是 RGB565）
 *                      dir=0/2 时 160 字节全用；dir=1/3 时只有前 120 字节有效，
 *                      其余填 0 —— 保持包长固定，STM32 的 DMA 长度不用动态改。
 *
 * 为什么传「已经旋转好的图」而不是让 STM32 转：
 *   旋转需要整帧缓冲（160×120 = 19200 字节），STM32F103CBT6 只有 20KB SRAM，
 *   加上包缓冲和栈就超了。ESP32 有 PSRAM，旋转在这里做，STM32 只管按行放大写屏。
 *
 * 为什么传索引而不是 RGB565：
 *   热成像伪彩本质只有 256 色。传索引 1 字节/像素，带宽直接减半。
 *   240×180 RGB565 要 86400 字节/帧（8MHz 下 87ms，只有 8fps，必然丢帧）；
 *   160×120 索引只要 19200 字节/帧（8MHz 下 20ms），放大交给 STM32 顺手做。
 *   实测链路可到 16fps 以上，超过热成像 15fps 源帧率，不再丢帧。
 *
 * 调色板索引约定（两端必须一致，见 palette_table.h）：
 *   0   ~ 253   铁红渐变（黑 → 深紫 → 红 → 橙 → 黄 → 白）
 *   254         亮橙，最高温十字与数字
 *   255         青色，最低温十字与数字
 *   十字/数字的 1px 描边固定用索引 0（黑）
 *
 * 物理层：SPI mode 0（CPOL=0 / CPHA=0），MSB first，8 bit，ESP32 为主机。
 *
 * 接线（目标板：慧勤智远 ESP32-S31 CB V1.1，P1 排针）：
 *   ESP32 IO9  (SCK   输出) -> STM32 PB13 (SPI2_SCK)
 *   ESP32 IO8  (MOSI  输出) -> STM32 PB15 (SPI2_MOSI)
 *   ESP32 IO12 (CS    输出) -> STM32 PB12 (SPI2_NSS)
 *   ESP32 IO15 (READY 输入) <- STM32 PB10 (READY 输出)
 *   GND 共地（必须接，否则高速时钟全是误码）
 *
 * 握手：
 *   1. STM32 把 SPI2-RX 的 DMA 武装成 166 字节，然后拉高 READY
 *   2. ESP32 等 READY=1 -> CS 拉低 -> 送出 166 字节 -> CS 拉高
 *   3. STM32 的 DMA 收满立刻拉低 READY，校验 + 查表放大 + 写屏，再回到第 1 步
 * ========================================================================== */

/* 源画幅 160×120（热成像原生分辨率） */
#define LINK_PIX_W        160u
#define LINK_PIX_H        120u
#define LINK_ROW_BYTES    160u
#define LINK_HDR_BYTES    6u
#define LINK_PKT_BYTES    (LINK_HDR_BYTES + LINK_ROW_BYTES)  /* 166 */

/* 显示方向：按键循环切换
 *   dir 0：原样      160×120 → 240×180  @ (0,70)
 *   dir 1：顺时针90° 120×160 → 180×240  @ (30,40)
 *   dir 2：180°      160×120 → 240×180  @ (0,70)（内容已翻转）
 *   dir 3：逆时针90° 120×160 → 180×240  @ (30,40)（内容已翻转）
 * 旋转在 ESP32 端完成，STM32 只按 dir 选写屏区域和行宽。 */
#define LINK_DIR_0        0u
#define LINK_DIR_90       1u
#define LINK_DIR_180      2u
#define LINK_DIR_270      3u
#define LINK_DIR_COUNT    4u

#define LINK_MAGIC1       0xA5u
#define LINK_MAGIC2       0x5Au

/* 特殊索引（与 palette_table.h 对应） */
#define LINK_IDX_BORDER   0u      /* 描边：黑 */
#define LINK_IDX_MAX      254u    /* 最高温：亮橙 */
#define LINK_IDX_MIN      255u    /* 最低温：青 */

/* STM32 端放大后的显示布局（240×320 竖屏）
 *
 * 横屏方向(dir 0/2)：源 160×120 → 240×180 @ (0,70)，横纵均 1.5 倍，不变形
 * 竖屏方向(dir 1/3)：源 120×160 → 180×240 @ (30,40)，横纵均 1.5 倍，不变形
 * 顶部留白放中文模式名「铁红」：横屏 70px、竖屏 40px。
 * 图像区以外全部留黑，不再显示调试数据。 */
#define LINK_DISP_W       240u
#define LINK_DISP_H       180u
#define LINK_DISP_Y       70u

/* ESP32 主机时钟。
 * 8MHz 是杜邦线下的稳妥值：166B/行 = 166us，120 行 = 19.8ms，
 * 加上 STM32 写屏 38ms，一帧约 58ms ≈ 17fps，超过热成像 15fps 源帧率。
 * STM32 从机上限 18MHz，提到 16MHz 能到 26fps，但杜邦线误码率上升，不建议。 */
#define LINK_SPI_HZ       8000000UL

#endif
