/* ============================================================================
 * STM32F103CBT6 接收端 —— 热成像 160×120 伪彩图按原生 1:1 显示
 *
 * 数据来源：ESP32-S31（MAG160Core 热成像）经 SPI 逐行送来 8bit 调色板索引。
 * 一包 166 字节 = 6 字节头 + 160 字节索引，120 行一帧，8MHz。
 *
 * 本端职责：
 *   1. SPI2 从机 + DMA1_Channel4 收整包（从机没有流控，必须 DMA，否则 OVR 丢字节）
 *   2. 校验 magic / 行号 / 异或
 *   3. 查 s_palette 把 8bit 索引转 RGB565，按 160×120 原生 1:1 居中写屏
 *   4. 写 ILI9341（硬件 SPI1 @18MHz）
 *
 * 屏接线（沿用原工程 ili9341.h）：
 *   PA0=RES  PA1=CS  PA2=DC  PA5=SCK  PA7=SDI  PA4=LED(背光)
 *
 * 链路接线：
 *   PB13=SPI2_SCK  PB15=SPI2_MOSI  PB12=SPI2_NSS  PB10=READY(输出给 ESP32)
 *   GND 必须与 ESP32 共地
 *
 * 内存：STM32F103CBT6 只有 20KB SRAM,放不下 160×120 整帧（19200B）,
 * 所以按「一行一包」流送：收一行立刻放大查表写屏，不存整帧。
 *
 * 帧率估算：
 *   收包 166B @8MHz ≈ 166us，写屏 320B @18MHz ≈ 142us，
 *   串行 ≈ 378us/行 × 120 行 ≈ 45ms → 约 22fps，
 *   高于热成像源帧率 15fps，不会因为链路慢而丢帧。
 * ========================================================================== */

#include <stdbool.h>

#include "stm32f10x.h"
#include "delay.h"
#include "ili9341.h"
#include "link_proto.h"
#include "mode_glyphs.h"
#include "palette_table.h"

/* ---- READY 握手（PB10）---- */
#define LINK_READY_PORT   GPIOB
#define LINK_READY_PIN    GPIO_Pin_10

/* ---- DMA1_Channel4（SPI2_RX）寄存器位。
 * 加 LINK_ 前缀是为了避开 SPL 里已有同名宏导致的 macro redefined。
 *
 * ⚠ STM32F1 的 DMA_CCR 位序与 F0/F3/L4 不同，别凭印象写：
 *   bit0 EN, bit1 TCIE, bit2 HTIE, bit3 TEIE, bit4 DIR, bit5 CIRC,
 *   bit6 PINC, bit7 MINC, bit8:9 PSIZE, bit10:11 MSIZE
 * （写成 1<<10 会落到 MSIZE 上，MINC 没置位，165 字节全写进 s_pkt[0]。） ---- */
#define LINK_DMA_CCR_EN        (1UL << 0)
#define LINK_DMA_CCR_TCIE      (1UL << 1)
#define LINK_DMA_CCR_MINC      (1UL << 7)
#define LINK_DMA_ISR_TCIF4     (1UL << 13)
#define LINK_DMA_IFCR_CGIF4    (1UL << 12)
#define LINK_DMA_IFCR_CTCIF4   (1UL << 13)

/* ---- SPI2 寄存器位 ---- */
#define LINK_SPI_SR_RXNE       (1UL << 0)
#define LINK_SPI_CR1_SPE       (1UL << 6)
#define LINK_SPI_CR2_RXDMAEN   (1UL << 0)

/* 等包超时：约 150~200ms。太短会误判，太长则链路没接时顶栏不刷新 */
#define LINK_WAIT_GUARD        0x00200000UL

static uint8_t s_pkt[LINK_PKT_BYTES];

/* 一行像素：最大 160 像素 × 2 字节（高字节在前） */
static uint8_t s_row[160 * 2];

/* 输出→源列的映射表。现在按 160×120 原生 1:1 显示，不做放大：
 *   横屏 dir 0/2：160 输出列 ← 源 160 列
 *   竖屏 dir 1/3：120 输出列 ← 源 120 列（ESP32 已按 90° 转好）
 * 保留表结构，以后要再放大只改这里的初值即可。 */
static uint8_t s_map160[160];
static uint8_t s_map120[120];

/* 统计计数 */
static uint16_t n_ok, n_timeout, n_magic, n_xor, n_row;
static uint16_t s_rx_max;
static uint16_t n_frame;

/* --------------------------------------------------------------------------- */
/* 无 stdio 的十进制输出：把 v 写进 p，返回新位置 */
/* --------------------------------------------------------------------------- */
/* --------------------------------------------------------------------------- */
/* 初始化 */
/* --------------------------------------------------------------------------- */
static void link_gpio_init(void)
{
    GPIO_InitTypeDef gpio;
    uint16_t i;

    /* GPIOB 时钟：APB2 bit3；SPI2 = APB1 bit14；DMA1 = AHB bit0 */
    RCC->APB2ENR |= (1UL << 3);
    RCC->APB1ENR |= (1UL << 14);
    RCC->AHBENR  |= (1UL << 0);

    /* 从机侧的 SCK / MOSI / NSS 全部是输入，配上拉。
     * 上拉保证没接线时 NSS 保持高（未选中），不会收到垃圾数据。
     * F1 的外设输入直接取自引脚，输入模式下外设照样能读到，
     * 不需要（也不应该）配成 AF_PP —— AF_PP 是主机输出用的。 */
    gpio.GPIO_Pin   = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_15;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* PB10 = READY 输出 */
    gpio.GPIO_Pin   = LINK_READY_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    GPIO_ResetBits(LINK_READY_PORT, LINK_READY_PIN);

    /* SPI2 从机 mode 0：MSTR=0，CPOL=0，CPHA=0，DFF=0（8bit），
     * LSBFIRST=0（MSB 先），SSM=0（用硬件 NSS=PB12）。
     * CR1 最后只置 SPE，其余位保持 0，正好就是这个配置。 */
    SPI2->CR1     = 0;
    SPI2->CR2     = LINK_SPI_CR2_RXDMAEN;
    SPI2->I2SCFGR = 0;
    SPI2->CR1     = LINK_SPI_CR1_SPE;

    /* 1:1 映射表：输出第 i 列就是源第 i 列 */
    for (i = 0; i < 160; i++) {
        s_map160[i] = (uint8_t)i;
    }
    for (i = 0; i < 120; i++) {
        s_map120[i] = (uint8_t)i;
    }

    /* 独立看门狗：约 2s。主循环每轮喂狗，卡死自动复位。
     * LSI≈40kHz，分频 64 → 625Hz，重载 1250 → 2.0s。 */
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(1250);
    IWDG_ReloadCounter();
    IWDG_Enable();
}

/* 武装接收：DMA1_Channel4 收 LINK_PKT_BYTES 字节，外设→内存，内存递增 */
static void link_dma_arm(void)
{
    DMA1_Channel4->CCR   = 0;
    DMA1->IFCR           = LINK_DMA_IFCR_CGIF4;
    DMA1_Channel4->CPAR  = (uint32_t)(&SPI2->DR);
    DMA1_Channel4->CMAR  = (uint32_t)s_pkt;
    DMA1_Channel4->CNDTR = LINK_PKT_BYTES;
    DMA1_Channel4->CCR   = LINK_DMA_CCR_MINC | LINK_DMA_CCR_TCIE | LINK_DMA_CCR_EN;
}

/* 收一整包：武装 DMA → 拉高 READY → 等 TCIF4 → 立刻拉低 READY。
 * 返回 0 成功，1 超时。 */
static uint8_t link_recv_packet(void)
{
    uint32_t guard;

    /* 清上一包残留。OVR 必须「先读 DR 再读 SR」才能清掉 */
    if (SPI2->SR & LINK_SPI_SR_RXNE) {
        (void)SPI2->DR;
    }
    (void)SPI2->SR;
    (void)SPI2->DR;

    link_dma_arm();
    GPIO_SetBits(LINK_READY_PORT, LINK_READY_PIN);

    guard = LINK_WAIT_GUARD;
    while ((DMA1->ISR & LINK_DMA_ISR_TCIF4) == 0) {
        if (--guard == 0) {
            uint16_t got = (uint16_t)(LINK_PKT_BYTES - DMA1_Channel4->CNDTR);
            if (got > s_rx_max) {
                s_rx_max = got;
            }
            DMA1_Channel4->CCR = 0;
            DMA1->IFCR = LINK_DMA_IFCR_CGIF4;
            GPIO_ResetBits(LINK_READY_PORT, LINK_READY_PIN);

            /* 主机中途断流时 SPI2 可能停在 OVR 锁死状态，按手册顺序清一次 */
            (void)SPI2->SR;
            (void)SPI2->DR;
            SPI2->CR1 = 0;
            SPI2->CR1 = LINK_SPI_CR1_SPE;
            return 1;
        }
    }

    GPIO_ResetBits(LINK_READY_PORT, LINK_READY_PIN);
    DMA1_Channel4->CCR = 0;
    DMA1->IFCR = LINK_DMA_IFCR_CTCIF4;

    /* 完成时也要记一笔：CNDTR 归零说明 165 字节全收到了。
     * 这条以前只在超时分支里更新，导致"收满了但校验没过"时 R 一直显示 0，
     * 看起来像没收到任何东西。 */
    s_rx_max = LINK_PKT_BYTES;

    return 0;
}

/* 整包异或应为 0 */
static uint8_t pkt_xor_ok(void)
{
    uint32_t i;
    uint8_t x = 0;

    for (i = 0; i < LINK_PKT_BYTES; i++) {
        x ^= s_pkt[i];
    }
    return (x == 0);
}

/* 把一行索引查表转 RGB565（高字节在前），1:1 输出 */
static void expand_row(const uint8_t *src, const uint8_t *map, uint16_t dst_w)
{
    uint16_t x;

    for (x = 0; x < dst_w; x++) {
        uint16_t c = s_palette[src[map[x]]];
        s_row[x * 2]     = (uint8_t)(c >> 8);
        s_row[x * 2 + 1] = (uint8_t)(c & 0xFF);
    }
}

/* 画一个 24×24 的汉字（1bpp，3 字节/行）。
 * 逐行拼成 RGB565 再用 LCD_DrawRGB565Row 一次写出去，
 * 比逐像素开窗快两个数量级。 */
static void draw_glyph24(uint16_t x, uint16_t y, const uint8_t *g,
                         uint16_t fg, uint16_t bg)
{
    uint8_t rb[24 * 2];
    uint8_t r, c;

    for (r = 0; r < 24; r++) {
        const uint8_t *m = g + (uint16_t)r * 3;
        for (c = 0; c < 24; c++) {
            uint16_t col = ((m[c >> 3] >> (7 - (c & 7))) & 1) ? fg : bg;
            rb[c * 2]     = (uint8_t)(col >> 8);
            rb[c * 2 + 1] = (uint8_t)(col & 0xFF);
        }
        LCD_DrawRGB565Row(x, (uint16_t)(y + r), 24, rb);
    }
}

/* 顶部留白区显示当前模式「铁红」——与「单 ESP32」版本显示一致。
 * top_h 是顶部留白高度，由当前方向决定（横屏 70、竖屏 40）。 */
static void show_mode(uint16_t top_h)
{
    uint16_t y;
    uint16_t x0;

    LCD_FillArea(0, 0, LCD_WIDTH, top_h, BLACK);

    if (top_h < 26) return;                 /* 留白不够就不画，避免压到图像 */
    y  = (uint16_t)((top_h - 24) / 2);
    x0 = (uint16_t)((LCD_WIDTH - 48) / 2);

    draw_glyph24(x0,      y, s_mode_glyphs[MG_TIE],  WHITE, BLACK);
    draw_glyph24(x0 + 24, y, s_mode_glyphs[MG_HONG], WHITE, BLACK);
}

/* --------------------------------------------------------------------------- */
int main(void)
{
    uint8_t started = 0;
    static uint8_t last_dir = 0;   /* 上一次的方向，变化时整屏重来 */

    delay_init();
    LCD_Init();
    LCD_Fill(BLACK);

    link_gpio_init();

    /* 开机先按横屏布局画一次模式名，图像区以下留白 */
    show_mode(LINK_DISP_Y);
    LCD_ShowString(2, 300, "waiting ESP32...", WHITE, BLACK, 1);

    while (1)
    {
        uint8_t row, dir;
        uint16_t rows, dst_w, disp_h, ox, oy, top_h, y, y0, y1;
        const uint8_t *map;
        bool rot;

        IWDG_ReloadCounter();

        if (link_recv_packet() != 0) {
            if (n_timeout < 0xFFFF) n_timeout++;
            continue;
        }

        /* magic */
        if (s_pkt[0] != LINK_MAGIC1 || s_pkt[1] != LINK_MAGIC2) {
            if (n_magic < 0xFFFF) n_magic++;
            continue;
        }

        /* 异或 */
        if (!pkt_xor_ok()) {
            if (n_xor < 0xFFFF) n_xor++;
            continue;
        }

        dir = s_pkt[4];
        if (dir >= LINK_DIR_COUNT) dir = LINK_DIR_0;
        rot    = (dir == LINK_DIR_90 || dir == LINK_DIR_270);
        rows   = rot ? LINK_PIX_W : LINK_PIX_H;      /* 源行数 160 / 120 */
        dst_w  = rot ? 120 : 160;                    /* 原生 1:1，不放大 */
        ox     = rot ? 60 : 40;                       /* 在 240 宽屏上居中 */
        oy     = rot ? 40 : LINK_DISP_Y;             /* 竖屏 40，横屏 70 */
        disp_h = rot ? 160 : LINK_DISP_H;            /* 竖屏 160，横屏 120 */
        top_h  = oy;
        map    = rot ? s_map120 : s_map160;

        /* 方向变了：整屏重来，否则四周会残留下上一方向的图像 */
        if (dir != last_dir) {
            last_dir = dir;
            LCD_Fill(BLACK);
            show_mode(top_h);
            if (!started) {
                LCD_ShowString(2, 300, "waiting ESP32...", WHITE, BLACK, 1);
            }
        }

        /* 行号 */
        row = s_pkt[3];
        if (row >= rows) {
            if (n_row < 0xFFFF) n_row++;
            continue;
        }

        if (n_ok < 0xFFFF) n_ok++;

        /* 收到第一行就把提示擦掉 */
        if (!started) {
            started = 1;
            LCD_FillArea(0, 288, LCD_WIDTH, LCD_HEIGHT - 288, BLACK);
        }

        expand_row(s_pkt + LINK_HDR_BYTES, map, dst_w);

        /* 源第 row 行铺到目标行 [y0, y1)。
         * 当前 disp_h == rows，所以 y1 = y0 + 1，即 1:1；
         * 以后要再放大，只需改 disp_h，这里不用动。 */
        y0 = (uint16_t)(((uint32_t)row * disp_h) / rows);
        y1 = (uint16_t)((((uint32_t)row + 1u) * disp_h) / rows);
        if (y1 <= y0) y1 = (uint16_t)(y0 + 1u);
        for (y = y0; y < y1 && (uint16_t)(oy + y) < LCD_HEIGHT; y++) {
            LCD_DrawRGB565Row(ox, (uint16_t)(oy + y), dst_w, s_row);
        }

        /* 一帧收齐，只计数，不再刷屏 */
        if (row == rows - 1) {
            if (n_frame < 0xFFFF) n_frame++;
        }
    }
}
