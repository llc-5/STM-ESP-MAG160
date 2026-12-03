# STM-ESP-MAG160

MAG160Core 热成像模组 → ESP32-S31 CB V1.1 → STM32F103CBT6 → ILI9341 的显示方案。

ESP32 通过 USB Host 读取 160×120 的 16bit 原始热成像帧，完成 FFC、温度查表、
伪彩索引生成、十字/温度叠加和方向旋转；再通过 SPI 逐行把 8bit 调色板索引发给 STM32。
STM32 用 SPI2 + DMA 收包，查调色板、最近邻放大后写入 ILI9341。

## 目录

- `接线说明.md` —— 完整接线表、协议、布局和故障排查
- `ESP32/` —— ESP-IDF 工程（发送端）
  - `main/thermal_preview.c` —— USB 取流、测温、伪彩、叠加、旋转、SPI 发送
  - `main/temp_lut.h` —— 温度双线性查表
  - `main/link_proto.h` —— 两端共用的链路协议
- `STM32/` —— Keil MDK 工程（接收/显示端）
  - `User/main.c` —— SPI2 从机 DMA 接收、校验、查表、放大、写屏
  - `User/link_proto.h` —— 与 ESP32 端逐字一致
  - `User/palette_table.h` —— 256 色铁红调色板（254/255 为高低温标记）
  - `User/mode_glyphs.h` —— 24×24 中文模式名字模「铁红」
- `Tools/` —— 串口监视与读取脚本

## 链路要点

- 物理层：SPI mode 0、MSB first、8bit、8MHz，ESP32 主机 / STM32 从机
- 接线：`IO9→PB13(SCK)`、`IO8→PB15(MOSI)`、`IO12→PB12(CS)`、`IO15←PB10(READY)`，必须共地
- 按键：ESP32 `IO56` 接按键到 GND（内部上拉），循环切换 0°/90°/180°/270°
- 数据：166 字节/包 = 6 字节头 + 160 字节索引；头为 `A5 5A 帧号 行号 方向 异或`
- 校验：整包 166 字节异或为 0
- 显示：160×120 原生 1:1 居中；横屏 160×120 @ (40,70)，竖屏 120×160 @ (60,40)，顶部黑色留白显示中文「铁红」

## 编译与烧录

ESP32（需要 ESP-IDF 6.2）：

```bash
idf.py build
idf.py -p COM9 flash monitor
```

STM32：用 Keil MDK 打开 `STM32/Project.uvprojx`，完整重新编译后自行烧录。
屏幕方向由 `STM32/User/ili9341.h` 的 `LCD_MADCTL_VALUE` 决定，当前为 `0x48`
（竖屏 + X 补偿 + BGR），不要改成 `0x08`，否则「铁红」会左右镜像。

## 注意

- 热成像插 ESP32 的 USB-A 口；该口 5V 由 COM 口（USB-C）供电，必须先给板子供电。
- 温度表只覆盖 raw 24000~36000（约 -7.4 ~ 53.3℃）。高温目标会让探测器饱和到
  65535，此时显示值是被表上限夹住的数字，不代表真实温度。
