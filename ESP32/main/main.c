/* ============================================================================
 * ESP32-S31 热成像采集端
 *
 * MAG160Core 热成像模组插板载 USB-A 口（原生 USB 2.0 HS OTG，作 Host）。
 * ESP32 采帧、查温度表、生成 256 色伪彩索引、叠加最高/最低温标注，
 * 再按行通过 SPI 把 160×120 的 8bit 索引图送给 STM32F103CBT6，
 * 由 STM32 查调色板、放大到 240×180、驱动 ILI9341 显示。
 *
 * 链路引脚（CB V1.1 P1 排针）：SCK=IO9 MOSI=IO8 CS=IO12 READY=IO15
 * 详见 link_proto.h 与 docs/接线说明.md
 * ========================================================================== */

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "thermal_preview.h"

static const char *TAG = "APP";

void app_main(void)
{
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "MAG160 THERMAL SENDER  BUILD: %s %s", __DATE__, __TIME__);
    ESP_LOGI(TAG, "========================================");

    esp_err_t err = thermal_run();

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "热成像链路失败: %s；检查 USB-A 供电与 SPI 接线",
                 esp_err_to_name(err));
    }

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
