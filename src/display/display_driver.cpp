#include "display/display_driver.h"

#include "config/device_config.h"
#include "esp_check.h"
#include "esp_log.h"
#include <TFT_eSPI.h>
#include <algorithm>
#include <cstdlib>

namespace waze_hud {
namespace {

// Pin and ST7789 settings are supplied by platformio.ini.
TFT_eSPI sTft;

void mapPoint(int x, int y, int &outX, int &outY) {
    int tx = x;
    int ty = y;
    if (DisplayDriver::instance().rotated180()) {
        tx = layout::PhysicalWidth - 1 - tx;
        ty = layout::PhysicalHeight - 1 - ty;
    }
    if (DisplayDriver::instance().mirrored()) {
        tx = layout::PhysicalWidth - 1 - tx;
    }
    outX = tx;
    outY = ty;
}
}  // namespace

DisplayDriver &DisplayDriver::instance() {
    static DisplayDriver driver;
    return driver;
}

bool DisplayDriver::mirrored() const { return mirrored_; }
bool DisplayDriver::rotated180() const { return rotated180_; }

esp_err_t DisplayDriver::init() {
    ESP_LOGI("DISPLAY", "Initializing ST7789 through TFT_eSPI at %dx%d",
             layout::PhysicalWidth, layout::PhysicalHeight);

    sTft.init();
    sTft.setRotation(0);
    sTft.setSwapBytes(true);
    sTft.fillScreen(0x0000);

    transformBuffer_ = static_cast<uint16_t *>(
        malloc(layout::MaxRegionPixels * sizeof(uint16_t)));
    if (transformBuffer_ == nullptr) {
        ESP_LOGE("DISPLAY", "Transform buffer allocation failed");
        return ESP_ERR_NO_MEM;
    }

    ready_ = true;
    ESP_RETURN_ON_ERROR(
        setInvertColor(DeviceConfig::instance().snapshot().invertColor),
        "DISPLAY", "Initial LCD color inversion setup failed");
    ESP_LOGI("DISPLAY", "Display ready at %dx%d",
             layout::PhysicalWidth, layout::PhysicalHeight);
    return ESP_OK;
}

esp_err_t DisplayDriver::drawRegion(const Rect &region, uint16_t *pixels) {
    ESP_RETURN_ON_FALSE(ready_ && pixels != nullptr, ESP_ERR_INVALID_STATE,
                        "DISPLAY", "Display is not ready");
    ESP_RETURN_ON_FALSE(
        region.x >= 0 && region.y >= 0 &&
            region.width > 0 && region.height > 0 &&
            region.x + region.width <= layout::PhysicalWidth &&
            region.y + region.height <= layout::PhysicalHeight,
        ESP_ERR_INVALID_ARG, "DISPLAY", "Invalid dirty region");
    ESP_RETURN_ON_FALSE(transformBuffer_ != nullptr, ESP_ERR_INVALID_STATE,
                        "DISPLAY", "Transform buffer unavailable");

    int destX0 = layout::PhysicalWidth;
    int destY0 = layout::PhysicalHeight;
    int destX1 = -1;
    int destY1 = -1;

    for (int y = 0; y < region.height; ++y) {
        for (int x = 0; x < region.width; ++x) {
            int ox = 0, oy = 0;
            mapPoint(region.x + x, region.y + y, ox, oy);
            destX0 = std::min(destX0, ox);
            destY0 = std::min(destY0, oy);
            destX1 = std::max(destX1, ox);
            destY1 = std::max(destY1, oy);
        }
    }

    const int destWidth = destX1 - destX0 + 1;
    const int destHeight = destY1 - destY0 + 1;
    ESP_RETURN_ON_FALSE(
        destWidth == region.width && destHeight == region.height,
        ESP_ERR_INVALID_SIZE, "DISPLAY", "Invalid transformed dirty region");
    ESP_RETURN_ON_FALSE(
        static_cast<size_t>(destWidth) * destHeight <= layout::MaxRegionPixels,
        ESP_ERR_INVALID_SIZE, "DISPLAY", "Dirty region exceeds transform buffer");

    for (int y = 0; y < region.height; ++y) {
        for (int x = 0; x < region.width; ++x) {
            int ox = 0, oy = 0;
            mapPoint(region.x + x, region.y + y, ox, oy);
            transformBuffer_[(oy - destY0) * destWidth + (ox - destX0)] =
                pixels[y * region.width + x];
        }
    }

    sTft.pushImage(destX0, destY0, destWidth, destHeight, transformBuffer_);
    return ESP_OK;
}

esp_err_t DisplayDriver::setBrightness(uint8_t percent) {
    currentBrightness_ = percent > 100 ? 100 : percent;
    return ESP_OK;  // No controllable backlight GPIO on this board.
}

esp_err_t DisplayDriver::setBacklightPin(uint8_t pin) {
    (void)pin;
    return ESP_OK;
}

esp_err_t DisplayDriver::setOrientation(bool mirrored, bool rotated180) {
    ESP_RETURN_ON_FALSE(ready_, ESP_ERR_INVALID_STATE,
                        "DISPLAY", "Display is not ready");
    mirrored_ = mirrored;
    rotated180_ = rotated180;
    return ESP_OK;
}

esp_err_t DisplayDriver::setInvertColor(bool invert) {
    ESP_RETURN_ON_FALSE(ready_, ESP_ERR_INVALID_STATE,
                        "DISPLAY", "Display is not ready");
    inverted_ = invert;
    // This glass needs INVON for normal colors: RGB565 0x0000 must be driven
    // through inversion to appear black (matches reference firmware polarity).
    sTft.invertDisplay(!invert);
    return ESP_OK;
}

}  // namespace waze_hud
