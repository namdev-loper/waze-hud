#include "protocol/hlp_protocol.h"

#include "bluetooth/ble_transport.h"
#include "config/device_config.h"
#include "display/layout.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "state/hud_state_store.h"
#include <cstdio>
#include <cstring>

namespace waze_hud {
namespace {
#ifndef WAZE_HUD_FIRMWARE_VERSION
#define WAZE_HUD_FIRMWARE_VERSION "development"
#endif
constexpr char kTag[] = "HLP";
constexpr TickType_t kStaleTimeout = pdMS_TO_TICKS(3000);

bool isNumeric(JsonVariantConst item) {
    return item.is<int>() || item.is<unsigned int>() || item.is<long>() ||
           item.is<unsigned long>() || item.is<double>() || item.is<float>();
}
}  // namespace

HlpProtocol &HlpProtocol::instance() {
    static HlpProtocol protocol;
    return protocol;
}

esp_err_t HlpProtocol::start() {
    hlp_receiver_init(&receiver_, frameEntry, this);
    const BaseType_t result = xTaskCreate(taskEntry, "hlp_protocol", 7168, this, 6, nullptr);
    ESP_RETURN_ON_FALSE(result == pdPASS, ESP_ERR_NO_MEM, kTag, "Protocol task allocation failed");
    return ESP_OK;
}

void HlpProtocol::taskEntry(void *context) {
    static_cast<HlpProtocol *>(context)->run();
    vTaskDelete(nullptr);
}

void HlpProtocol::frameEntry(const char *line, size_t length, void *context) {
    static_cast<HlpProtocol *>(context)->handleFrame(line, length);
}

void HlpProtocol::sendEntry(const char *line, void *) {
    const esp_err_t result = BleTransport::instance().sendLine(line);
    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE)
        ESP_LOGW(kTag, "HLP transmit failed: %s", esp_err_to_name(result));
}

void HlpProtocol::run() {
    BleEvent event;
    for (;;) {
        if (BleTransport::instance().receive(event, pdMS_TO_TICKS(100))) {
            switch (event.kind) {
                case BleEventKind::Connected: {
                    HudState state{}; state.connected = true;
                    HudStateStore::instance().publish(state);
                    lastPeerActivity_ = xTaskGetTickCount();
                    break;
                }
                case BleEventKind::Disconnected: {
                    decoder_.resetSession();
                    hlp_receiver_init(&receiver_, frameEntry, this);
                    HudStateStore::instance().publish(HudState{});
                    break;
                }
                case BleEventKind::NotificationsEnabled:
                    sendDeviceDeclaration();
                    break;
                case BleEventKind::Data:
                    hlp_receiver_feed(&receiver_, event.bytes, event.length);
                    if (receiver_.oversized != lastOversized_) {
                        lastOversized_ = receiver_.oversized;
                        ESP_LOGW(kTag, "Dropped oversized HLP frame (total=%lu)", static_cast<unsigned long>(lastOversized_));
                    }
                    if (receiver_.malformed_utf8 != lastMalformedUtf8_) {
                        lastMalformedUtf8_ = receiver_.malformed_utf8;
                        ESP_LOGW(kTag, "Dropped malformed UTF-8 frame (total=%lu)", static_cast<unsigned long>(lastMalformedUtf8_));
                    }
                    break;
            }
        }
        HudState current = HudStateStore::instance().snapshot();
        if (current.connected && current.hasProducerState && lastPeerActivity_ != 0 &&
            xTaskGetTickCount() - lastPeerActivity_ > kStaleTimeout) {
            current.hasProducerState = false;
            current.signalStale = true;
            HudStateStore::instance().publish(current);
            ESP_LOGW(kTag, "HLP stream stale for 3 seconds");
        }
    }
}

void HlpProtocol::handleFrame(const char *line, size_t length) {
    if (length == 0) return;
    lastPeerActivity_ = xTaskGetTickCount();
    JsonDocument doc;
    if (deserializeJson(doc, line) != DeserializationError::Ok || !doc.is<JsonObjectConst>()) {
        ++malformedJson_;
        ESP_LOGW(kTag, "Dropped malformed JSON frame (total=%lu)", static_cast<unsigned long>(malformedJson_));
        return;
    }
    JsonObjectConst root = doc.as<JsonObjectConst>();
    JsonVariantConst version = root["v"];
    JsonVariantConst typeItem = root["t"];
    if (!isNumeric(version) || version.as<double>() != 1.0 || !typeItem.is<const char *>()) {
        ESP_LOGW(kTag, "Ignoring invalid/unsupported HLP envelope");
        return;
    }
    const char *type = typeItem.as<const char *>();

    // Heartbeat takes precedence over all configuration, decoding, and UI work.
    if (std::strcmp(type, "ping") == 0) {
        sendEntry("{\"v\":1,\"t\":\"pong\"}", nullptr);
        return;
    }

    if (std::strcmp(type, "error") == 0) {
        JsonVariantConst code = root["code"];
        JsonVariantConst detail = root["detail"];
        ESP_LOGE(kTag, "Peer protocol error: code=%s detail=%s",
                 code.is<const char *>() ? code.as<const char *>() : "(missing)",
                 detail.is<const char *>() ? detail.as<const char *>() : "(missing)");
        return;
    }

    HudState state = HudStateStore::instance().snapshot();
    bool changed = false;
    if (std::strcmp(type, "hi") == 0) {
        JsonVariantConst app = root["app"];
        JsonVariantConst appVersion = root["appv"];
        JsonVariantConst rate = root["rate"];
        ESP_LOGI(kTag, "Received hi: app=%s appv=%s rate=%d",
                 app.is<const char *>() ? app.as<const char *>() : "(missing)",
                 appVersion.is<const char *>() ? appVersion.as<const char *>() : "(missing)",
                 isNumeric(rate) ? rate.as<int>() : -1);
        changed = decoder_.handleHi(root, state);
        (void)DeviceConfig::instance().handleMessage(root, sendEntry, nullptr);
    } else if (std::strcmp(type, "s") == 0) {
        changed = decoder_.decodeState(root, state);
        if (changed && (++stateUpdates_ % 100U) == 0)
            ESP_LOGI(kTag, "Applied %lu state snapshots", static_cast<unsigned long>(stateUpdates_));
    } else if (std::strcmp(type, "bye") == 0) {
        JsonVariantConst reason = root["reason"];
        ESP_LOGW(kTag, "Peer sent bye: reason=%s",
                 reason.is<const char *>() ? reason.as<const char *>() : "(not supplied)");
        state.hasProducerState = false;
        changed = true;
    } else {
        (void)DeviceConfig::instance().handleMessage(root, sendEntry, nullptr);
    }
    if (changed) HudStateStore::instance().publish(state);
}

void HlpProtocol::sendDeviceDeclaration() {
    // Android requests a larger ATT MTU immediately after subscribing. Give
    // that procedure a brief chance to complete so the declaration is sent in
    // two large notifications instead of a burst of 20-byte fragments. This
    // remains well inside HLP's 500 ms declaration window.
    vTaskDelay(pdMS_TO_TICKS(150));
    char declaration[HLP_MAX_FRAME]{};
    const int declarationLength = std::snprintf(declaration, sizeof(declaration),
        "{\"v\":1,\"t\":\"dev\",\"name\":\"%s\",\"fw\":\""
        WAZE_HUD_FIRMWARE_VERSION "\","
        "\"proto\":[1],\"disp\":{\"w\":%d,\"h\":%d,\"color\":1},"
        "\"can\":[\"speed\",\"limit\",\"turn\",\"lanes\",\"street\",\"eta\",\"avgzone\",\"alerts\"],"
        "\"want\":{\"rate\":4,\"fields\":[\"nav\",\"spd\",\"lim\",\"over\",\"trn\",\"trn2\","
        "\"dst\",\"exit\",\"lan\",\"st\",\"st2\",\"eta\",\"rmin\",\"rm\",\"rkm\",\"avg\",\"avgL\",\"avgR\","
        "\"avgP\",\"alr\",\"alrD\",\"alrV\",\"alrS\",\"alrM\",\"alrs\"]},\"transport\":\"ble\"}",
        layout::DeviceName, layout::PhysicalWidth, layout::PhysicalHeight);
    if (declarationLength <= 0 || declarationLength >= static_cast<int>(sizeof(declaration))) {
        ESP_LOGE(kTag, "HLP dev declaration overflow");
        return;
    }
    sendEntry(declaration, nullptr);
    ESP_LOGI(kTag, "Sent HLP dev declaration requesting 4 Hz");
}

}  // namespace waze_hud
