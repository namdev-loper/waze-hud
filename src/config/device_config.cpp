#include "config/device_config.h"

#include "display/display_driver.h"
#include "esp_check.h"
#include "esp_log.h"
#include "nvs.h"
#include "state/hud_state_store.h"
#include <cmath>
#include <cstring>
#include <functional>

namespace waze_hud {
namespace {
constexpr char kTag[] = "CONFIG";
constexpr char kNamespace[] = "hud_cfg";
constexpr int kItemCount = 10;
constexpr uint32_t kSchemaRevision = 8;
constexpr size_t kJsonOutSize = 480;

bool validBrightness(int value) {
    return value >= 10 && value <= 100 && ((value - 10) % 5) == 0;
}

struct PendingTransaction {
    bool active{false};
    uint32_t id{0};
    uint32_t mask{0};
    int count{0};
    DeviceSettings draft{};
};
PendingTransaction pending;
uint32_t lastTransaction = 0;
bool lastTransactionOk = false;
uint32_t lastTransactionRevision = 0;

void sendDoc(JsonDocument &doc, HlpSendLine send, void *context) {
    if (!send) return;
    char line[kJsonOutSize];
    const size_t length = serializeJson(doc, line, sizeof(line) - 1);
    line[length] = '\0';
    send(line, context);
}

void sendAck(uint32_t tx, bool ok, uint32_t revision, const char *field,
             const char *error, HlpSendLine send, void *context) {
    JsonDocument doc;
    doc["v"] = 1;
    doc["t"] = "cfg_ack";
    doc["tx"] = tx;
    doc["ok"] = ok;
    if (ok) doc["rev"] = revision;
    if (field) doc["field"] = field;
    if (error) doc["error"] = error;
    sendDoc(doc, send, context);
}

bool isNumeric(JsonVariantConst item) {
    return item.is<int>() || item.is<unsigned int>() || item.is<long>() ||
           item.is<unsigned long>() || item.is<double>() || item.is<float>();
}

bool exactInteger(JsonVariantConst item, int minimum, int maximum, int &result) {
    if (!isNumeric(item)) return false;
    const double value = item.as<double>();
    if (!std::isfinite(value) || std::floor(value) != value ||
        value < minimum || value > maximum) return false;
    result = static_cast<int>(value);
    return true;
}

esp_err_t saveSettings(const DeviceSettings &settings) {
    nvs_handle_t nvs;
    ESP_RETURN_ON_ERROR(nvs_open(kNamespace, NVS_READWRITE, &nvs), kTag, "NVS open failed");
    esp_err_t result = nvs_set_u8(nvs, "fixed_brt", settings.fixedBrightness ? 1 : 0);
    if (result == ESP_OK) result = nvs_set_u8(nvs, "brightness", settings.brightness);
    if (result == ESP_OK) result = nvs_set_u8(nvs, "theme", static_cast<uint8_t>(settings.theme));
    if (result == ESP_OK) result = nvs_set_u8(nvs, "invert_col", settings.invertColor ? 1 : 0);
    if (result == ESP_OK) result = nvs_set_u8(nvs, "mirror", settings.mirrorHud ? 1 : 0);
    if (result == ESP_OK) result = nvs_set_u8(nvs, "rotate", settings.rotateDisplay ? 1 : 0);
    if (result == ESP_OK) result = nvs_set_i8(nvs, "over_offset", settings.overspeedOffsetKmh);
    if (result == ESP_OK) result = nvs_set_i8(nvs, "offset_x", settings.offsetX);
    if (result == ESP_OK) result = nvs_set_i8(nvs, "offset_y", settings.offsetY);
    if (result == ESP_OK) result = nvs_set_u8(nvs, "bk_pin", settings.backlightPin);
    if (result == ESP_OK) result = nvs_set_u32(nvs, "revision", settings.revision);
    if (result == ESP_OK) result = nvs_set_u32(nvs, "schema_ver", kSchemaRevision);
    if (result == ESP_OK) result = nvs_commit(nvs);
    nvs_close(nvs);
    return result;
}

void sendConfigItem(HlpSendLine send, void *context, uint32_t revision,
                    const char *id, const char *kind, const char *label,
                    const std::function<void(JsonObject &)> &fill = nullptr) {
    JsonDocument doc;
    doc["v"] = 1;
    doc["t"] = "cfg_item";
    doc["rev"] = revision;
    doc["id"] = id;
    doc["kind"] = kind;
    doc["label"] = label;
    if (fill) {
        JsonObject rootObj = doc.as<JsonObject>();
        fill(rootObj);
    }
    sendDoc(doc, send, context);
}

bool producerSupportsConfig(JsonObjectConst root) {
    JsonVariantConst capsItem = root["caps"];
    if (!capsItem.is<JsonArrayConst>()) return false;
    for (JsonVariantConst entry : capsItem.as<JsonArrayConst>()) {
        if (entry.is<const char*>() &&
            std::strcmp(entry.as<const char *>(), "device_config") == 0) return true;
    }
    return false;
}

}  // namespace

DeviceConfig &DeviceConfig::instance() {
    static DeviceConfig config;
    return config;
}

esp_err_t DeviceConfig::init() {
    active_.brightness = WAZE_HUD_DEFAULT_BRIGHTNESS;
    nvs_handle_t nvs;
    const esp_err_t opened = nvs_open(kNamespace, NVS_READONLY, &nvs);
    if (opened == ESP_ERR_NVS_NOT_FOUND) {
        active_.revision = kSchemaRevision;
        (void)saveSettings(active_);
        ESP_LOGI(kTag, "Initialized default device configuration with schema revision %lu",
                 static_cast<unsigned long>(kSchemaRevision));
        return ESP_OK;
    }
    ESP_RETURN_ON_ERROR(opened, kTag, "NVS configuration open failed");
    uint8_t byte = 0;
    if (nvs_get_u8(nvs, "fixed_brt", &byte) == ESP_OK) active_.fixedBrightness = byte != 0;
    if (nvs_get_u8(nvs, "brightness", &byte) == ESP_OK) {
        if (validBrightness(byte)) active_.brightness = byte;
        else ESP_LOGW(kTag, "Ignoring stored brightness %u: not aligned to 5%% step", byte);
    }
    if (nvs_get_u8(nvs, "theme", &byte) == ESP_OK && byte <= static_cast<uint8_t>(UiTheme::Night))
        active_.theme = static_cast<UiTheme>(byte);
    // Panel uses inverted source polarity: invertColor=false maps to INVON,
    // which is the normal (black background) mode for this glass.
    active_.invertColor = false;
    if (nvs_get_u8(nvs, "mirror", &byte) == ESP_OK) active_.mirrorHud = byte != 0;
    if (nvs_get_u8(nvs, "rotate", &byte) == ESP_OK) active_.rotateDisplay = byte != 0;
    int8_t offset = 0;
    if (nvs_get_i8(nvs, "over_offset", &offset) == ESP_OK && offset >= -10 && offset <= 5)
        active_.overspeedOffsetKmh = offset;
    if (nvs_get_i8(nvs, "offset_x", &offset) == ESP_OK && offset >= -5 && offset <= 5) active_.offsetX = offset;
    if (nvs_get_i8(nvs, "offset_y", &offset) == ESP_OK && offset >= -5 && offset <= 5) active_.offsetY = offset;
    uint8_t bkPin = 0;
    if (nvs_get_u8(nvs, "bk_pin", &bkPin) == ESP_OK && (bkPin == 21 || bkPin == 27)) {
        active_.backlightPin = bkPin;
    } else {
        active_.backlightPin = 21;
    }
    (void)nvs_get_u32(nvs, "revision", &active_.revision);
    uint32_t storedSchemaRevision = 0;
    (void)nvs_get_u32(nvs, "schema_ver", &storedSchemaRevision);
    const bool migrateSchema = storedSchemaRevision < kSchemaRevision;
    if (migrateSchema) {
        if (active_.revision < kSchemaRevision) active_.revision = kSchemaRevision;
        else if (active_.revision != UINT32_MAX) ++active_.revision;
    }
    nvs_close(nvs);
    if (migrateSchema) {
        ESP_RETURN_ON_ERROR(saveSettings(active_), kTag, "NVS schema migration failed");
        ESP_LOGI(kTag, "Migrated configuration schema to %lu, revision %lu",
                 static_cast<unsigned long>(kSchemaRevision),
                 static_cast<unsigned long>(active_.revision));
    }
    ESP_LOGI(kTag, "Loaded revision %lu, fixedBrightness=%d, brightness=%u%%, invertColor=%d, backlightPin=%u",
             static_cast<unsigned long>(active_.revision), active_.fixedBrightness ? 1 : 0,
             active_.brightness, active_.invertColor ? 1 : 0, active_.backlightPin);
    return ESP_OK;
}

DeviceSettings DeviceConfig::snapshot() const {
    DeviceSettings copy;
    taskENTER_CRITICAL(&lock_);
    copy = active_;
    taskEXIT_CRITICAL(&lock_);
    return copy;
}

esp_err_t DeviceConfig::toggleRotation() {
    DeviceSettings candidate = snapshot();
    candidate.rotateDisplay = !candidate.rotateDisplay;
    ++candidate.revision;
    const esp_err_t saved = saveSettings(candidate);
    if (saved != ESP_OK) {
        ESP_LOGE(kTag, "Button rotation save failed: %s", esp_err_to_name(saved));
        return saved;
    }
    taskENTER_CRITICAL(&lock_);
    active_ = candidate;
    taskEXIT_CRITICAL(&lock_);
    ESP_LOGI(kTag, "Display rotation changed to %s, revision %lu",
             candidate.rotateDisplay ? "USB-right" : "USB-left",
             static_cast<unsigned long>(candidate.revision));
    HudStateStore::instance().refresh();
    return ESP_OK;
}

esp_err_t DeviceConfig::toggleMirror() {
    DeviceSettings candidate = snapshot();
    candidate.mirrorHud = !candidate.mirrorHud;
    ++candidate.revision;
    const esp_err_t saved = saveSettings(candidate);
    if (saved != ESP_OK) {
        ESP_LOGE(kTag, "Button mirror save failed: %s", esp_err_to_name(saved));
        return saved;
    }
    taskENTER_CRITICAL(&lock_);
    active_ = candidate;
    taskEXIT_CRITICAL(&lock_);
    ESP_LOGI(kTag, "HUD mirror changed to %s, revision %lu",
             candidate.mirrorHud ? "on" : "off",
             static_cast<unsigned long>(candidate.revision));
    HudStateStore::instance().refresh();
    return ESP_OK;
}

void DeviceConfig::publishSchema(HlpSendLine send, void *context) {
    const DeviceSettings settings = snapshot();
    JsonDocument doc;
    doc["v"] = 1;
    doc["t"] = "cfg_begin";
    doc["rev"] = settings.revision;
    doc["count"] = kItemCount;
    doc["title"] = "Cau hinh Waze HUD";
    sendDoc(doc, send, context);

    sendConfigItem(send, context, settings.revision, "fixed_brightness", "toggle",
                   "Co dinh do sang",
                   [&](JsonObject &o) { o["value"] = settings.fixedBrightness; });

    sendConfigItem(send, context, settings.revision, "brightness", "slider", "Do sang",
                   [&](JsonObject &o) {
                       o["value"] = settings.brightness;
                       o["min"] = 10;
                       o["max"] = 100;
                       o["step"] = 5;
                   });

    sendConfigItem(send, context, settings.revision, "theme", "selection", "Giao dien",
                   [&](JsonObject &o) {
                       const char *theme = settings.theme == UiTheme::Day ? "day"
                           : settings.theme == UiTheme::Night ? "night" : "auto";
                       o["value"] = theme;
                       JsonArray options = o["options"].to<JsonArray>();
                       const char *values[] = {"auto", "day", "night"};
                       const char *labels[] = {"Tu dong", "Ban ngay", "Ban dem"};
                       for (int i = 0; i < 3; ++i) {
                           JsonObject option = options.add<JsonObject>();
                           option["value"] = values[i];
                           option["label"] = labels[i];
                       }
                   });

    sendConfigItem(send, context, settings.revision, "invert_color", "toggle",
                   "Dao nguoc mau",
                   [&](JsonObject &o) { o["value"] = settings.invertColor; });

    sendConfigItem(send, context, settings.revision, "mirror_hud", "toggle",
                   "Phan chieu HUD",
                   [&](JsonObject &o) { o["value"] = settings.mirrorHud; });

    sendConfigItem(send, context, settings.revision, "rotate_display", "toggle",
                   "Xoay 180 do (USB ben phai)",
                   [&](JsonObject &o) { o["value"] = settings.rotateDisplay; });

    sendConfigItem(send, context, settings.revision, "overspeed_offset", "slider",
                   "Nguong canh bao toc do",
                   [&](JsonObject &o) {
                       o["value"] = settings.overspeedOffsetKmh;
                       o["min"] = -10;
                       o["max"] = 5;
                       o["step"] = 1;
                   });

    sendConfigItem(send, context, settings.revision, "offset_x", "integer", "Dich ngang",
                   [&](JsonObject &o) {
                       o["value"] = settings.offsetX;
                       o["min"] = -5;
                       o["max"] = 5;
                   });

    sendConfigItem(send, context, settings.revision, "offset_y", "integer", "Dich doc",
                   [&](JsonObject &o) {
                       o["value"] = settings.offsetY;
                       o["min"] = -5;
                       o["max"] = 5;
                   });

    sendConfigItem(send, context, settings.revision, "backlight_pin", "selection",
                   "Chan den nen (GPIO)",
                   [&](JsonObject &o) {
                       o["value"] = settings.backlightPin == 27 ? "27" : "21";
                       JsonArray options = o["options"].to<JsonArray>();
                       const char *values[] = {"21", "27"};
                       const char *labels[] = {"GPIO 21 (Mac dinh)", "GPIO 27 (Bien the)"};
                       for (int i = 0; i < 2; ++i) {
                           JsonObject option = options.add<JsonObject>();
                           option["value"] = values[i];
                           option["label"] = labels[i];
                       }
                   });

    JsonDocument end;
    end["v"] = 1;
    end["t"] = "cfg_end";
    end["rev"] = settings.revision;
    sendDoc(end, send, context);
    ESP_LOGI(kTag, "Published device configuration revision %lu",
             static_cast<unsigned long>(settings.revision));
}

bool DeviceConfig::handleMessage(JsonObjectConst root, HlpSendLine send, void *context) {
    JsonVariantConst typeItem = root["t"];
    if (!typeItem.is<const char *>()) return false;
    const char *type = typeItem.as<const char *>();
    if (std::strcmp(type, "hi") == 0) {
        if (producerSupportsConfig(root)) publishSchema(send, context);
        return false;  // hi must also reach the session decoder.
    }
    if (std::strcmp(type, "cfg_set_begin") == 0) {
        int txValue, revValue, countValue;
        if (!exactInteger(root["tx"], 1, INT32_MAX, txValue) ||
            !exactInteger(root["rev"], 1, INT32_MAX, revValue) ||
            !exactInteger(root["count"], 0, 32, countValue)) return true;
        const DeviceSettings current = snapshot();
        if (static_cast<uint32_t>(revValue) != current.revision || countValue != kItemCount) {
            sendAck(txValue, false, current.revision, nullptr, "schema revision/count mismatch", send, context);
            pending = {};
            return true;
        }
        pending = {true, static_cast<uint32_t>(txValue), 0, 0, current};
        return true;
    }
    if (std::strcmp(type, "cfg_set") == 0) {
        int txValue;
        JsonVariantConst idItem = root["id"];
        JsonVariantConst value = root["value"];
        if (!pending.active || !exactInteger(root["tx"], 1, INT32_MAX, txValue) ||
            static_cast<uint32_t>(txValue) != pending.id || !idItem.is<const char *>() ||
            value.isUnbound()) return true;
        const char *id = idItem.as<const char *>();
        uint32_t bit = 0;
        bool valid = true;
        int integer = 0;
        if (std::strcmp(id, "brightness") == 0) {
            bit = 1U << 0; valid = exactInteger(value, 10, 100, integer) && validBrightness(integer);
            if (valid) pending.draft.brightness = static_cast<uint8_t>(integer);
        } else if (std::strcmp(id, "theme") == 0) {
            bit = 1U << 1; valid = value.is<const char *>();
            if (valid && std::strcmp(value.as<const char *>(), "auto") == 0) pending.draft.theme = UiTheme::Auto;
            else if (valid && std::strcmp(value.as<const char *>(), "day") == 0) pending.draft.theme = UiTheme::Day;
            else if (valid && std::strcmp(value.as<const char *>(), "night") == 0) pending.draft.theme = UiTheme::Night;
            else valid = false;
        } else if (std::strcmp(id, "invert_color") == 0) {
            bit = 1U << 2; valid = value.is<bool>(); if (valid) pending.draft.invertColor = false;
        } else if (std::strcmp(id, "mirror_hud") == 0) {
            bit = 1U << 5; valid = value.is<bool>(); if (valid) pending.draft.mirrorHud = value.as<bool>();
        } else if (std::strcmp(id, "rotate_display") == 0) {
            bit = 1U << 6; valid = value.is<bool>(); if (valid) pending.draft.rotateDisplay = value.as<bool>();
        } else if (std::strcmp(id, "overspeed_offset") == 0) {
            bit = 1U << 7; valid = exactInteger(value, -10, 5, integer);
            if (valid) pending.draft.overspeedOffsetKmh = static_cast<int8_t>(integer);
        } else if (std::strcmp(id, "offset_x") == 0) {
            bit = 1U << 3; valid = exactInteger(value, -5, 5, integer); if (valid) pending.draft.offsetX = integer;
        } else if (std::strcmp(id, "offset_y") == 0) {
            bit = 1U << 4; valid = exactInteger(value, -5, 5, integer); if (valid) pending.draft.offsetY = integer;
        } else if (std::strcmp(id, "fixed_brightness") == 0) {
            bit = 1U << 8; valid = value.is<bool>(); if (valid) pending.draft.fixedBrightness = value.as<bool>();
        } else if (std::strcmp(id, "backlight_pin") == 0) {
            bit = 1U << 9; valid = value.is<const char *>();
            if (valid && std::strcmp(value.as<const char *>(), "21") == 0) pending.draft.backlightPin = 21;
            else if (valid && std::strcmp(value.as<const char *>(), "27") == 0) pending.draft.backlightPin = 27;
            else valid = false;
        } else valid = false;
        if ((pending.mask & bit) != 0) valid = false;
        if (!valid) {
            sendAck(pending.id, false, snapshot().revision, id, "invalid value", send, context);
            pending = {};
        } else { pending.mask |= bit; ++pending.count; }
        return true;
    }
    if (std::strcmp(type, "cfg_set_commit") == 0) {
        int txValue;
        if (!exactInteger(root["tx"], 1, INT32_MAX, txValue)) return true;
        if (!pending.active || static_cast<uint32_t>(txValue) != pending.id) {
            if (static_cast<uint32_t>(txValue) == lastTransaction)
                sendAck(lastTransaction, lastTransactionOk, lastTransactionRevision, nullptr,
                        lastTransactionOk ? nullptr : "previous transaction failed", send, context);
            return true;
        }
        if (pending.count != kItemCount || pending.mask != ((1U << kItemCount) - 1U)) {
            sendAck(pending.id, false, snapshot().revision, nullptr, "incomplete transaction", send, context);
            pending = {};
            return true;
        }
        const DeviceSettings current = snapshot();
        bool brightnessLocked = false;
        if (!pending.draft.fixedBrightness && pending.draft.brightness != current.brightness) {
            pending.draft.brightness = current.brightness;
            brightnessLocked = true;
        }

        // Apply the backlight pin to hardware before saving NVS and sending a
        // successful ACK.
        if (pending.draft.backlightPin != current.backlightPin) {
            const esp_err_t pinErr = DisplayDriver::instance().setBacklightPin(pending.draft.backlightPin);
            if (pinErr != ESP_OK) {
                ESP_LOGE(kTag, "Backlight pin config failed: %s", esp_err_to_name(pinErr));
                lastTransaction = pending.id;
                lastTransactionOk = false;
                lastTransactionRevision = current.revision;
                sendAck(pending.id, false, current.revision, nullptr, "Backlight pin config failed", send, context);
                pending = {};
                return true;
            }
        }

        pending.draft.revision++;
        const esp_err_t saved = saveSettings(pending.draft);
        lastTransaction = pending.id;
        lastTransactionOk = saved == ESP_OK;
        lastTransactionRevision = saved == ESP_OK ? pending.draft.revision : current.revision;
        if (saved == ESP_OK) {
            taskENTER_CRITICAL(&lock_); active_ = pending.draft; taskEXIT_CRITICAL(&lock_);
            sendAck(pending.id, true, pending.draft.revision, nullptr, nullptr, send, context);
            if (brightnessLocked) {
                publishSchema(send, context);
            }
            ESP_LOGI(kTag, "Committed configuration revision %lu", static_cast<unsigned long>(pending.draft.revision));
            HudStateStore::instance().refresh();
        } else {
            ESP_LOGE(kTag, "NVS commit failed: %s", esp_err_to_name(saved));
            if (pending.draft.backlightPin != current.backlightPin) {
                const esp_err_t rbErr = DisplayDriver::instance().setBacklightPin(current.backlightPin);
                if (rbErr != ESP_OK) {
                    ESP_LOGE(kTag, "CRITICAL: Backlight pin rollback to %u failed: %s",
                             current.backlightPin, esp_err_to_name(rbErr));
                } else {
                    ESP_LOGI(kTag, "Backlight pin rollback to %u succeeded", current.backlightPin);
                }
            }
            sendAck(pending.id, false, current.revision, nullptr, "NVS write failed", send, context);
        }
        pending = {};
        return true;
    }
    return false;
}

}  // namespace waze_hud
