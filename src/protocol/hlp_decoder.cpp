#include "protocol/hlp_decoder.h"

#include "protocol/hlp_core.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace waze_hud {
namespace {
constexpr char kTag[] = "HLP";

bool isNumeric(JsonVariantConst item) {
    return item.is<int>() || item.is<unsigned int>() || item.is<long>() ||
           item.is<unsigned long>() || item.is<double>() || item.is<float>();
}

bool finiteNumber(JsonVariantConst item, double &value) {
    if (!isNumeric(item)) return false;
    value = item.as<double>();
    return std::isfinite(value);
}

int integerVal(JsonVariantConst item, int fallback) {
    double value = 0.0;
    if (!finiteNumber(item, value) || std::floor(value) != value) return fallback;
    return static_cast<int>(value);
}

int integerOr(JsonObjectConst root, const char *key, int fallback) {
    return integerVal(root[key], fallback);
}

float numberOr(JsonObjectConst root, const char *key, float fallback) {
    double value = 0.0;
    return finiteNumber(root[key], value) ? static_cast<float>(value) : fallback;
}

uint32_t unsigned32Or(JsonObjectConst root, const char *key, uint32_t fallback) {
    double value = 0.0;
    if (!finiteNumber(root[key], value) || std::floor(value) != value ||
        value < 0.0 || value > 4294967295.0) return fallback;
    return static_cast<uint32_t>(value);
}

int64_t integer64Or(JsonObjectConst root, const char *key, int64_t fallback) {
    double value = 0.0;
    if (!finiteNumber(root[key], value) || std::floor(value) != value ||
        value < -9007199254740991.0 || value > 9007199254740991.0)
        return fallback;
    return static_cast<int64_t>(value);
}

template <std::size_t Capacity>
void copyUtf8(JsonObjectConst root, const char *key, std::array<char, Capacity> &destination) {
    destination.fill(0);
    JsonVariantConst item = root[key];
    if (!item.is<const char *>()) return;
    const char *text = item.as<const char *>();
    if (text == nullptr) return;
    std::size_t count = std::min<std::size_t>(std::strlen(text), Capacity - 1);
    while (count > 0 && !hlp_utf8_valid(reinterpret_cast<const uint8_t *>(text), count)) --count;
    std::memcpy(destination.data(), text, count);
}

template <std::size_t Capacity>
void shortenContinueStraight(std::array<char, Capacity> &text) {
    static constexpr const char *kPrefixes[] = {
        "Tiếp tục đi thẳng",
        "tiếp tục đi thẳng",
        "TIẾP TỤC ĐI THẲNG"
    };
    for (const char *prefix : kPrefixes) {
        const std::size_t prefixLen = std::strlen(prefix);
        if (std::strncmp(text.data(), prefix, prefixLen) == 0) {
            char temp[Capacity]{};
            const char *rem = text.data() + prefixLen;
            std::snprintf(temp, sizeof(temp), "Đi thẳng%s", rem);
            std::memcpy(text.data(), temp, sizeof(temp));
            break;
        }
    }
}

Maneuver maneuverValue(int value) {
    return value >= 0 && value <= 20 ? static_cast<Maneuver>(value) : Maneuver::None;
}

AlertKind alertValue(int value) {
    if (value == 0) return AlertKind::None;
    if (value > 0 && value <= 75) return static_cast<AlertKind>(value);
    return value > 0 ? AlertKind::Hazard : AlertKind::None;
}

void decodeTrafficDetails(JsonObjectConst object, const char *severityKey,
                          const char *delayKey, AlertState &alert) {
    if (alert.kind != AlertKind::TrafficJam) {
        alert.trafficSeverity = 0;
        alert.trafficDelayMinutes = -1;
        return;
    }
    const int severity = integerOr(object, severityKey, 0);
    alert.trafficSeverity = severity >= 1 && severity <= 5
        ? static_cast<uint8_t>(severity) : 0;
    const int delay = integerOr(object, delayKey, -1);
    alert.trafficDelayMinutes = delay >= 0 ? delay : -1;
}

bool isProhibitionAlert(AlertKind kind) {
    switch (kind) {
        case AlertKind::NoPassing:
        case AlertKind::EndNoPassing:
        case AlertKind::NoCar:
        case AlertKind::NoMotorcycle:
        case AlertKind::NoLeftTurn:
        case AlertKind::NoRightTurn:
        case AlertKind::NoUTurn:
        case AlertKind::NoStraight:
        case AlertKind::MandatoryStraight:
        case AlertKind::MandatoryRight:
        case AlertKind::MandatoryLeft:
        case AlertKind::CarLane:
        case AlertKind::MotorcycleLane:
        case AlertKind::OneWay:
        case AlertKind::ProhibitedRoad:
        case AlertKind::CombinedTurnRestriction:
        case AlertKind::NoStraightAndRight:
        case AlertKind::NoLeftAndUTurn:
        case AlertKind::NoStraightAndLeft:
        case AlertKind::NoLeftAndRight:
        case AlertKind::CarNoLeftAndUTurn:
        case AlertKind::CarNoRightAndUTurn:
        case AlertKind::NoRightAndUTurn:
        case AlertKind::CarNoLeftTurn:
        case AlertKind::CarNoRightTurn:
        case AlertKind::CarNoUTurn:
        case AlertKind::EndAllProhibitions:
        case AlertKind::EndSpeedRestriction:
            return true;
        default:
            return false;
    }
}

bool isCameraAlert(AlertKind kind) {
    switch (kind) {
        case AlertKind::SpeedCamera:
        case AlertKind::RedLightCamera:
        case AlertKind::PhoneCamera:
        case AlertKind::DummyCamera:
        case AlertKind::SeatbeltCamera:
        case AlertKind::DistanceCamera:
        case AlertKind::BusLaneCamera:
        case AlertKind::NoiseCamera:
        case AlertKind::StopSignCamera:
            return true;
        default:
            return false;
    }
}

int alertPriorityScore(const AlertState &alert) {
    if (alert.kind == AlertKind::SpeedDrop) return 100;
    if (isProhibitionAlert(alert.kind)) return 90;
    if (alert.kind == AlertKind::RoadClosed || alert.kind == AlertKind::Accident ||
        alert.kind == AlertKind::Hazard) return 70;
    if (alert.kind == AlertKind::TrafficLight) {
        if (alert.distanceM >= 0 && alert.distanceM <= 250) return 60;
        return 20;
    }
    if (alert.kind == AlertKind::TrafficJam) return 50;
    if (isCameraAlert(alert.kind)) {
        if (alert.distanceM >= 0 && alert.distanceM <= 250) return 60;
        return 10;
    }
    return 30;
}

bool speedDropTieComesBefore(const AlertState &left, const AlertState &right) {
    return left.kind == AlertKind::SpeedDrop && right.kind == AlertKind::SpeedDrop &&
           left.distanceM == right.distanceM && left.valueKmh > right.valueKmh;
}

bool alertPriorityComesBefore(const AlertState &left, const AlertState &right) {
    const int scoreLeft = alertPriorityScore(left);
    const int scoreRight = alertPriorityScore(right);
    if (scoreLeft != scoreRight) {
        return scoreLeft > scoreRight;
    }
    if (left.distanceM >= 0 && right.distanceM >= 0 && left.distanceM != right.distanceM) {
        return left.distanceM < right.distanceM;
    }
    return speedDropTieComesBefore(left, right);
}
}  // namespace

void HlpDecoder::resetSession() {
    session_ = 0;
    lastTimestamp_ = 0;
    haveTimestamp_ = false;
    cachedLanes_ = {};
    cachedLaneCount_ = 0;
    laneHoldAccumulatedMovingMs_ = 0;
    laneLastCheckMs_ = 0;
}

bool HlpDecoder::handleHi(JsonObjectConst root, HudState &state) {
    const uint32_t session = unsigned32Or(root, "sess", 0);
    const int protocol = root["proto"].isUnbound() ? 1 : integerOr(root, "proto", -1);
    if (protocol != 1) {
        ESP_LOGW(kTag, "Producer selected unsupported HLP/%d", protocol);
        return false;
    }
    bool changed = false;
    if (session != session_) {
        const bool connected = state.connected;
        state = {};
        state.connected = connected;
        session_ = session;
        haveTimestamp_ = false;
        ESP_LOGI(kTag, "HLP session %lu established", static_cast<unsigned long>(session_));
        changed = true;
    }
    state.sessionId = session_;
    const int64_t unixSeconds = integer64Or(root, "unix", 0);
    if (unixSeconds > 0) {
        state.clockUnixSeconds = unixSeconds;
        state.timezoneOffsetMinutes = std::clamp(integerOr(root, "tz", 0), -840, 840);
        state.clockSyncMonotonicMs = static_cast<uint64_t>(esp_timer_get_time() / 1000);
        changed = true;
    }
    return changed;
}

bool HlpDecoder::decodeState(JsonObjectConst root, HudState &state) {
    const uint32_t timestamp = unsigned32Or(root, "ts", 0);
    if (haveTimestamp_ && static_cast<int32_t>(timestamp - lastTimestamp_) <= 0) {
        ESP_LOGD(kTag, "Discarding stale state ts=%lu last=%lu",
                 static_cast<unsigned long>(timestamp), static_cast<unsigned long>(lastTimestamp_));
        return false;
    }

    HudState decoded{};
    decoded.connected = true;
    decoded.hasProducerState = true;
    decoded.sessionId = session_;
    decoded.clockUnixSeconds = state.clockUnixSeconds;
    decoded.timezoneOffsetMinutes = state.timezoneOffsetMinutes;
    decoded.clockSyncMonotonicMs = state.clockSyncMonotonicMs;
    decoded.navigationActive = integerOr(root, "nav", 0) != 0;
    decoded.speedKmh = std::clamp(integerOr(root, "spd", 0), 0, 999);
    decoded.speedLimitKmh = std::max(0, integerOr(root, "lim", 0));
    decoded.overSpeed = integerOr(root, "over", 0) != 0;
    const int maneuverCode = integerOr(root, "trn", 0);
    const int secondManeuverCode = integerOr(root, "trn2", 0);
    decoded.maneuver = maneuverValue(maneuverCode);
    decoded.secondManeuver = maneuverValue(secondManeuverCode);
    decoded.maneuverDistanceM = integerOr(root, "dst", -1);
    decoded.roundaboutExit = std::max(0, integerOr(root, "exit", 0));
    copyUtf8(root, "st", decoded.currentStreet);
    copyUtf8(root, "st2", decoded.nextStreet);
    shortenContinueStraight(decoded.nextStreet);
    shortenContinueStraight(decoded.currentStreet);
    copyUtf8(root, "eta", decoded.eta);
    decoded.remainingMinutes = std::max(0, integerOr(root, "rmin", 0));
    const int exactRemainingMeters = integerOr(root, "rm", -1);
    const float legacyRemainingKm = std::max(0.0F, numberOr(root, "rkm", 0.0F));
    decoded.remainingMeters = exactRemainingMeters >= 0
        ? exactRemainingMeters : static_cast<int>(std::lround(legacyRemainingKm * 1000.0F));
    decoded.remainingKm = exactRemainingMeters >= 0
        ? static_cast<float>(exactRemainingMeters) / 1000.0F : legacyRemainingKm;
    decoded.noPassingZone = integerOr(root, "avg", 0) != 0;
    decoded.noPassingRemainingM = std::max(0, integerOr(root, "avgL", 0));
    decoded.noPassingRecommendedKmh = std::max(0, integerOr(root, "avgR", 0));
    decoded.noPassingProgressPct = std::clamp(integerOr(root, "avgP", 0), 0, 100);
    decoded.nearestAlert.kind = alertValue(integerOr(root, "alr", 0));
    decoded.nearestAlert.distanceM = integerOr(root, "alrD", -1);
    decoded.nearestAlert.valueKmh = std::max(0, integerOr(root, "alrV", 0));
    decodeTrafficDetails(root, "alrS", "alrM", decoded.nearestAlert);

    JsonVariantConst alertsItem = root["alrs"];
    if (alertsItem.is<JsonArrayConst>()) {
        std::array<AlertState, kMaxAlerts> parsedAlerts{};
        uint8_t parsedAlertCount = 0;
        for (JsonVariantConst entry : alertsItem.as<JsonArrayConst>()) {
            if (parsedAlertCount >= kMaxAlerts || !entry.is<JsonObjectConst>()) break;
            JsonObjectConst alertObj = entry.as<JsonObjectConst>();
            AlertState alert;
            alert.kind = alertValue(integerOr(alertObj, "k", 0));
            alert.distanceM = integerOr(alertObj, "d", -1);
            alert.valueKmh = std::max(0, integerOr(alertObj, "v", 0));
            decodeTrafficDetails(alertObj, "s", "m", alert);
            if (alert.kind == AlertKind::None) continue;
            bool duplicate = false;
            for (uint8_t index = 0; index < parsedAlertCount && !duplicate; ++index)
                duplicate = alert == parsedAlerts[index];
            if (!duplicate) parsedAlerts[parsedAlertCount++] = alert;
        }

        // The producer already orders alrs near-to-far. Preserve that order,
        // but for speed-limit drops at the exact same position prefer the
        // higher limit first. Insertion sorting only this tie condition is
        // stable, bounded, and allocation-free.
        for (uint8_t index = 1; index < parsedAlertCount; ++index) {
            const AlertState candidate = parsedAlerts[index];
            uint8_t position = index;
            while (position > 0 && alertPriorityComesBefore(candidate, parsedAlerts[position - 1])) {
                parsedAlerts[position] = parsedAlerts[position - 1];
                --position;
            }
            parsedAlerts[position] = candidate;
        }

        if (parsedAlertCount > 0) {
            // alr/alrD/alrV is only the compatibility mirror of alrs[0]. Once
            // the full opt-in list is present, derive both the dominant and
            // upcoming normalized state from that single canonical ordering.
            decoded.nearestAlert = parsedAlerts[0];
            for (uint8_t index = 1; index < parsedAlertCount; ++index)
                decoded.upcomingAlerts[decoded.upcomingAlertCount++] = parsedAlerts[index];
        }
    }

    uint8_t parsedLaneCount = 0;
    std::array<LaneState, kMaxLanes> parsedLanes{};
    JsonVariantConst lanesItem = root["lan"];
    if (lanesItem.is<JsonArrayConst>()) {
        for (JsonVariantConst lane : lanesItem.as<JsonArrayConst>()) {
            if (parsedLaneCount >= kMaxLanes) break;
            if (!lane.is<JsonArrayConst>()) continue;
            JsonArrayConst pair = lane.as<JsonArrayConst>();
            if (pair.size() != 2) continue;
            JsonVariantConst directionsItem = pair[0];
            JsonVariantConst selectedItem = pair[1];
            double directionsValue = 0.0;
            double selectedValue = 0.0;
            if (!finiteNumber(directionsItem, directionsValue) ||
                !finiteNumber(selectedItem, selectedValue) ||
                std::floor(directionsValue) != directionsValue ||
                std::floor(selectedValue) != selectedValue ||
                directionsValue <= 0.0 || directionsValue > 255.0 ||
                selectedValue < 0.0 || selectedValue > 255.0) continue;
            const int directions = static_cast<int>(directionsValue);
            const int selected = static_cast<int>(selectedValue);
            if ((selected & ~directions) != 0) continue;
            LaneState &target = parsedLanes[parsedLaneCount++];
            target.directionMask = static_cast<uint8_t>(directions);
            target.selectedMask = static_cast<uint8_t>(selected);
        }
    }

    const int64_t nowMs = static_cast<int64_t>(esp_timer_get_time() / 1000);
    if (parsedLaneCount > 0) {
        // Ưu tiên cao nhất: Khi Waze gửi bộ lane mới (kể cả ở nhánh rẽ sát sau), ghi đè và nhảy liền lập tức
        cachedLanes_ = parsedLanes;
        cachedLaneCount_ = parsedLaneCount;
        laneHoldAccumulatedMovingMs_ = 0;
        laneLastCheckMs_ = nowMs;
        decoded.lanes = cachedLanes_;
        decoded.laneCount = cachedLaneCount_;
    } else if (cachedLaneCount_ > 0 && decoded.navigationActive) {
        // Khi không có lane mới từ Waze:
        const int64_t dt = laneLastCheckMs_ > 0 ? std::clamp(nowMs - laneLastCheckMs_, 0LL, 1000LL) : 0LL;
        laneLastCheckMs_ = nowMs;

        if (decoded.speedKmh >= 25) {
            // Khi tốc độ lên cao (>= 25 km/h): Bắt đầu/tiếp tục đếm tích lũy thời gian
            laneHoldAccumulatedMovingMs_ += dt;
        }
        // Khi tốc độ < 25 km/h (dừng đèn đỏ, kẹt xe): TẠM NGƯNG ĐẾM GIÂY (laneHoldAccumulatedMovingMs_ giữ nguyên)

        constexpr int64_t kLaneHoldTimeoutMs = 15000;
        if (laneHoldAccumulatedMovingMs_ < kLaneHoldTimeoutMs) {
            decoded.lanes = cachedLanes_;
            decoded.laneCount = cachedLaneCount_;
        } else {
            // Đã chạy trên 25 km/h đủ 15 giây mà không có lane mới: Xóa lane cũ
            cachedLaneCount_ = 0;
            laneHoldAccumulatedMovingMs_ = 0;
            decoded.laneCount = 0;
        }
    } else {
        cachedLaneCount_ = 0;
        laneHoldAccumulatedMovingMs_ = 0;
        laneLastCheckMs_ = 0;
        decoded.laneCount = 0;
    }

    // Minimum-speed state has no HLP/1 field yet. Only the compile-time mock may populate it.
    decoded.hasMinimumSpeed = false;
    decoded.producerTimestamp = timestamp;
    state = decoded;
    lastTimestamp_ = timestamp;
    haveTimestamp_ = true;
    return true;
}

}  // namespace waze_hud
