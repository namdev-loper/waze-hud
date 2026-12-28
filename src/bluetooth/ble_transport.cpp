#include "bluetooth/ble_transport.h"

#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nimble/nimble/host/include/host/ble_gap.h"
#include <NimBLEDevice.h>
#include <algorithm>
#include <atomic>
#include <cstring>

namespace waze_hud {
namespace {
constexpr char kTag[] = "BLE";
constexpr char kDeviceName[] = "WazeHUD";
constexpr uint16_t kConnHandleNone = 0xFFFF;

const ble_uuid128_t kService = BLE_UUID128_INIT(
    0x01,0x00,0x4c,0x50,0x4c,0x48,0x9d,0x9a,0x48,0x4c,0x6e,0x4d,0x01,0x00,0x7e,0x8a);
const ble_uuid128_t kTx = BLE_UUID128_INIT(
    0x01,0x00,0x4c,0x50,0x4c,0x48,0x9d,0x9a,0x48,0x4c,0x6e,0x4d,0x02,0x00,0x7e,0x8a);
const ble_uuid128_t kRx = BLE_UUID128_INIT(
    0x01,0x00,0x4c,0x50,0x4c,0x48,0x9d,0x9a,0x48,0x4c,0x6e,0x4d,0x03,0x00,0x7e,0x8a);
const ble_uuid128_t kCapabilities = BLE_UUID128_INIT(
    0x01,0x00,0x4c,0x50,0x4c,0x48,0x9d,0x9a,0x48,0x4c,0x6e,0x4d,0x04,0x00,0x7e,0x8a);

QueueHandle_t eventQueue = nullptr;
std::atomic<uint16_t> connection{kConnHandleNone};
std::atomic<bool> notifications{false};
NimBLEServer *server = nullptr;
NimBLECharacteristic *rxCharacteristic = nullptr;
std::atomic<uint16_t> peerMtu{23};

bool enqueueControl(BleEventKind kind) {
    BleEvent event{};
    event.kind = kind;
    return eventQueue && xQueueSend(eventQueue, &event, 0) == pdTRUE;
}

void enqueueData(const NimBLEAttValue &value) {
    const size_t length = value.size();
    if (length == 0 || length > HLP_MAX_FRAME) return;
    BleEvent event{};
    event.kind = BleEventKind::Data;
    event.length = static_cast<uint16_t>(length);
    std::memcpy(event.bytes, value.data(), length);
    if (!eventQueue || xQueueSend(eventQueue, &event, 0) != pdTRUE) {
        ESP_LOGW(kTag, "RX queue full; dropping BLE write");
    }
}

class ServerCallbacks : public NimBLEServerCallbacks {
public:
    void onConnect(NimBLEServer *, ble_gap_conn_desc *desc) override {
        const uint16_t handle = desc ? desc->conn_handle : kConnHandleNone;
        connection.store(handle);
        notifications.store(false);
        peerMtu.store(23);
        ESP_LOGI(kTag, "Phone connected, handle=%u", handle);
        esp_rom_printf("[BLE] phone connected handle=%u\n", handle);
        enqueueControl(BleEventKind::Connected);
    }

    void onDisconnect(NimBLEServer *, ble_gap_conn_desc *desc) override {
        esp_rom_printf("[BLE] phone disconnected handle=%u\n",
                       desc ? static_cast<unsigned>(desc->conn_handle) : 0);
        ESP_LOGW(kTag, "Phone disconnected, handle=%u",
                 desc ? static_cast<unsigned>(desc->conn_handle) : 0);
        connection.store(kConnHandleNone);
        notifications.store(false);
        enqueueControl(BleEventKind::Disconnected);
        // Restart advertising so the peer can reconnect on its retry schedule.
        NimBLEDevice::startAdvertising();
    }

    void onMTUChange(uint16_t mtu, ble_gap_conn_desc *) override {
        peerMtu.store(mtu);
        esp_rom_printf("[BLE] MTU=%u\n", mtu);
        ESP_LOGI(kTag, "ATT MTU updated to %u", mtu);
    }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
public:
    void onWrite(NimBLECharacteristic *pCharacteristic) override {
        enqueueData(pCharacteristic->getValue());
    }

    void onSubscribe(NimBLECharacteristic *, ble_gap_conn_desc *, uint16_t subValue) override {
        notifications.store(subValue != 0);
        esp_rom_printf("[BLE] RX notify %s\n", subValue != 0 ? "enabled" : "disabled");
        ESP_LOGI(kTag, "RX notifications %s", subValue != 0 ? "enabled" : "disabled");
        if (subValue != 0) enqueueControl(BleEventKind::NotificationsEnabled);
    }
};

class TxCallbacks : public NimBLECharacteristicCallbacks {
public:
    void onWrite(NimBLECharacteristic *pCharacteristic) override {
        esp_rom_printf("[BLE] TX write %u bytes\n",
                       static_cast<unsigned>(pCharacteristic->getValue().size()));
        enqueueData(pCharacteristic->getValue());
    }
};
}  // namespace

BleTransport &BleTransport::instance() {
    static BleTransport transport;
    return transport;
}

esp_err_t BleTransport::init() {
    eventQueue = xQueueCreate(16, sizeof(BleEvent));
    if (eventQueue == nullptr) {
        ESP_LOGE(kTag, "BLE event queue allocation failed");
        return ESP_ERR_NO_MEM;
    }

    esp_rom_printf("[BLE] init: nimble device init...\n");
    NimBLEDevice::init(kDeviceName);
    NimBLEDevice::setMTU(512);
    esp_rom_printf("[BLE] init: nimble device ready\n");

    server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());

    NimBLEService *service = server->createService(NimBLEUUID(&kService));
    NimBLECharacteristic *tx = service->createCharacteristic(
        NimBLEUUID(&kTx), NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    tx->setCallbacks(new TxCallbacks());
    rxCharacteristic = service->createCharacteristic(
        NimBLEUUID(&kRx), NIMBLE_PROPERTY::NOTIFY);
    rxCharacteristic->setCallbacks(new RxCallbacks());
    NimBLECharacteristic *caps = service->createCharacteristic(
        NimBLEUUID(&kCapabilities), NIMBLE_PROPERTY::READ);
    constexpr char kCaps[] = "{\"v\":1,\"caps\":{\"transport\":\"ble\",\"maxFrame\":512}}\n";
    caps->setValue(reinterpret_cast<const uint8_t *>(kCaps), sizeof(kCaps) - 1);
    esp_rom_printf("[BLE] init: service start...\n");
    if (!service->start()) {
        ESP_LOGE(kTag, "GATT service start failed");
        esp_rom_printf("[BLE] init: service start FAILED\n");
        return ESP_FAIL;
    }
    esp_rom_printf("[BLE] init: service started, advertising...\n");

    NimBLEAdvertising *advertising = NimBLEDevice::getAdvertising();
    // Match the reference firmware: flags + complete name + complete service
    // UUID128 must all fit in the 31-byte advertising packet, with no scan
    // response. A slave-interval range or scan response would push the device
    // name out of the primary advertisement.
    advertising->setScanResponse(false);
    advertising->setName(kDeviceName);
    advertising->addServiceUUID(NimBLEUUID(&kService));
    const bool advStarted = NimBLEDevice::startAdvertising();
    esp_rom_printf("[BLE] init: startAdvertising=%d\n", advStarted ? 1 : 0);
    if (advStarted) {
        ESP_LOGI(kTag, "NimBLE host started, advertising as %s", kDeviceName);
    } else {
        ESP_LOGE(kTag, "NimBLE advertising FAILED to start");
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool BleTransport::receive(BleEvent &event, TickType_t timeout) const {
    if (!eventQueue) {
        vTaskDelay(timeout == 0 ? 1 : timeout);
        return false;
    }
    return xQueueReceive(eventQueue, &event, timeout) == pdTRUE;
}

esp_err_t BleTransport::sendLine(const char *line) {
    if (line == nullptr || !notifications.load() || !connected() ||
        rxCharacteristic == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    const size_t lineLength = std::strlen(line);
    if (lineLength + 1 > HLP_MAX_FRAME) return ESP_ERR_INVALID_SIZE;
    uint8_t frame[HLP_MAX_FRAME];
    std::memcpy(frame, line, lineLength);
    frame[lineLength] = '\n';
    const size_t length = lineLength + 1;
    const uint16_t handle = connection.load();
    const uint16_t mtu = peerMtu.load() > 3 ? peerMtu.load() : 23;
    const size_t payload = mtu - 3;
    for (size_t offset = 0; offset < length; offset += payload) {
        const size_t count = std::min(payload, length - offset);
        rxCharacteristic->notify(frame + offset, count);
        // Notifications are unacknowledged. Small pacing prevents the host and
        // controller mbuf pools from being exhausted when MTU is still 23.
        vTaskDelay(pdMS_TO_TICKS(3));
    }
    (void)handle;
    return ESP_OK;
}

bool BleTransport::connected() const {
    return connection.load() != kConnHandleNone;
}

bool BleTransport::readRssi(int8_t &rssiDbm) const {
    const uint16_t handle = connection.load();
    if (handle == kConnHandleNone) return false;
    int8_t value = 0;
    if (ble_gap_conn_rssi(handle, &value) != 0) {
        ESP_LOGW(kTag, "Unable to read connection RSSI");
        return false;
    }
    rssiDbm = value;
    return true;
}

void BleTransport::stop() {
    NimBLEDevice::deinit(true);
    ESP_LOGI(kTag, "BLE stack stopped for OTA mode");
}

}  // namespace waze_hud
