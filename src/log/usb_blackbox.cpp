#include "usb_blackbox.h"
#include "app_log.h"
#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <sys/stat.h>
#include <unistd.h>
#include "esp_littlefs.h"
#include "esp_system.h"

namespace {
constexpr size_t LOG_CAPACITY = 2048;
constexpr uint32_t FLUSH_INTERVAL_MS = 500;
constexpr char NVS_NAMESPACE[] = "usb_blackbox";
constexpr char FILESYSTEM_LABEL[] = "spiffs";
constexpr char MOUNT_PATH[] = "/rm_box";
constexpr char ROLLING_PATH[] = "/rm_box/rolling.log";
constexpr char ROLLING_TEMP[] = "/rm_box/rolling.tmp";
constexpr char DETACH_PATH[] = "/rm_box/active-detach.log";
constexpr char DETACH_TEMP[] = "/rm_box/active-detach.tmp";

enum class CaptureState { Disabled, WaitingUsb, Preserved, Recording };
std::atomic<CaptureState> s_state{CaptureState::Disabled};
std::atomic<bool> s_voice_sent{false};
portMUX_TYPE s_pending_lock = portMUX_INITIALIZER_UNLOCKED;
char s_pending[LOG_CAPACITY];
size_t s_pending_size = 0;
uint32_t s_pending_end = 0;

// File I/O and mode changes run on the Arduino loop task.
char s_batch[LOG_CAPACITY];
char s_file[LOG_CAPACITY + 1];
bool s_enabled = false;
bool s_storage_mounted = false;
bool s_mount_attempted = false;
bool s_preserve = false;
uint32_t s_boot_id = 0;
uint32_t s_last_flush_ms = 0;
const char* s_error = nullptr;

const char* reset_reason() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON: return "power_on";
        case ESP_RST_EXT: return "external";
        case ESP_RST_SW: return "software";
        case ESP_RST_PANIC: return "panic";
        case ESP_RST_INT_WDT: return "interrupt_watchdog";
        case ESP_RST_TASK_WDT: return "task_watchdog";
        case ESP_RST_WDT: return "watchdog";
        case ESP_RST_BROWNOUT: return "brownout";
        case ESP_RST_DEEPSLEEP: return "deep_sleep";
        default: return "unknown";
    }
}

bool exists(const char* path) {
    struct stat info;
    return stat(path, &info) == 0 || errno != ENOENT;
}

bool partition_is_blank(const esp_partition_t* partition) {
    for (size_t offset = 0; offset < partition->size; offset += LOG_CAPACITY) {
        const size_t len = min(LOG_CAPACITY, partition->size - offset);
        if (esp_partition_read(partition, offset, s_file, len) != ESP_OK) return false;
        for (size_t i = 0; i < len; ++i) {
            if (static_cast<uint8_t>(s_file[i]) != 0xff) return false;
        }
        if (offset % (64 * 1024) == 0) delay(1);
    }
    return true;
}

bool mount_storage(bool initialize_blank) {
    if (s_storage_mounted) return true;
    if (s_mount_attempted && !initialize_blank) return false;
    s_mount_attempted = true;

    const esp_partition_t* partition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, FILESYSTEM_LABEL);
    if (!partition) {
        s_error = "partition_missing";
        return false;
    }

    esp_vfs_littlefs_conf_t config{};
    config.base_path = MOUNT_PATH;
    config.partition = partition;
    esp_err_t result = esp_vfs_littlefs_register(&config);
    // Only initialize an erased partition on explicit enable.
    if (result == ESP_FAIL && initialize_blank && partition_is_blank(partition)) {
        config.format_if_mount_failed = true;
        result = esp_vfs_littlefs_register(&config);
    }
    if (result != ESP_OK) {
        if (initialize_blank || s_enabled) s_error = "filesystem_unavailable";
        return false;
    }
    s_storage_mounted = true;
    s_preserve = exists(ROLLING_PATH) || exists(DETACH_PATH);
    s_error = nullptr;
    return true;
}

// Keep complete log lines when discarding the oldest bytes.
size_t discard_prefix(const char* data, size_t len, size_t minimum) {
    if (minimum == 0 || minimum >= len) return min(minimum, len);
    if (data[minimum - 1] == '\n') return minimum;
    const char* next_line = static_cast<const char*>(memchr(data + minimum, '\n', len - minimum));
    return next_line ? static_cast<size_t>(next_line - data) + 1 : len;
}

bool read_file(const char* path, size_t& len) {
    len = 0;
    FILE* file = fopen(path, "rb");
    if (!file) return errno == ENOENT;
    len = fread(s_file, 1, LOG_CAPACITY, file);
    const bool complete = !ferror(file);
    fclose(file);
    return complete;
}

bool replace_file(const char* path, const char* temp, const char* data, size_t len) {
    FILE* file = fopen(temp, "wb");
    if (!file) return false;
    const bool synced = fwrite(data, 1, len, file) == len &&
                        fflush(file) == 0 && fsync(fileno(file)) == 0;
    const bool closed = fclose(file) == 0;
    if (synced && closed && rename(temp, path) == 0) return true;
    remove(temp);
    return false;
}

void flush_rolling() {
    s_last_flush_ms = millis();
    taskENTER_CRITICAL(&s_pending_lock);
    const size_t batch_size = s_pending_size;
    const uint32_t batch_end = s_pending_end;
    memcpy(s_batch, s_pending, batch_size);
    taskEXIT_CRITICAL(&s_pending_lock);
    if (batch_size == 0) return;

    size_t old_size;
    if (!read_file(ROLLING_PATH, old_size)) {
        s_error = "rolling_read_failed";
        return;
    }
    const size_t overflow = old_size + batch_size > LOG_CAPACITY
        ? old_size + batch_size - LOG_CAPACITY : 0;
    const size_t discard = discard_prefix(s_file, old_size, overflow);
    const size_t retained = old_size - discard;
    memmove(s_file, s_file + discard, retained);
    memcpy(s_file + retained, s_batch, batch_size);
    if (!replace_file(ROLLING_PATH, ROLLING_TEMP, s_file, retained + batch_size)) {
        s_error = "rolling_write_failed";
        return;
    }

    taskENTER_CRITICAL(&s_pending_lock);
    // Keep any lines that arrived while flash I/O was in progress.
    const size_t newer = min(s_pending_size, static_cast<size_t>(s_pending_end - batch_end));
    memmove(s_pending, s_pending + s_pending_size - newer, newer);
    s_pending_size = newer;
    taskEXIT_CRITICAL(&s_pending_lock);
    s_error = nullptr;
}

void arm() {
    s_voice_sent.store(false);
    s_state.store(s_preserve ? CaptureState::Preserved : CaptureState::WaitingUsb);
}

const char* mode() {
    if (s_enabled && !s_storage_mounted) return "unavailable";
    switch (s_state.load()) {
        case CaptureState::WaitingUsb: return "waiting_usb";
        case CaptureState::Preserved: return "preserved";
        case CaptureState::Recording: return "recording";
        default: return "disabled";
    }
}
} // namespace

void usb_blackbox_init() {
    s_boot_id = esp_random();
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, true)) s_enabled = prefs.getBool("enabled", false);
    if (s_enabled && mount_storage(false)) arm();
}

void usb_blackbox_capture_line(const char* line) {
    if (s_state.load(std::memory_order_relaxed) != CaptureState::Recording) return;

    char tagged[192];
    const int written = snprintf(tagged, sizeof(tagged), "[%08lx] %s\n",
                                 static_cast<unsigned long>(s_boot_id), line);
    if (written <= 0) return;
    const size_t len = min(static_cast<size_t>(written), sizeof(tagged) - 1);
    tagged[len - 1] = '\n';

    taskENTER_CRITICAL(&s_pending_lock);
    if (s_state.load(std::memory_order_relaxed) == CaptureState::Recording) {
        const size_t overflow = s_pending_size + len > LOG_CAPACITY
            ? s_pending_size + len - LOG_CAPACITY : 0;
        const size_t discard = discard_prefix(s_pending, s_pending_size, overflow);
        if (discard != 0) {
            s_pending_size -= discard;
            memmove(s_pending, s_pending + discard, s_pending_size);
        }
        memcpy(s_pending + s_pending_size, tagged, len);
        s_pending_size += len;
        s_pending_end += len;
    }
    taskEXIT_CRITICAL(&s_pending_lock);
}

void usb_blackbox_voice_sent() {
    if (s_state.load(std::memory_order_relaxed) == CaptureState::Preserved) {
        s_voice_sent.store(true, std::memory_order_relaxed);
    }
}

void usb_blackbox_task(bool usb_mounted) {
    const CaptureState state = s_state.load();
    const bool first_voice = state == CaptureState::Preserved && s_voice_sent.exchange(false);
    if ((state == CaptureState::WaitingUsb && usb_mounted) || first_voice) {
        s_preserve = false;
        s_state.store(CaptureState::Recording);
        app_log("BLACKBOX", "%s (reset=%s)",
                first_voice ? "First USB voice packet sent; recording resumed" : "USB mounted; recording started",
                reset_reason());
        flush_rolling();
    } else if (state == CaptureState::Recording && millis() - s_last_flush_ms >= FLUSH_INTERVAL_MS) {
        flush_rolling();
    }
}

void usb_blackbox_before_detach(uint32_t paused_ms, uint32_t settled_ms) {
    if (s_state.load() != CaptureState::Recording) return;
    char record[192];
    const int len = snprintf(record, sizeof(record),
                             "[%08lx] [%lu ms] USB wake recovery: active detach then restart "
                             "(pause=%lu ms, settled=%lu ms, reset=%s)\n",
                             static_cast<unsigned long>(s_boot_id),
                             static_cast<unsigned long>(millis()),
                             static_cast<unsigned long>(paused_ms),
                             static_cast<unsigned long>(settled_ms), reset_reason());
    const bool saved = len > 0 && static_cast<size_t>(len) < sizeof(record) &&
                       replace_file(DETACH_PATH, DETACH_TEMP, record, len);
    if (!saved) app_log("BLACKBOX", "Could not persist active detach record");
    flush_rolling();
    if (!saved) s_error = "detach_write_failed";
}

bool usb_blackbox_set_enabled(bool enabled) {
    if (enabled == s_enabled && (!enabled || s_storage_mounted)) return true;
    if (enabled && !mount_storage(true)) return false;
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false) || prefs.putBool("enabled", enabled) != sizeof(bool)) {
        s_error = "settings_write_failed";
        return false;
    }
    s_enabled = enabled;
    if (enabled) {
        arm();
    } else {
        const CaptureState before = s_state.exchange(CaptureState::Disabled);
        if (before == CaptureState::Recording) flush_rolling();
    }
    return true;
}

String usb_blackbox_get_json() {
    JsonDocument doc;
    if (mount_storage(false)) {
        size_t len;
        if (read_file(ROLLING_PATH, len)) {
            s_file[len] = '\0';
            doc["rolling"] = String(s_file);
        }
        if (read_file(DETACH_PATH, len)) {
            s_file[len] = '\0';
            doc["active_detach"] = String(s_file);
        }
    }
    doc["enabled"] = s_enabled;
    doc["mode"] = mode();
    doc["reset_reason"] = reset_reason();
    if (s_error) doc["error"] = s_error;
    String result;
    serializeJson(doc, result);
    return result;
}
