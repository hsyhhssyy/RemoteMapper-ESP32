#include "usb_composite.h"
#include "uac_microphone.h"
#include "audio/audio_pipeline.h"
#include "log/app_log.h"
#include "log/usb_blackbox.h"
#include "led_indicator.h"
#include <Arduino.h>
#include "USB.h"
#include "USBCDC.h"
#include "USBHIDKeyboard.h"
#include "USBHIDConsumerControl.h"
#include "tusb.h"
#include "esp32-hal-tinyusb.h"
#include "esp_system.h"
#include <atomic>
#include <freertos/queue.h>

#if !ARDUINO_USB_CDC_ON_BOOT
USBCDC USBSerial;
#endif

static USBHIDKeyboard        s_keyboard;
static USBHIDConsumerControl s_consumer;
static bool                  s_usb_ready = false;

extern "C" void usbd_edpt_clear_stall(uint8_t rhport, uint8_t ep_addr);
extern "C" bool usbd_edpt_busy(uint8_t rhport, uint8_t ep_addr);

#include "soc/usb_struct.h"

static bool                  s_hw_sleep_detected    = false;
static uint32_t              s_hw_sleep_start_ms    = 0;
static uint32_t              s_hw_wake_ms           = 0;
static bool                  s_wake_reconnect_done  = false;
static std::atomic<bool>     s_usb_suspended_seen{false};
static uint16_t              s_last_soffn           = 0;
static uint32_t              s_last_soffn_change_ms = 0;
static uint32_t              s_boot_grace_until_ms  = 0;
static uint32_t              s_voice_press_ms       = 0;

enum class UsbLogType : uint8_t {
    Mounted, Unmounted, Suspended, Resumed, CdcLineState, CdcLineCoding
};

struct UsbLogEvent {
    UsbLogType type;
    uint32_t value;
    uint32_t at_ms;
};

static constexpr size_t USB_LOG_QUEUE_SIZE = 16;
static StaticQueue_t s_usb_log_queue_storage;
static uint8_t s_usb_log_messages[USB_LOG_QUEUE_SIZE * sizeof(UsbLogEvent)];
static QueueHandle_t s_usb_log_queue = nullptr;

// The Arduino USB event task has a 2 KiB stack. Keep formatting and I/O on loopTask.
static void queue_usb_log(UsbLogType type, uint32_t value = 0) {
    const UsbLogEvent event{type, value, millis()};
    xQueueSend(s_usb_log_queue, &event, 0);
}

static void process_usb_logs() {
    UsbLogEvent event;
    for (size_t i = 0; i < USB_LOG_QUEUE_SIZE && xQueueReceive(s_usb_log_queue, &event, 0); ++i) {
        switch (event.type) {
            case UsbLogType::Mounted:
                app_log("USB", "USB Started / Mounted");
                break;
            case UsbLogType::Unmounted:
                app_log("USB", "USB Stopped / Bus Reset");
                break;
            case UsbLogType::Suspended:
                app_log("USB", "USB Suspend Event (PC Sleep/Standby)");
                break;
            case UsbLogType::Resumed:
                app_log("USB", "USB Resume Event (PC Woke up)");
                break;
            case UsbLogType::CdcLineState: {
                char line[96];
                snprintf(line, sizeof(line), "[%lu ms] [USB_CDC] DTR=%u RTS=%u",
                         static_cast<unsigned long>(event.at_ms),
                         static_cast<unsigned>(event.value & 1),
                         static_cast<unsigned>((event.value >> 1) & 1));
                usb_blackbox_capture_line(line);
                break;
            }
            case UsbLogType::CdcLineCoding: {
                char line[96];
                snprintf(line, sizeof(line), "[%lu ms] [USB_CDC] baud=%lu",
                         static_cast<unsigned long>(event.at_ms), static_cast<unsigned long>(event.value));
                usb_blackbox_capture_line(line);
                break;
            }
        }
    }
}

static void clear_non_uac_in_stalls(void) {
    uint8_t uac_ep = uac_microphone_get_ep_in();
    for (uint8_t ep = 1; ep <= 4; ep++) {
        if (ep != uac_ep) {
            usbd_edpt_clear_stall(0, (uint8_t)(ep | 0x80));
        }
    }
}

extern "C" {

void usb_composite_init(void) {
    s_usb_log_queue = xQueueCreateStatic(USB_LOG_QUEUE_SIZE, sizeof(UsbLogEvent),
                                        s_usb_log_messages, &s_usb_log_queue_storage);
    USB.VID(0x303A);
    USB.PID(0x8089);
    USB.productName("RemoteMapper Audio & Remote Bridge");
    USB.manufacturerName("RemoteMapper");
    USB.serialNumber("RM-ESP32S3-MIC02");
    USB.usbClass(0xEF);
    USB.usbSubClass(0x02);
    USB.usbProtocol(0x01); // MISC_PROTOCOL_IAD
    USB.usbAttributes(TUSB_DESC_CONFIG_ATT_SELF_POWERED | TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP);

    USB.onEvent([](void*, esp_event_base_t, int32_t id, void*) {
        if (id == ARDUINO_USB_SUSPEND_EVENT) {
            s_usb_suspended_seen.store(true);
            queue_usb_log(UsbLogType::Suspended);
        } else if (id == ARDUINO_USB_RESUME_EVENT) {
            queue_usb_log(UsbLogType::Resumed);
            clear_non_uac_in_stalls();
            s_keyboard.releaseAll();
            s_consumer.release();
        } else if (id == ARDUINO_USB_STARTED_EVENT) {
            s_usb_suspended_seen.store(false);
            queue_usb_log(UsbLogType::Mounted);
        } else if (id == ARDUINO_USB_STOPPED_EVENT) {
            queue_usb_log(UsbLogType::Unmounted);
        }
    });

#if !ARDUINO_USB_CDC_ON_BOOT
    USBSerial.enableReboot(false);
    USBSerial.onEvent(ARDUINO_USB_CDC_LINE_STATE_EVENT, [](void*, esp_event_base_t, int32_t, void* data) {
        const auto& state = static_cast<const arduino_usb_cdc_event_data_t*>(data)->line_state;
        queue_usb_log(UsbLogType::CdcLineState, static_cast<uint32_t>(state.dtr) |
                                              (static_cast<uint32_t>(state.rts) << 1));
    });
    USBSerial.onEvent(ARDUINO_USB_CDC_LINE_CODING_EVENT, [](void*, esp_event_base_t, int32_t, void* data) {
        const auto& coding = static_cast<const arduino_usb_cdc_event_data_t*>(data)->line_coding;
        queue_usb_log(UsbLogType::CdcLineCoding, coding.bit_rate);
    });
    USBSerial.begin();
#endif

    uac_microphone_init();

    s_keyboard.begin();
    s_consumer.begin();
    USB.begin();
    s_usb_ready = true;
}

void usb_composite_task(void) {
    uac_microphone_task();
    usb_blackbox_task(tud_mounted());
    process_usb_logs();

    uint32_t now = millis();
    if (s_boot_grace_until_ms == 0) {
        s_boot_grace_until_ms = now + 5000; // 5s boot grace period
        s_last_soffn_change_ms = now;
    }
    if (now < s_boot_grace_until_ms) {
        return; // Don't check during initial bootup
    }

    // Read hardware DWC2 register on ESP32-S3
    uint32_t dsts = USB0.dsts;
    bool is_hw_suspended = (dsts & 1) != 0; // Bit 0: SuspSts (1 = Suspended)
    uint16_t current_soffn = (dsts >> 8) & 0x3FFF; // Bits 8-21: Frame Number (increments every 1ms when PC is awake)

    if (current_soffn != s_last_soffn) {
        s_last_soffn = current_soffn;
        s_last_soffn_change_ms = now;
    }

    // If SOF packets stopped for > 800ms, Windows is asleep/disconnected
    bool sof_active = (now - s_last_soffn_change_ms < 800);

    // 1. Detect PC entering Sleep / Shutdown (USB host stopped SOF or suspended bus)
    if ((is_hw_suspended || !sof_active) && !s_hw_sleep_detected) {
        s_hw_sleep_detected = true;
        s_hw_sleep_start_ms = now;
        s_hw_wake_ms = 0;
        s_wake_reconnect_done = false;
        app_log("USB_HW", "PC Sleep/Off Detected (SuspSts=%d, SOF stopped)", is_hw_suspended ? 1 : 0);
    }
    // 2. Detect PC waking up / booting (SOF resumed)
    else if (s_hw_sleep_detected && !is_hw_suspended && sof_active) {
        if (s_hw_wake_ms == 0) {
            s_hw_wake_ms = now;
            // Clear any stale non-UAC endpoint stalls or stuck keys without corrupting ISO EP state
            clear_non_uac_in_stalls();
            s_keyboard.releaseAll();
            s_consumer.release();
            app_log("USB_HW", "PC Wake/Boot Detected (SOF resumed, mounted=%d, susp_seen=%d)",
                    tud_mounted() ? 1 : 0, s_usb_suspended_seen.load() ? 1 : 0);
        }

        // Wait 2.5s after SOF resumes (allows BIOS POST -> OS USB handoff to settle).
        // On ESP32-S3 DWC2, UAC Isochronous IN cannot reliably survive host reboot/sleep without
        // a full PERIPH_USB_MODULE reset; cleanly detach PHY pull-up and restart the chip.
        if (now - s_hw_sleep_start_ms >= 2000 && !s_wake_reconnect_done && (now - s_hw_wake_ms >= 2500)) {
            app_log("USB_HW", "PC Wake/Boot settled after >=2s sleep -> clean USB detach & esp_restart()");
            usb_blackbox_before_detach(s_hw_wake_ms - s_hw_sleep_start_ms, now - s_hw_wake_ms);
            s_wake_reconnect_done = true;
            s_hw_sleep_detected = false;
            s_hw_wake_ms = 0;
            tud_disconnect();
            vTaskDelay(pdMS_TO_TICKS(200));
            esp_restart();
        } else if (now - s_hw_sleep_start_ms < 2000) {
            s_hw_sleep_detected = false;
            s_hw_wake_ms = 0;
        }
    } else if (s_hw_sleep_detected && (is_hw_suspended || !sof_active)) {
        // Host suspended/reset again during BIOS -> OS handoff; restart wake settle timer
        s_hw_wake_ms = 0;
    }
}

static SemaphoreHandle_t s_hid_mutex = NULL;

static void hid_lock(void) {
    if (!s_hid_mutex) {
        s_hid_mutex = xSemaphoreCreateMutex();
    }
    if (s_hid_mutex) {
        xSemaphoreTake(s_hid_mutex, portMAX_DELAY);
    }
}

static void hid_unlock(void) {
    if (s_hid_mutex) {
        xSemaphoreGive(s_hid_mutex);
    }
}

bool usb_hid_keyboard_press(uint8_t modifier, uint8_t keycode) {
    if (!s_usb_ready) return false;
    hid_lock();

    if (s_hw_sleep_detected || (USB0.dsts & 1) != 0 || tud_suspended()) {
        app_log("USB_HW", "Key pressed while PC asleep -> Sending Remote Wakeup!");
        tud_remote_wakeup();
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    KeyReport report = {0};
    report.modifiers = modifier;
    report.keys[0] = keycode;
    s_keyboard.sendReport(&report);

    hid_unlock();
    return true;
}

bool usb_hid_keyboard_release(void) {
    if (!s_usb_ready) return false;
    hid_lock();

    KeyReport report = {0}; // All zeroes
    s_keyboard.sendReport(&report);
    s_keyboard.releaseAll();

    hid_unlock();
    return true;
}

bool usb_hid_keyboard_tap(uint8_t modifier, uint8_t keycode) {
    if (!s_usb_ready) return false;
    usb_hid_keyboard_press(modifier, keycode);
    delay(15);
    usb_hid_keyboard_release();
    return true;
}

bool usb_hid_consumer_press(uint16_t usage_code) {
    if (!s_usb_ready) return false;
    hid_lock();

    if (tud_suspended()) {
        app_log("USB", "PC Suspended -> tud_remote_wakeup");
        tud_remote_wakeup();
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    s_consumer.press(usage_code);

    hid_unlock();
    return true;
}

bool usb_hid_consumer_release(void) {
    if (!s_usb_ready) return false;
    hid_lock();

    s_consumer.release();

    hid_unlock();
    return true;
}

bool usb_hid_consumer_tap(uint16_t usage_code) {
    if (!s_usb_ready) return false;
    usb_hid_consumer_press(usage_code);
    delay(15);
    usb_hid_consumer_release();
    return true;
}

void usb_hid_dispatch_action(const key_action_t *action) {
    if (!action) return;

    app_log("USB_HID", "Emit Action: type=%d, mod=0x%02X, key=0x%02X, cons=0x%04X", 
            action->type, action->modifier, action->key_code, action->consumer_code);

    if (action->type == ACTION_VOICE_HOLD || action->type == ACTION_VOICE_TOGGLE) {
        led_indicator_set(LED_STATE_MIC_STREAMING); // Solid Blue while voice recording
    } else if (action->type == ACTION_VOICE_RELEASE || action->type == ACTION_VOICE_TOGGLE_RELEASE) {
        led_indicator_set(LED_STATE_CONNECTED);     // Solid Green when voice recording ends
    } else {
        led_indicator_trigger_key(false);           // Yellow flash on ordinary HID key actions
    }

    switch (action->type) {
        case ACTION_KEYBOARD_TAP:
            usb_hid_keyboard_tap(action->modifier, action->key_code);
            break;
        case ACTION_KEYBOARD_HOLD:
            usb_hid_keyboard_press(action->modifier, action->key_code);
            break;
        case ACTION_KEYBOARD_RELEASE:
            usb_hid_keyboard_release();
            break;
        case ACTION_CONSUMER_TAP:
            usb_hid_consumer_tap(action->consumer_code);
            break;
        case ACTION_CONSUMER_HOLD:
            usb_hid_consumer_press(action->consumer_code);
            break;
        case ACTION_CONSUMER_RELEASE:
            usb_hid_consumer_release();
            break;
        case ACTION_VOICE_HOLD:
            // Hold Voice Hotkey and start audio session
            audio_pipeline_start_session(&g_audio_pipeline, 0);
            if (action->modifier != 0 || action->key_code != 0) {
                usb_hid_keyboard_press(action->modifier, action->key_code);
            }
            break;
        case ACTION_VOICE_RELEASE:
            // Release Voice Hotkey and stop audio session
            usb_hid_keyboard_release();
            app_log("AUDIO", "Session ended: frames=%lu, samples=%lu, underruns=%lu, uac_stream=%d",
                    (unsigned long)g_audio_pipeline.total_frames_decoded,
                    (unsigned long)g_audio_pipeline.total_samples_pushed,
                    (unsigned long)g_audio_pipeline.underrun_count,
                    uac_microphone_is_streaming() ? 1 : 0);
            audio_pipeline_stop_session(&g_audio_pipeline);
            break;
        case ACTION_VOICE_TOGGLE:
            // Start audio session and tap hotkey to trigger start (TypeLess / Bageshuo)
            audio_pipeline_start_session(&g_audio_pipeline, 0);
            s_voice_press_ms = millis();
            if (action->modifier != 0 || action->key_code != 0) {
                usb_hid_keyboard_tap(action->modifier, action->key_code);
            }
            break;
        case ACTION_VOICE_TOGGLE_RELEASE: {
            // Guard against too-fast release (<120ms) so target app receives discrete start & stop taps
            uint32_t elapsed = millis() - s_voice_press_ms;
            if (elapsed < 120) {
                delay(120 - elapsed);
            }
            // Tap hotkey again to trigger stop & transcribe, then end audio session
            if (action->modifier != 0 || action->key_code != 0) {
                usb_hid_keyboard_tap(action->modifier, action->key_code);
            }
            app_log("AUDIO", "Session ended: frames=%lu, samples=%lu, underruns=%lu, uac_stream=%d",
                    (unsigned long)g_audio_pipeline.total_frames_decoded,
                    (unsigned long)g_audio_pipeline.total_samples_pushed,
                    (unsigned long)g_audio_pipeline.underrun_count,
                    uac_microphone_is_streaming() ? 1 : 0);
            audio_pipeline_stop_session(&g_audio_pipeline);
            break;
        }
        default:
            break;
    }
}

void usb_audio_task(void) {
    uac_microphone_task();
}

} // extern "C"
