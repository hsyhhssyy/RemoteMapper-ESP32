#pragma once

#include <stdint.h>

class String;

void usb_blackbox_init();
void usb_blackbox_task(bool usb_mounted);
void usb_blackbox_capture_line(const char* line);
void usb_blackbox_voice_sent();
void usb_blackbox_before_detach(uint32_t paused_ms, uint32_t settled_ms);
bool usb_blackbox_set_enabled(bool enabled);
String usb_blackbox_get_json();
