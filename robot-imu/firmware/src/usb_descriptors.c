#include <string.h>

#include "stm32g4xx.h"
#include "tusb.h"

// 0xCAFE is TinyUSB's example vendor ID: fine for own use, not for selling boards.
static const tusb_desc_device_t device = {
    .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE, .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC, .bDeviceSubClass = MISC_SUBCLASS_COMMON, .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE, .idVendor = 0xCAFE, .idProduct = 0x4016, .bcdDevice = 0x0001,
    .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3, .bNumConfigurations = 1};

static const uint8_t configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN, 0, 200),
    TUD_CDC_DESCRIPTOR(0, 0, 0x81, 8, 0x02, 0x82, 64)};

const uint8_t* tud_descriptor_device_cb(void) { return (const uint8_t*)&device; }
const uint8_t* tud_descriptor_configuration_cb(uint8_t index) { return (void)index, configuration; }

const uint16_t* tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
  static uint16_t out[32];
  (void)langid;
  char serial[25];
  const char* s;
  if (index == 0) {
    out[0] = TUSB_DESC_STRING << 8 | 4;
    out[1] = 0x0409;
    return out;
  }
  if (index == 1) s = "robot-imu";
  else if (index == 2) s = "Robot IMU";
  else if (index == 3) {
    const uint8_t* id = (const uint8_t*)UID_BASE;
    for (int i = 0; i < 24; ++i) serial[i] = "0123456789ABCDEF"[id[i / 2] >> (i % 2 ? 0 : 4) & 15];
    serial[24] = 0;
    s = serial;
  } else return NULL;
  size_t n = strlen(s);
  for (size_t i = 0; i < n; ++i) out[i + 1] = (uint8_t)s[i];
  out[0] = (uint16_t)(TUSB_DESC_STRING << 8 | (2 * n + 2));
  return out;
}
