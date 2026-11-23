/* Descritores USB. VID/PID, textos e numero de serie iguais aos do CubeMX:
 * o numero de serie sai do UID do chip, entao a regra udev (ATTRS{serial})
 * que ja existe para /dev/stm_controller continua valendo. */
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_conf.h"

#define USBD_VID                     0x0483
#define USBD_PID_FS                  0x5740
#define USBD_LANGID_STRING           1033
#define USBD_MANUFACTURER_STRING     "STMicroelectronics"
#define USBD_PRODUCT_STRING_FS       "STM32 Virtual ComPort"
#define USBD_CONFIGURATION_STRING_FS "CDC Config"
#define USBD_INTERFACE_STRING_FS     "CDC Interface"
#define USB_SIZ_STRING_SERIAL        0x1A

static uint8_t *DeviceDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *LangIDStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *ManufacturerStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *ProductStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *SerialStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *ConfigStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *InterfaceStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);

USBD_DescriptorsTypeDef FS_Desc = {
  DeviceDescriptor,
  LangIDStrDescriptor,
  ManufacturerStrDescriptor,
  ProductStrDescriptor,
  SerialStrDescriptor,
  ConfigStrDescriptor,
  InterfaceStrDescriptor,
};

__ALIGN_BEGIN static uint8_t USBD_FS_DeviceDesc[USB_LEN_DEV_DESC] __ALIGN_END = {
  0x12, USB_DESC_TYPE_DEVICE,
  0x00, 0x02,                 /* bcdUSB 2.00 */
  0x02, 0x02, 0x00,           /* CDC */
  USB_MAX_EP0_SIZE,
  LOBYTE(USBD_VID), HIBYTE(USBD_VID),
  LOBYTE(USBD_PID_FS), HIBYTE(USBD_PID_FS),
  0x00, 0x02,                 /* bcdDevice */
  USBD_IDX_MFC_STR, USBD_IDX_PRODUCT_STR, USBD_IDX_SERIAL_STR,
  USBD_MAX_NUM_CONFIGURATION
};

__ALIGN_BEGIN static uint8_t USBD_LangIDDesc[USB_LEN_LANGID_STR_DESC] __ALIGN_END = {
  USB_LEN_LANGID_STR_DESC, USB_DESC_TYPE_STRING,
  LOBYTE(USBD_LANGID_STRING), HIBYTE(USBD_LANGID_STRING)
};

__ALIGN_BEGIN static uint8_t USBD_StrDesc[USBD_MAX_STR_DESC_SIZ] __ALIGN_END;

__ALIGN_BEGIN static uint8_t USBD_StringSerial[USB_SIZ_STRING_SERIAL] __ALIGN_END = {
  USB_SIZ_STRING_SERIAL, USB_DESC_TYPE_STRING,
};

static void IntToUnicode(uint32_t value, uint8_t *pbuf, uint8_t len)
{
  for (uint8_t idx = 0; idx < len; idx++) {
    uint8_t nib = (uint8_t)(value >> 28);
    pbuf[2 * idx] = nib < 0xA ? nib + '0' : nib + 'A' - 10;
    value <<= 4;
    pbuf[2 * idx + 1] = 0;
  }
}

static void Get_SerialNum(void)
{
  uint32_t s0 = *(uint32_t *)(UID_BASE);
  uint32_t s1 = *(uint32_t *)(UID_BASE + 0x4);
  uint32_t s2 = *(uint32_t *)(UID_BASE + 0x8);
  s0 += s2;
  if (s0 != 0) {
    IntToUnicode(s0, &USBD_StringSerial[2], 8);
    IntToUnicode(s1, &USBD_StringSerial[18], 4);
  }
}

static uint8_t *DeviceDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(USBD_FS_DeviceDesc);
  return USBD_FS_DeviceDesc;
}

static uint8_t *LangIDStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(USBD_LangIDDesc);
  return USBD_LangIDDesc;
}

static uint8_t *ManufacturerStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t *)USBD_MANUFACTURER_STRING, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *ProductStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t *)USBD_PRODUCT_STRING_FS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *SerialStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = USB_SIZ_STRING_SERIAL;
  Get_SerialNum();
  return USBD_StringSerial;
}

static uint8_t *ConfigStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t *)USBD_CONFIGURATION_STRING_FS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *InterfaceStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t *)USBD_INTERFACE_STRING_FS, USBD_StrDesc, length);
  return USBD_StrDesc;
}
