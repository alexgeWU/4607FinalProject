// =============================================================================
// btstack_config.h - BTstack build options for the glove (BLE peripheral only).
//
// Trimmed from the Pico SDK's example btstack_config_common.h: Classic
// Bluetooth, audio and the central role are gone; the glove only advertises,
// accepts one connection and sends HID reports. BTstack finds this file by
// name through the project's include path.
// =============================================================================
#ifndef BTSTACK_CONFIG_H
#define BTSTACK_CONFIG_H

// BLE features (ENABLE_BLE is set by the pico_btstack_ble library)
#define ENABLE_LE_PERIPHERAL
#define ENABLE_LE_SECURE_CONNECTIONS
#define ENABLE_LE_PRIVACY_ADDRESS_RESOLUTION          // recognise bonded computers that use random addresses
#define ENABLE_LE_ENHANCED_CONNECTION_COMPLETE_EVENT
#define ENABLE_SOFTWARE_AES128
#define ENABLE_MICRO_ECC_FOR_LE_SECURE_CONNECTIONS

// Buffers and sizes
#define HCI_OUTGOING_PRE_BUFFER_SIZE 4
#define HCI_ACL_PAYLOAD_SIZE (255 + 4)
#define HCI_ACL_CHUNK_SIZE_ALIGNMENT 4
#define MAX_NR_HCI_CONNECTIONS 1
#define MAX_NR_SM_LOOKUP_ENTRIES 3
#define MAX_NR_LE_DEVICE_DB_ENTRIES 16
#define MAX_ATT_DB_SIZE 512                 // no malloc for BTstack: fixed-size ATT database

// Avoid overrunning the bus shared with the CYW43 chip
#define MAX_NR_CONTROLLER_ACL_BUFFERS 3
#define ENABLE_HCI_CONTROLLER_TO_HOST_FLOW_CONTROL
#define HCI_HOST_ACL_PACKET_LEN 1024
#define HCI_HOST_ACL_PACKET_NUM 3
#define HCI_HOST_SCO_PACKET_LEN 120         // required with flow control; unused
#define HCI_HOST_SCO_PACKET_NUM 3           // (SCO is Classic-only audio)

// Pairing keys are kept in flash, so the computer reconnects after a reboot
#define NVM_NUM_DEVICE_DB_ENTRIES 16

// The Pico SDK always compiles BTstack's HCI dump file, which needs this
#define ENABLE_PRINTF_HEXDUMP

// HAL
#define HAVE_EMBEDDED_TIME_MS
#define HAVE_ASSERT                         // btstack_assert -> Pico SDK assert()

#endif
