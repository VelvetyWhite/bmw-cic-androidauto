/*
 * Minimal Bluetooth SDP server & client:
 *   - Server advertises the Android Auto accessory UUID 4de17a00-52cb-11e6-bdf4-
 *     0800200c9a66 on RFCOMM channel BT_SDP_AA_SERVER_CH (20), with L2CAP/RFCOMM
 *     as its protocol and SPP 0x1101 as its profile. The service class list
 *     holds the accessory UUID and nothing else: the phone's stack compares
 *     the UUIDs of a record by their length. This is the record the phone
 *     searches for to find a head unit that speaks wireless Android Auto.
 *   - Server advertises the iAP2 accessory UUID 00000000-deca-fade-deca-deafdecacaff
 *     on RFCOMM channel BT_SDP_IAP2_SERVER_CH (19).
 *   - Client queries the iPhone's iAP2 service UUID
 *     00000000-deca-fade-deca-deafdecacafe and extracts its RFCOMM channel.
 */
#ifndef BT_SDP_H
#define BT_SDP_H

#include <stddef.h>
#include <stdint.h>

#define BT_SDP_IAP2_SERVER_CH 19u
/* The hands-free service of the head unit: the phone pairs it, and the Android
 * Auto app of the phone watches the state of the profile. */
#define BT_SDP_HFP_SERVER_CH 21u
#define BT_SDP_AA_SERVER_CH 20u

/* Accessory UUID (00000000-deca-fade-deca-deafdecacaff) &
 * iPhone UUID    (00000000-deca-fade-deca-deafdecacafe). */
extern const uint8_t BT_UUID_IAP2_ACCESSORY[16];
extern const uint8_t BT_UUID_IAP2_IPHONE[16];

/* The Android Auto accessory UUID: 4de17a00-52cb-11e6-bdf4-0800200c9a66.
 * The phone looks for it in the SDP records of the devices around it. */
extern const uint8_t BT_UUID_AA_ACCESSORY[16];

/* Handles an incoming SDP request PDU from the remote phone and writes an SDP
 * response PDU into out. Returns response length (> 0) or 0 on malformed PDU. */
size_t bt_sdp_server_handle(const uint8_t *req, size_t req_len, uint8_t *out, size_t out_cap);

/* Builds an SDP ServiceSearchAttributeRequest (0x06) querying the remote phone
 * for BT_UUID_IAP2_IPHONE's ProtocolDescriptorList (0x0004). Returns PDU length. */
size_t bt_sdp_client_build_iap2_req(uint16_t tid, uint8_t *out, size_t out_cap);
/* The hands-free service of the phone: the head unit connects to it, and that
 * is what makes the phone notice that the head unit is there. */
#define BT_UUID_HFP_AG 0x111fu
/* Asks for the RFCOMM channel of a service of the peer, by its 16 bit UUID. */
size_t bt_sdp_client_build_u16_req(uint16_t tid, uint8_t *out, size_t out_cap, uint16_t uuid);

/* Parses an SDP ServiceSearchAttributeResponse (0x07) and extracts the RFCOMM
 * channel (1..30) associated with Protocol UUID 0x0003.
 * Returns channel (1..30), or -1 if not found / error. */
int bt_sdp_client_parse_rfcomm_ch(const uint8_t *rsp, size_t rsp_len);

#endif
