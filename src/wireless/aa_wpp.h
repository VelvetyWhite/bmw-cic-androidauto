/*
 * The wireless projection protocol (WPP): what the phone and the head unit
 * say to each other over Bluetooth RFCOMM before the phone joins the access
 * point and opens the TCP connection.
 *
 * The phone finds the head unit over Bluetooth SDP, connects to the RFCOMM
 * channel of the Android Auto service and waits for the head unit to send
 * the Wi-Fi credentials and the address of the projection endpoint.
 *
 * The wire format of WPP is not the AA format:
 *
 *   frame = payload length u16 BE | message type u16 BE | protobuf payload
 *
 * After the TCP connection is up, the AA format takes over and the rest of
 * the session is the same as over USB.
 */
#ifndef AA_WPP_H
#define AA_WPP_H

#include <stddef.h>
#include <stdint.h>

/* The message types.
 *
 * Two sources give the numbers and they disagree. The protocol buffer
 * definitions name the phone's own enum (MESSAGE_WIFI_VERSION_REQUEST_BT and
 * so on) and give the ordinals used here. The reference document lists the
 * same messages with other numbers. The numbers below are the ones from the
 * protocol buffers; the other set is one #define away, because the first test
 * against a phone settles it. */
enum {
    WPP_WIFI_START_REQUEST = 1,
    WPP_WIFI_INFO_REQUEST = 2,        /* deprecated */
    WPP_WIFI_VERSION_REQUEST = 3,
    WPP_WIFI_VERSION_RESPONSE = 4,
    WPP_WIFI_INFO_RESPONSE = 5,       /* deprecated */
    WPP_WIFI_START_RESPONSE = 6,
    WPP_WIFI_CONNECT_STATUS = 7,      /* deprecated */
    WPP_WIFI_PING_REQUEST = 8,
    WPP_WIFI_PING_RESPONSE = 9,
    WPP_WIFI_SETUP_INFO = 10,
    WPP_WIFI_CONNECTION_REJECTION = 11,
};

/* The security mode of the access point. WPA2 personal is 8. */
#define WPP_SECURITY_WPA2_PERSONAL 8

/* The TCP port the phone connects to for the projection. */
#define WPP_PROJECTION_PORT 5277

struct aa_wpp;

/* Sends bytes to the phone. Returns the number of bytes taken, or < 0. */
typedef int (*aa_wpp_send_fn)(void *user, const uint8_t *b, size_t n);

struct aa_wpp_cfg {
    /* The access point the phone is to join. */
    const char *ssid;
    const char *bssid;        /* "aa:bb:cc:dd:ee:ff" */
    const char *passphrase;   /* the WPA2 pre-shared key */
    uint8_t channel;          /* the channel of the access point */
    /* The endpoint the phone is to connect to after it joined the network. */
    const char *ip_address;   /* "192.168.50.1" */
    uint16_t port;            /* WPP_PROJECTION_PORT */
    aa_wpp_send_fn send;
    void *user;
    /* Called when the phone answered the version request and the setup
     * information went out. The caller may now wait for the TCP connection. */
    void (*on_ready)(void *user);
    /* Called when the phone refused. */
    void (*on_rejected)(void *user, int reason);
};

/* Creates the protocol state. Does not send anything yet. */
struct aa_wpp *aa_wpp_create(const struct aa_wpp_cfg *cfg);
void aa_wpp_destroy(struct aa_wpp *w);

/* Starts the handshake: the version request goes out. Call it when the
 * RFCOMM connection with the phone is up. */
int aa_wpp_start(struct aa_wpp *w);

/* Feeds bytes received from the phone. Returns the number of bytes taken, or
 * < 0 on a protocol error. A frame may be split over several calls. */
int aa_wpp_feed(struct aa_wpp *w, const uint8_t *b, size_t n);

/* Whether the setup information has gone out and the phone has answered. */
int aa_wpp_is_ready(const struct aa_wpp *w);

#endif
