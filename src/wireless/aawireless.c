/* The POSIX interfaces of the shared memory, the clock and the threads. On the
 * car the build defines _QNX_SOURCE, which exposes them; on a host the strict
 * -std=c99 does not, and the functions would be used without a declaration. */
#if !defined(__QNX__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

/*
 * aawireless: the helper that owns the wireless side of Android Auto.
 *
 * The plugin (AAPlugin) starts this program and then runs the Android Auto
 * session in its own process. The two talk through shared memory, because the
 * session and the radio cannot live in the same binary: the session is under
 * the license of the plugin, the radio is under the license of the stack it
 * comes from.
 *
 * What this program does, in order:
 *
 *   1. It opens the shared link and says it is starting.
 *   2. It opens the dongle (the RTL8821CU) and brings up the 5 GHz access
 *      point, the address service and the Bluetooth stack.
 *   3. It says the radio is up. The phone finds the car over Bluetooth, opens
 *      the RFCOMM channel and gets the credentials of the access point and the
 *      address of the projection endpoint (aa_wpp.c).
 *   4. The phone joins the access point and opens the TCP connection. This
 *      program takes it and says the phone is on the line.
 *   5. From then on the bytes of the session travel through the shared link.
 *
 * The program ends when the plugin stops it (SIGTERM). The radio stays up
 * between the connections: the phone may come back, and a second session may
 * follow the first one.
 */
#include "aa_hfp.h"
#include "aa_wlan_link.h"
#include "aap_paths.h"
#include "aa_wpp.h"
#include "bt_sdp.h"
#include "bt_stack.h"
#include "usb_rtl8821cu_qnx.h"
#include "wl_log.h"
#include "wl_sock.h"
#include "wl_wireless.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stddef.h>
#include <sys/stat.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define TAG "aawl"

/* Where the dongle's firmware and the state (the passphrase, the paired
 * phones) live. Same directory as the rest of the plugin. */
#define FW_DIR "/mnt/hbdebug/aap/fw"
#define STATE_DIR "/mnt/hbdebug/aap/state"

/* The name of the access point. The phone is told it in the setup message. */
#define AP_SSID "BMW CIC"

/* How long to wait for the dongle, in milliseconds. */
#define DONGLE_WAIT_MS 15000

static aa_wlan_hdr *g_link;
static int g_link_fd = -1;
static struct wl_wireless *g_wl;
static uint16_t g_bound_port;      /* the port the projection endpoint listens on */
static int g_sock = -1;
static volatile int g_stop;
/* The connection to the phone is over. The two proxy threads watch it: they must
 * end before the next connection starts, or the bytes of two phones would end up
 * in the same ring. */
static volatile int g_conn_end;

/* The projection protocol of the channel that is open. The reader thread owns
 * it: the Bluetooth thread only starts a new one, and the reader of the old
 * channel ends with the protocol of that channel. Two threads must never touch
 * one instance: the Bluetooth thread used to free the instance while the reader
 * of the old channel was still reading from it. */
struct wpp_channel {
    struct wl_stream *stream;
    struct aa_wpp *wpp;
};
static pthread_mutex_t g_channel_lock = PTHREAD_MUTEX_INITIALIZER;
static struct wpp_channel *g_channel;   /* the channel that is open */

static int64_t wl_now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return ((int64_t)t.tv_sec * 1000) + (t.tv_nsec / 1000000);
}

static void wl_nap_ms(int ms)
{
    struct timespec t;
    t.tv_sec = ms / 1000;
    {
        long rest = (long)ms % 1000;
        t.tv_nsec = rest * 1000000L;
    }
    nanosleep(&t, 0);
}

/* ---- the shared link ---- */

static int link_open(void)
{
    int fd;
    void *p;
    aa_wlan_hdr *h;
    fd = shm_open(AA_WLAN_LINK_NAME, O_RDWR | O_CREAT, AA_WLAN_LINK_MODE);
    if (fd < 0) {
        LOGE(TAG, "cannot open the link %s", AA_WLAN_LINK_NAME);
        return -1;
    }
    if (ftruncate(fd, AA_WLAN_BYTES) < 0) {
        LOGE(TAG, "cannot size the link");
        close(fd);
        return -1;
    }
    p = mmap(0, AA_WLAN_BYTES, (PROT_READ | PROT_WRITE), MAP_SHARED, fd, 0);
    if (p == MAP_FAILED) {
        LOGE(TAG, "cannot map the link");
        close(fd);
        return -1;
    }
    h = (aa_wlan_hdr *)p;
    if (h->magic != AA_WLAN_LINK_MAGIC) {
        memset(h, 0, sizeof *h);
        h->magic = AA_WLAN_LINK_MAGIC;
        h->size = AA_WLAN_BYTES;
    } else {
        /* A run before this one left bytes in the rings. */
        h->rx.wpos = 0;
        h->rx.rpos = 0;
        h->tx.wpos = 0;
        h->tx.rpos = 0;
    }
    h->reason = AA_WLAN_FAIL_NONE;
    g_link = h;
    g_link_fd = fd;
    return 0;
}

static void link_state(uint32_t state)
{
    if (g_link != NULL) {
        g_link->state = state;
    }
}

/* The rings belong to one connection: what is left of the last one is not part
 * of the next session. The helper resets them before it says the phone is in,
 * so the session, which only reads the state, never sees a half written ring. */
static void link_reset(void)
{
    if (g_link == NULL) {
        return;
    }
    g_link->rx.wpos = 0;
    g_link->rx.rpos = 0;
    g_link->tx.wpos = 0;
    g_link->tx.rpos = 0;
}

/* The plugin stops the helper with a signal. The handler only sets the flag:
 * everything else happens in the main loop, where it is safe. */
static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

/* ---- the Bluetooth side: the wireless projection protocol ---- */

static int wl_wpp_send(void *user, const uint8_t *b, size_t n)
{
    struct wl_stream *s = user;
    if (!s) {
        return -1;
    }
    return (s->write(s, b, n) == 0) ? (int)n : -1;
}

static void wpp_ready(void *user)
{
    (void)user;
    LOGI(TAG, "the phone has the access point and the address: waiting for the TCP connection");
}

static void wpp_rejected(void *user, int reason)
{
    (void)user;
    LOGW(TAG, "the phone refused the projection: reason %d", reason);
    /* The session waits for the phone: it must be told that the phone will
     * not come, and why. */
    if (g_link != NULL) {
        g_link->reason = AA_WLAN_FAIL_REFUSED;
        link_state(AA_WLAN_FAILED);
    }
}

/* Reads the RFCOMM channel and feeds the protocol.
 *
 * The channel of the projection lives as long as the phone keeps it open, not
 * as long as the TCP connection of the projection lives: the phone talks to it
 * over Bluetooth while the projection runs over the network, and the two end
 * at different times. The reader therefore stops only when the channel itself
 * ends, so that the phone stays reachable and can be invited again. */
static void *rfcomm_reader(void *arg)
{
    struct wpp_channel *ch = arg;
    struct wl_stream *s = ch->stream;
    uint8_t buf[512];
    int current;
    for (;;) {
        int n = s->read(s, buf, sizeof buf, 500);
        if ((g_stop != 0) || (n < 0)) {
            break;
        }
        if ((n > 0) && (ch->wpp != NULL)) {
            if (aa_wpp_feed(ch->wpp, buf, (size_t)n) < 0) {
                /* The stream is out of step: there is no way to find the next
                 * frame in it. The link is over. */
                LOGW(TAG, "the phone sent something the protocol does not understand");
                break;
            }
        }
        if (ch->wpp != NULL) {
            /* The protocol waits for the phone: the read times out every now
             * and then, and the wait has to end some way. */
            aa_wpp_tick(ch->wpp);
        }
    }
    LOGI(TAG, "the Bluetooth link with the phone is gone");
    /* A phone that comes back opens a new channel: the reader of the old one
     * must not say that the phone is gone. It is the current channel only if
     * no other one has taken its place. */
    pthread_mutex_lock(&g_channel_lock);
    current = (g_channel == ch);
    if (current) {
        g_channel = NULL;
    }
    pthread_mutex_unlock(&g_channel_lock);
    /* The protocol of this channel goes with the channel: nobody else holds
     * it, and the Bluetooth thread never touches it. */
    if (ch->wpp != NULL) {
        aa_wpp_destroy(ch->wpp);
        ch->wpp = NULL;
    }
    free(ch);
    if (current) {
        link_state(AA_WLAN_PHONE_OUT);
    }
    return 0;
}

static void on_rfcomm_ready(void *user, struct wl_stream *stream, const char *peer_mac,
                           unsigned channel)
{
    struct aa_wpp_cfg cfg;
    struct aa_wpp *wpp;
    struct wpp_channel *ch;
    pthread_t reader;
    char bssid[18];
    const uint8_t *raw;

    (void)user;
    if (channel == BT_SDP_HFP_SERVER_CH) {
        /* The hands-free profile: the phone asks who the car is, and the
         * answers tell it. A phone that gets none shows the connection as
         * failed, and its Android Auto app wants a hands-free connection. */
        (void)aa_hfp_start(stream);
        return;
    }
    if (channel != BT_SDP_AA_SERVER_CH) {
        /* Another profile of the phone opened a channel. The projection has its
         * own: the phone opens it when it is ready. */
        LOGI(TAG, "the phone opened the Bluetooth channel %u: not the projection", channel);
        return;
    }
    LOGI(TAG, "the phone opened the projection channel");
    /* A phone that comes back opens a new channel: the protocol of the old one
     * goes with its reader, and the old reader must not say that the phone is
     * gone. This thread never touches the old channel again. */

    memset(&cfg, 0, sizeof cfg);
    cfg.ssid = wl_wireless_ssid(g_wl);
    raw = wl_wireless_bssid(g_wl);
    if (raw != NULL) {
        snprintf(bssid, sizeof bssid, "%02x:%02x:%02x:%02x:%02x:%02x", raw[0], raw[1], raw[2],
                 raw[3], raw[4], raw[5]);
        cfg.bssid = bssid;
    }
    cfg.passphrase = wl_wireless_passphrase(g_wl);
    cfg.channel = (uint8_t)wl_wireless_channel(g_wl);
    cfg.ip_address = wl_wireless_ipv4(g_wl);
    cfg.port = g_bound_port ? g_bound_port : WPP_PROJECTION_PORT;
    cfg.send = wl_wpp_send;
    cfg.user = stream;
    cfg.on_ready = wpp_ready;
    cfg.on_rejected = wpp_rejected;

    wpp = aa_wpp_create(&cfg);
    if (!wpp) {
        LOGE(TAG, "no room for the protocol state");
        return;
    }
    if (aa_wpp_start(wpp) != 0) {
        LOGE(TAG, "cannot ask the phone for its version");
        aa_wpp_destroy(wpp);
        return;
    }
    ch = calloc(1, sizeof *ch);
    if (!ch) {
        LOGE(TAG, "no room for the channel");
        aa_wpp_destroy(wpp);
        return;
    }
    ch->stream = stream;
    ch->wpp = wpp;
    /* The channel is the current one before the reader starts: a reader that
     * ends at once has to find it there. */
    pthread_mutex_lock(&g_channel_lock);
    g_channel = ch;
    pthread_mutex_unlock(&g_channel_lock);
    if (pthread_create(&reader, NULL, rfcomm_reader, ch) == 0) {
        pthread_detach(reader);
    } else {
        LOGE(TAG, "cannot read the projection channel");
        pthread_mutex_lock(&g_channel_lock);
        if (g_channel == ch) {
            g_channel = NULL;
        }
        pthread_mutex_unlock(&g_channel_lock);
        aa_wpp_destroy(wpp);
        free(ch);
    }
}

/* ---- the TCP side ---- */

/* The phone to the session. */
static void *sock_to_session(void *arg)
{
    uint8_t buf[8192];
    (void)arg;
    for (;;) {
        int n = wl_sock_recv(g_sock, buf, sizeof buf, 500);
        uint32_t off = 0;
        if (n == WL_SOCK_CLOSED) {
            break;
        }
        if (n > 0) {
            /* What came in is given to the session first: the end of the
             * connection must not throw away the last bytes of the phone. */
            while (off < (uint32_t)n) {
                uint32_t room, chunk, want;
                want = (uint32_t)n - (uint32_t)off;
                room = aa_wlan_room(&g_link->rx);
                while (room == 0) {
                    if ((g_stop != 0) || (g_conn_end != 0)) {
                        return 0;
                    }
                    wl_nap_ms(2);
                    room = aa_wlan_room(&g_link->rx);
                }
                chunk = (room < want) ? room : want;
                aa_wlan_ring_write(&g_link->rx, aa_wlan_rx_data(g_link), buf + off, chunk);
                off += chunk;
            }
        }
        if ((g_stop != 0) || (g_conn_end != 0)) {
            /* The connection is over: this thread leaves the socket before it
             * is closed, so that the socket table of lwIP does not keep a
             * thread waiting on a socket that is handed to the next
             * connection. */
            break;
        }
    }
    LOGI(TAG, "the phone closed the projection connection");
    link_state(AA_WLAN_PHONE_OUT);
    return 0;
}

/* The session to the phone. */
static void *session_to_sock(void *arg)
{
    uint8_t buf[8192];
    (void)arg;
    for (;;) {
        uint32_t pending = aa_wlan_pending(&g_link->tx);
        uint32_t n;
        if ((g_stop != 0) || (g_conn_end != 0)) {
            break;
        }
        if (pending == 0) {
            wl_nap_ms(2);
            continue;
        }
        n = pending < sizeof buf ? pending : (uint32_t)sizeof buf;
        {
            uint32_t got = aa_wlan_ring_read(&g_link->tx, aa_wlan_tx_data(g_link), buf, n);
            if (got == 0) {
                continue;
            }
            n = got;
        }
        if (wl_sock_send_all(g_sock, buf, n) < 0) {
            break;
        }
    }
    return 0;
}

/* ---- the main ---- */

/* The log goes to a file when the plugin names one, the way cicaalive does. */
static FILE *g_logf;

static void log_to_file(const char *line)
{
    if (g_logf != NULL) {
        /* A log that cannot be written must not take the program down, but the
         * failure is worth knowing: the disk may be full. */
        if ((fputs(line, g_logf) == EOF) || (fputc('\n', g_logf) == EOF) || (fflush(g_logf) != 0)) {
            fclose(g_logf);
            g_logf = NULL;
        }
    }
}

int main(int argc, char **argv)
{
    struct rtl_usb *wlan = NULL;
    struct bt_hci_usb *bt = NULL;
    struct wl_rtl_qnx *qnx;
    struct wl_wireless_cfg cfg;
    pthread_t t1, t2;
    bool have_t1 = false, have_t2 = false;
    int64_t deadline;
    int bound_port = 0;
    int listen_fd = -1;

    wl_log_threshold = WL_LOG_INFO;

    /* The plugin stops the helper with SIGTERM: the radio must go down in an
     * orderly way, not with the process in the middle of a transfer. */
    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);

    /* The plugin starts the helpers the same way: argv[1] is the command,
     * argv[2] the log file (it gives it when logging is on). Without one the
     * helper writes beside the other logs, so that a test in a car leaves a
     * trace even when the logging of the plugin is off. */
    {
        const char *logp = (argc > 2) ? argv[2] : 0;
        if (logp == 0 || logp[0] == '\0') {
            logp = AAP_LOGDIR "/aawireless.log";
        }
        mkdir(AAP_LOGDIR, 0755);
        g_logf = fopen(logp, "a");
        if (g_logf != NULL) {
            wl_log_sink = log_to_file;
        }
        else {
            LOGW(TAG, "cannot open the log file %s", logp);
        }
    }

    if (link_open() != 0) {
        return 1;
    }
    link_state(AA_WLAN_STARTING);
    LOGI(TAG, "the wireless helper starts");

    /* The dongle. */
    deadline = wl_now_ms() + DONGLE_WAIT_MS;
    qnx = wl_rtl_qnx_open(deadline, 0, &wlan, &bt);
    if (!qnx) {
        LOGE(TAG, "no Wi-Fi dongle");
        g_link->reason = AA_WLAN_FAIL_NO_DONGLE;
        link_state(AA_WLAN_FAILED);
        return 2;
    }

    /* The access point, the address service and the Bluetooth stack. */
    memset(&cfg, 0, sizeof cfg);
    cfg.name = AP_SSID;
    cfg.fw_dir = FW_DIR;
    cfg.state_dir = STATE_DIR;
    cfg.on_rfcomm_ready = on_rfcomm_ready;
    cfg.on_rfcomm_closed = NULL;
    g_wl = wl_wireless_start(wlan, bt, &cfg);
    if (!g_wl) {
        const char *step = wl_wireless_failed_step();
        LOGE(TAG, "the radio did not come up: %s", step ? step : "unknown");
        g_link->reason = AA_WLAN_FAIL_RADIO;
        link_state(AA_WLAN_FAILED);
        wl_rtl_qnx_close(qnx);
        return 3;
    }
    LOGI(TAG, "the access point is up: %s, channel %d", wl_wireless_ssid(g_wl),
         wl_wireless_channel(g_wl));
    link_state(AA_WLAN_RADIO_UP);

    /* The projection endpoint. The phone connects here after it joined the
     * access point. */
    listen_fd = wl_sock_tcp_listen(0, WPP_PROJECTION_PORT, &bound_port);
    g_bound_port = (uint16_t)bound_port;
    if (listen_fd < 0) {
        LOGE(TAG, "cannot listen on the port %d", WPP_PROJECTION_PORT);
        g_link->reason = AA_WLAN_FAIL_PORT;
        link_state(AA_WLAN_FAILED);
        wl_wireless_stop(g_wl);
        wl_rtl_qnx_close(qnx);
        return 4;
    }
    LOGI(TAG, "waiting for the phone on the port %d", bound_port);

    /* The radio stays up until the plugin stops the helper: the phone may join
     * the access point again, and a second session may follow the first one. */
    for (;;) {
        struct wl_addr peer;
        int fd = wl_sock_accept(listen_fd, 1000, &peer);
        if (fd == WL_SOCK_ACCEPT_TIMEOUT) {
            if (g_stop != 0) {
                break;
            }
            if (wl_wireless_dongle_gone(g_wl)) {
                /* The dongle was unplugged: nothing can come back over it, and
                 * the helper waits for a phone that can never arrive. The plugin
                 * starts a new one, which waits for the dongle the same way. */
                LOGE(TAG, "the dongle is gone: the helper ends");
                if (g_link != NULL) {
                    g_link->reason = AA_WLAN_FAIL_NO_DONGLE;
                }
                link_state(AA_WLAN_FAILED);
                break;
            }
            continue;
        }
        if (fd < 0) {
            if (g_stop != 0) {
                break;
            }
            LOGW(TAG, "cannot take the phone's connection: %d", errno);
            wl_nap_ms(200);
            continue;
        }
        g_sock = fd;
        link_reset();
        /* The connection has ten seconds to live: the frames of the session are
         * small and often, and Nagle would hold them back. */
        wl_sock_tcp_tune(fd);
        LOGI(TAG, "the phone is on the line");
        g_conn_end = 0;
        have_t1 = (pthread_create(&t1, NULL, sock_to_session, 0) == 0);
        have_t2 = (pthread_create(&t2, NULL, session_to_sock, 0) == 0);
        if (!have_t1 || !have_t2) {
            LOGE(TAG, "cannot start the threads of the connection");
            g_conn_end = 1;
            if (g_link != NULL) {
                g_link->reason = AA_WLAN_FAIL_THREADS;
            }
            link_state(AA_WLAN_FAILED);
            if (g_sock >= 0) {
                wl_sock_shutdown(g_sock);
            }
            if (have_t1) {
                pthread_join(t1, NULL);
            }
            if (have_t2) {
                pthread_join(t2, NULL);
            }
            if (g_sock >= 0) {
                wl_sock_close(g_sock);
                g_sock = -1;
            }
            continue;
        }
        /* The state comes after the threads: a session that finds the phone on
         * the line must find the pumps that carry its bytes. */
        link_state(AA_WLAN_PHONE_IN);
        /* Wait for the phone to go. Only the helper writes the state: the session
         * does not know whether the phone is still on the line. */
        while ((g_link->state == AA_WLAN_PHONE_IN) && (g_stop == 0)) {
            wl_nap_ms(200);
        }
        if (g_stop != 0) {
            break;
        }
        /* The phone is gone: close the connection and wait for the next one. */
        LOGI(TAG, "the phone is gone: waiting for the next one");
        link_state(AA_WLAN_PHONE_OUT);
        g_conn_end = 1;
        if (g_sock >= 0) {
            /* The shutdown wakes the thread that waits in select() on the
             * socket; the socket itself is closed after the threads are gone,
             * because a socket that is closed while a thread waits on it
             * stays marked in the socket table of lwIP, and the next
             * connection then finds the mark there. */
            wl_sock_shutdown(g_sock);
        }
        if (have_t1) {
            pthread_join(t1, NULL);
        }
        if (have_t2) {
            pthread_join(t2, NULL);
        }
        if (g_sock >= 0) {
            wl_sock_close(g_sock);
            g_sock = -1;
        }
    }

    g_stop = 1;
    g_conn_end = 1;
    if (g_sock >= 0) {
        wl_sock_shutdown(g_sock);
        wl_sock_close(g_sock);
    }
    /* The protocol of the projection belongs to the reader of its channel:
     * that reader ends it when the channel does. This thread must not free it
     * under the reader's feet. */
    /* The answering of the hands-free profile reads from a channel of the
     * Bluetooth stack: it has to stop before the stack goes. */
    aa_hfp_stop();
    wl_wireless_stop(g_wl);
    wl_rtl_qnx_close(qnx);
    LOGI(TAG, "the wireless helper ends");
    return 0;
}
