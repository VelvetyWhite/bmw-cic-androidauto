"""The Bluetooth SDP server must answer the query the phone sends to find a head unit.

The phone looks for the Android Auto accessory UUID 4de17a00-52cb-11e6-bdf4-0800200c9a66
in the SDP records of the devices around it. If the server does not answer with that
record, the phone never asks for the RFCOMM channel and the head unit stays invisible.

The test builds the two requests a phone sends (a service search and a service search
with attributes), runs them through the real server and checks the answers.
"""
from pathlib import Path
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"

code = r"""
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include "bt_sdp.h"

/* The Android Auto accessory UUID, as it goes on the wire. */
static const uint8_t AA_UUID[16] = {
    0x4d, 0xe1, 0x7a, 0x00, 0x52, 0xcb, 0x11, 0xe6,
    0xbd, 0xf4, 0x08, 0x00, 0x20, 0x0c, 0x9a, 0x66,
};
static const uint8_t IAP2_UUID[16] = {
    0x00, 0x00, 0x00, 0x00, 0xde, 0xca, 0xfa, 0xde,
    0xde, 0xca, 0xde, 0xaf, 0xde, 0xca, 0xca, 0xff,
};
#define AA_HANDLE 0x00010003u
#define IAP2_HANDLE 0x00010001u

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

/* A service search request for one 128 bit UUID. */
static size_t build_search(uint8_t *out, const uint8_t uuid[16], uint16_t tid)
{
    size_t o = 0;
    out[o++] = 0x02; /* SDP_SERVICE_SEARCH_REQ */
    put16(out + o, tid); o += 2;
    size_t plen_at = o;
    o += 2;
    out[o++] = 0x35; out[o++] = 17;      /* a sequence with one element */
    out[o++] = 0x1c;                     /* a 128 bit UUID */
    memcpy(out + o, uuid, 16); o += 16;
    put16(out + o, 16); o += 2;            /* max 16 records, a raw uint16 */
    put16(out + plen_at, (uint16_t)(o - plen_at - 2));
    return o;
}

/* A service search with attributes: the UUID plus the class and protocol lists. */
static size_t build_search_attr(uint8_t *out, const uint8_t uuid[16], uint16_t tid)
{
    size_t o = 0;
    out[o++] = 0x06; /* SDP_SERVICE_SEARCH_ATTR_REQ */
    put16(out + o, tid); o += 2;
    size_t plen_at = o;
    o += 2;
    out[o++] = 0x35; out[o++] = 17;
    out[o++] = 0x1c;
    memcpy(out + o, uuid, 16); o += 16;
    put16(out + o, 512); o += 2;           /* max bytes, a raw uint16 */
    out[o++] = 0x35; out[o++] = 6;                    /* two attribute ids */
    out[o++] = 0x09; put16(out + o, 0x0001); o += 2;  /* ServiceClassIDList */
    out[o++] = 0x09; put16(out + o, 0x0004); o += 2;  /* ProtocolDescriptorList */
    out[o++] = 0;                            /* continuation state: none */
    put16(out + plen_at, (uint16_t)(o - plen_at - 2));
    return o;
}

static int has_bytes(const uint8_t *hay, size_t n, const uint8_t *needle, size_t nl)
{
    for (size_t i = 0; i + nl <= n; i++)
        if (!memcmp(hay + i, needle, nl))
            return 1;
    return 0;
}

int main(void)
{
    uint8_t req[128], rsp[1024];
    size_t n, rl;

    /* 1. The phone searches for the Android Auto UUID. The answer must name our record. */
    n = build_search(req, AA_UUID, 0x0001);
    rl = bt_sdp_server_handle(req, n, rsp, sizeof rsp);
    assert(rl > 0);
    assert(rsp[0] == 0x03); /* SDP_SERVICE_SEARCH_RSP */
    uint16_t count = (uint16_t)((rsp[5] << 8) | rsp[6]);
    assert(count >= 1);
    int found = 0;
    for (uint16_t i = 0; i < count; i++) {
        uint32_t h = ((uint32_t)rsp[9 + 4 * i] << 24) | ((uint32_t)rsp[10 + 4 * i] << 16) |
                     ((uint32_t)rsp[11 + 4 * i] << 8) | rsp[12 + 4 * i];
        if (h == AA_HANDLE)
            found = 1;
    }
    assert(found); /* the Android Auto record must be in the answer */

    /* 2. The phone asks for the class and the protocol of that record. */
    n = build_search_attr(req, AA_UUID, 0x0002);
    rl = bt_sdp_server_handle(req, n, rsp, sizeof rsp);
    assert(rl > 0);
    assert(rsp[0] == 0x07); /* SDP_SERVICE_SEARCH_ATTR_RSP */
    assert(has_bytes(rsp, rl, AA_UUID, 16)); /* the class list carries the UUID */
    /* The protocol list: L2CAP with the RFCOMM port (0x0003), then RFCOMM with
     * the channel. The port must be the one the radio listens on: a phone that
     * reads another one connects nowhere and says "couldn't connect". */
    static const uint8_t want_proto[] = {0x19, 0x00, 0x03, 0x08, BT_SDP_AA_SERVER_CH};
    assert(has_bytes(rsp, rl, want_proto, sizeof want_proto));
    static const uint8_t want_l2cap[] = {0x19, 0x03, 0x00};
    assert(has_bytes(rsp, rl, want_l2cap, sizeof want_l2cap));
    assert(BT_SDP_AA_SERVER_CH != BT_SDP_IAP2_SERVER_CH);

    /* 3. The iAP2 record must still be found by its own UUID. */
    n = build_search(req, IAP2_UUID, 0x0003);
    rl = bt_sdp_server_handle(req, n, rsp, sizeof rsp);
    assert(rl > 0);
    count = (uint16_t)((rsp[5] << 8) | rsp[6]);
    found = 0;
    for (uint16_t i = 0; i < count; i++) {
        uint32_t h = ((uint32_t)rsp[9 + 4 * i] << 24) | ((uint32_t)rsp[10 + 4 * i] << 16) |
                     ((uint32_t)rsp[11 + 4 * i] << 8) | rsp[12 + 4 * i];
        if (h == IAP2_HANDLE)
            found = 1;
    }
    assert(found);

    /* 4. A search for the Android Auto UUID must not return the iAP2 record: the
     *    phone would then connect to a service that speaks iAP2, not Android Auto. */
    n = build_search(req, AA_UUID, 0x0004);
    rl = bt_sdp_server_handle(req, n, rsp, sizeof rsp);
    count = (uint16_t)((rsp[5] << 8) | rsp[6]);
    for (uint16_t i = 0; i < count; i++) {
        uint32_t h = ((uint32_t)rsp[9 + 4 * i] << 24) | ((uint32_t)rsp[10 + 4 * i] << 16) |
                     ((uint32_t)rsp[11 + 4 * i] << 8) | rsp[12 + 4 * i];
        assert(h != IAP2_HANDLE);
    }

    printf("bt_sdp: android auto record found, class and channel correct\n");
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        (td / "main.c").write_text(code, encoding="utf-8")
        exe = td / "t"
        r = subprocess.run(
            ["gcc", "-std=gnu99", "-Wall", "-Wextra", "-g", "-O1",
             "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
             "-fno-sanitize-recover=all",
             "-o", str(exe), str(td / "main.c"),
             str(src / "bt" / "bt_sdp.c"), "-I", str(src / "bt")],
            capture_output=True, text=True)
        if r.returncode:
            print(r.stderr)
            return 1
        r = subprocess.run([str(exe)], capture_output=True, text=True,
                           env={"ASAN_OPTIONS": "detect_leaks=1", "PATH": "/usr/bin:/bin"})
        sys_out = r.stdout + r.stderr
        print(sys_out.strip())
        return r.returncode


if __name__ == "__main__":
    raise SystemExit(main())
