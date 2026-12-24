#!/usr/bin/env python3
"""Out-of-range guest input against the real functions, under ASan/UBSan.

Each function is lifted from the source by its signature and compiled with a
small stand-in for the emulator around it. Run: python3 tests/test-guest-bounds.py
"""
import os
import re
import subprocess
import tempfile

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")


def fn(name, signature):
    text = open(os.path.join(SRC, name), encoding="latin1").read()
    start = text.index(signature)
    start = text.rindex("\n", 0, start) + 1
    return text[start:text.index("\n}\n", start) + 3]


def defines(name, prefix):
    text = open(os.path.join(SRC, name), encoding="latin1").read()
    return "\n".join(re.findall(r"^#define (?:%s).*$" % prefix, text, re.M)) + "\n"


HEAD = r"""
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
typedef uint8_t uae_u8; typedef uint16_t uae_u16; typedef uint32_t uae_u32;
typedef int64_t uae_s64; typedef uint64_t uae_u64; typedef uint32_t uaecptr;
typedef char uae_char; typedef char TCHAR;
#define _T(x) x
#define write_log(...) do {} while (0)
"""

A2065 = HEAD + defines("a2065.cpp", "RAM_|TX_|MAX_PACKET_SIZE|CSR0_|MODE_") + r"""
#define DUMPPACKET 0
static uae_u8 *boardram, *transmitbuffer;
static uae_u8 fakemac[6] = {0,0x80,0x10,1,2,3}, realmac[6] = {2,0,0,1,2,3};
static uae_u32 am_tdr_tlen = 128, am_tdr_tdra; static int tdr_offset, transmitlen, sent;
static uae_u16 csr[4], am_mode; static int log_a2065, log_transmit; static void *td, *sysdata;
static void ethernet_trigger (void *, void *) { sent++; }
static void rethink_a2065 (void) {}
static uae_u16 gword (uae_u8 *p) { return (p[0] << 8) | p[1]; }
static void pword (uae_u8 *p, uae_u16 v) { p[0] = v >> 8; p[1] = v; }
""" + fn("a2065.cpp", "static int dofakemac (") + fn("a2065.cpp", "static int mungepacket (") \
    + fn("a2065.cpp", "static void do_transmit (") + r"""
static void ring (int n, int each) {
    for (int i = 0; i < n; i++) {
        uae_u8 *p = boardram + i * 8;
        pword (p, 0x1000); pword (p + 4, 65536 - each); pword (p + 6, 0);
        pword (p + 2, TX_OWN | (i == 0 ? TX_STP : 0) | (i == n - 1 ? TX_ENP : 0));
    }
    tdr_offset = 0; transmitlen = 0; sent = 0;
    do_transmit ();
}
int main () {
    boardram = (uae_u8 *) calloc (1, RAM_SIZE);
    transmitbuffer = (uae_u8 *) malloc (MAX_PACKET_SIZE);
    ring (1, 1514); assert (sent == 1 && transmitlen == 1514);
    ring (3, 500); assert (sent == 1 && transmitlen == 1500);
    ring (100, 1500); assert (sent == 0 && transmitlen == 0);
    ring (2, 4000); assert (sent == 0);
    ring (1, 4001); assert (sent == 0);
    srand (1);
    for (int i = 0; i < 400000; i++) {
        int len = rand () % 400;
        uae_u8 *p = (uae_u8 *) malloc (len ? len : 1);
        for (int j = 0; j < len; j++) p[j] = rand ();
        if (len > 40) {
            p[12] = 8; p[13] = i & 1 ? 6 : 0; p[14] = 0x40 | (rand () & 15); p[23] = 17;
            int h = 14 + (p[14] & 15) * 4;
            if (h + 42 < len) { p[h] = 0; p[h + 1] = 68; memcpy (p + h + 36, fakemac, 6); }
        }
        mungepacket (p, len);
        free (p);
    }
    puts ("a2065 ok");
}
"""

SCSI = HEAD + defines("scsi.cpp", "SCSI_MAX_TRANSFER|SCSI_DEFAULT_DATA") + r"""
struct scsi_data { uae_u8 cmd[16]; int blocksize; };
""" + fn("scsi.cpp", "static uae_s64 scsi_blocks10(") + fn("scsi.cpp", "static uae_s64 scsi_blocks12(") + r"""
static uae_u32 rl (uae_u8 *p) { return ((uae_u32) p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3]; }
""" + fn("hardfile.cpp", "static uae_u64 scsi_hd_transfer_len (") + r"""
int main () {
    scsi_data s; memset (&s, 0xff, sizeof s); s.blocksize = 512;
    assert (scsi_blocks10 (&s) == 65535LL * 512);
    assert (scsi_blocks12 (&s) == 0xffffffffLL * 512);
    uae_u8 r6[16] = {0x08}, w12[16] = {0xaa, 0, 0, 0, 0, 0, 0x80, 0, 0, 1};
    assert (scsi_hd_transfer_len (r6, 512) == 256 * 512);
    assert (scsi_hd_transfer_len (w12, 512) == 0x80000001ULL * 512);
    puts ("scsi ok");
}
"""

BSD = HEAD + r"""
#define ABFLAG_RAM 1
struct addrbank { int flags; };
static addrbank ram = {ABFLAG_RAM}, rom = {0};
#define RAMTOP 0x10000u
static uae_u8 *mem;
#define get_mem_bank(a) (*((a) < RAMTOP ? &ram : &rom))
static int valid_address (uaecptr a, uae_u32 n) { return a < RAMTOP && n <= RAMTOP - a; }
static uae_u8 get_byte (uaecptr a) { assert (a < RAMTOP); return mem[a]; }
static uae_u8 *get_real_address (uaecptr a) { return mem + a; }
""" + fn("bsdsocket.cpp", "bool guest_string (") + fn("bsdsocket.cpp", "uae_u8 *guest_buffer (") + r"""
int main () {
    mem = (uae_u8 *) malloc (RAMTOP); memset (mem, 'a', RAMTOP); strcpy ((char *) mem + 100, "www.amiga.de");
    char *d = (char *) malloc (64);
    assert (guest_string (d, 100, 64) && !strcmp (d, "www.amiga.de"));
    assert (!guest_string (d, 200, 64) && !d[0]);
    assert (!guest_string (d, RAMTOP - 8, 64) && !guest_string (d, 0xfffffff0u, 64));
    assert (guest_buffer (100, 1000) == mem + 100 && guest_buffer (100, 0));
    assert (!guest_buffer (RAMTOP - 8, 9) && !guest_buffer (8, 0xffffffffu) && !guest_buffer (0xf00000, 4));
    free (d); free (mem);
    puts ("bsdsocket ok");
}
"""

UAELIB = HEAD + fn("uaelib.cpp", "uaelib_guest_allowed") + r"""
int main () {
    for (long i = -5; i < 70000; i++) assert (!!uaelib_guest_allowed ((uae_u32) i) == (i == 0));
    puts ("uaelib ok");
}
"""

with tempfile.TemporaryDirectory() as tmp:
    for name, code in (("a2065", A2065), ("scsi", SCSI), ("bsdsocket", BSD), ("uaelib", UAELIB)):
        path = os.path.join(tmp, name)
        with open(path + ".cpp", "w") as f:
            f.write(code)
        subprocess.check_call(["g++", "-w", "-g", "-O1", "-fsanitize=address,undefined",
                               "-fno-sanitize-recover=all", path + ".cpp", "-o", path])
        subprocess.check_call([path])
