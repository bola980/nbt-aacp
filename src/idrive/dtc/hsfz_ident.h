/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
 * hsfz_ident.h - validation of an HSFZ identification reply (UDP 6811).
 *
 * Discovery used to accept any UDP datagram that did not come from the head unit itself, so any
 * device on the link answering on the broadcast could be taken for the gateway and then receive
 * diagnostic requests. A real identification reply is an HSFZ frame (u32 length, u16 control)
 * whose text carries the vehicle identity: "BMWVIN" plus the VIN and the diagnostic address
 * ("DIAGADR10" for the ZGM, "DIAGADR63" for the head unit's own diagnostic app). Require the
 * length field to match the datagram, the control word to not be our own request echoed back,
 * and an identity marker that is not the head unit itself.
 *
 * Pure logic, host-tested in test_hsfz_ident_host.c.
 */
#ifndef HSFZ_IDENT_H
#define HSFZ_IDENT_H

#include <string.h>

static int hsfz_contains(const unsigned char *buf, int n, const char *needle)
{
    int m = (int)strlen(needle), i;
    if (m > n) return 0;
    for (i = 0; i + m <= n; ++i)
        if (memcmp(buf + i, needle, (size_t)m) == 0) return 1;
    return 0;
}

static int hsfz_ident_valid(const unsigned char *buf, int n)
{
    unsigned len, ctrl;
    if (!buf || n < 6 + 9) return 0;
    len = ((unsigned)buf[0] << 24) | ((unsigned)buf[1] << 16) |
          ((unsigned)buf[2] << 8) | (unsigned)buf[3];
    ctrl = ((unsigned)buf[4] << 8) | (unsigned)buf[5];
    if (len != (unsigned)(n - 6)) return 0;      /* framing must match the datagram exactly */
    if (ctrl == 0x0011) return 0;                /* our own identification request, echoed */
    if (hsfz_contains(buf, n, "DIAGADR63") || hsfz_contains(buf, n, "DIAG_ADR63"))
        return 0;                                /* the head unit's own diagnostic app, not a gateway */
    if (hsfz_contains(buf, n, "BMWVIN")) return 1;
    if (hsfz_contains(buf, n, "DIAGADR") || hsfz_contains(buf, n, "DIAG_ADR")) return 1;
    return 0;
}

#endif
