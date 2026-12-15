/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
/* Host test for hsfz_ident.h: only a framed HSFZ identification reply with a vehicle identity
 * marker that is not the head unit itself may pass.
 * Build: gcc -O1 -Wall -Wextra -o /tmp/test_hsfz_ident test_hsfz_ident_host.c
 */
#include <stdio.h>
#include <string.h>
#include "hsfz_ident.h"

static int checks = 0, failed = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failed; printf("FAIL %d %s\n", __LINE__, #cond); } } while (0)

static int frame(unsigned char *buf, unsigned ctrl, const char *text)
{
    int n = (int)strlen(text);
    buf[0] = 0; buf[1] = 0; buf[2] = (unsigned char)(n >> 8); buf[3] = (unsigned char)n;
    buf[4] = (unsigned char)(ctrl >> 8); buf[5] = (unsigned char)ctrl;
    memcpy(buf + 6, text, (size_t)n);
    return 6 + n;
}

int main(void)
{
    unsigned char buf[512];
    int n;

    n = frame(buf, 0x0012, "BMWVINWBA12345678901234;DIAGADR10;MAC001122334455");
    CHECK(hsfz_ident_valid(buf, n) == 1);
    n = frame(buf, 0x0012, "DIAGADR10");
    CHECK(hsfz_ident_valid(buf, n) == 1);
    n = frame(buf, 0x0012, "DIAG_ADR10");
    CHECK(hsfz_ident_valid(buf, n) == 1);

    /* the head unit's own diagnostic app is not a gateway, even with a VIN */
    n = frame(buf, 0x0012, "BMWVINWBA12345678901234;DIAGADR63");
    CHECK(hsfz_ident_valid(buf, n) == 0);
    n = frame(buf, 0x0012, "DIAG_ADR63");
    CHECK(hsfz_ident_valid(buf, n) == 0);

    /* any other datagram on the link must not be taken for the gateway */
    n = frame(buf, 0x0012, "hello from some other device");
    CHECK(hsfz_ident_valid(buf, n) == 0);
    n = frame(buf, 0x0011, "BMWVINWBA12345678901234;DIAGADR10");   /* our request echoed */
    CHECK(hsfz_ident_valid(buf, n) == 0);
    n = frame(buf, 0x0012, "BMWVINWBA12345678901234;DIAGADR10");
    buf[3] ^= 0x01;                                                /* length field lies */
    CHECK(hsfz_ident_valid(buf, n) == 0);
    CHECK(hsfz_ident_valid(buf, 8) == 0);
    CHECK(hsfz_ident_valid(NULL, 100) == 0);
    memset(buf, 0xFF, sizeof(buf));
    CHECK(hsfz_ident_valid(buf, sizeof(buf)) == 0);

    printf("%d/%d checks passed\n", checks - failed, checks);
    return failed ? 1 : 0;
}
