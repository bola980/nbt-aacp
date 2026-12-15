/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
// Host test for gps_freshness.hpp.
// Build: g++ -std=gnu++0x -O1 -Wall -Wextra -o /tmp/test_gps_freshness test_gps_freshness_host.cpp
#include "gps_freshness.hpp"
#include <cstdio>

static int checks = 0, failed = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failed; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); } } while (0)

int main() {
    using namespace gpsfresh;
    const int64_t now = 1797376800000LL;
    CHECK(fixFresh(now, now));
    CHECK(fixFresh(now - 4999, now));
    CHECK(fixFresh(now - 5000, now));
    CHECK(!fixFresh(now - 5001, now));        // stale: must not be stamped fresh
    CHECK(!fixFresh(now - 60000, now));
    CHECK(fixFresh(now + 1000, now));         // small clock skew tolerated
    CHECK(!fixFresh(now + 1001, now));        // future fix: not trustworthy
    CHECK(!fixFresh(0, now));                 // no timestamp: not fresh
    CHECK(!fixFresh(-1, now));
    CHECK(accuracyKnown(0));
    CHECK(accuracyKnown(5000));
    CHECK(!accuracyKnown(-1));                // unknown stays unknown, never fabricated
    CHECK(!accuracyKnown(2000000));
    printf("%d/%d checks passed\n", checks - failed, checks);
    return failed ? 1 : 0;
}
