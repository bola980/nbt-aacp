/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
// Host test for cluster_lifecycle.hpp: generation supersession, stale finish, spawn rollback,
// cluster-off decisions.
// Build: g++ -std=gnu++0x -O1 -Wall -Wextra -o /tmp/test_cluster_lifecycle test_cluster_lifecycle_host.cpp
#include "cluster_lifecycle.hpp"
#include <cstdio>

static int checks = 0, failed = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failed; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); } } while (0)

int main() {
    using namespace clife;
    Lifecycle lc;
    CHECK(!lc.busy && lc.runningJob == -1 && lc.generation == 0);

    // demo, then a layout change supersedes it: the demo script is no longer current
    unsigned demo = lc.begin(kJobDemo);
    CHECK(lc.busy && lc.runningJob == kJobDemo && lc.isCurrent(demo));
    unsigned layout = lc.begin(kJobNormal);
    CHECK(layout == demo + 1 && lc.isCurrent(layout) && !lc.isCurrent(demo));
    // the stale demo finishing must not clear the layout job's state
    CHECK(!lc.finish(demo));
    CHECK(lc.busy && lc.runningJob == kJobNormal);
    CHECK(lc.finish(layout));
    CHECK(!lc.busy && lc.runningJob == -1);

    // scan superseded by demo, demo superseded by scan: latest always wins
    unsigned scan1 = lc.begin(kJobScan);
    unsigned demo2 = lc.begin(kJobDemo);
    unsigned scan2 = lc.begin(kJobScan);
    CHECK(!lc.isCurrent(scan1) && !lc.isCurrent(demo2) && lc.isCurrent(scan2));
    CHECK(lc.finish(scan2) && !lc.busy);

    // spawn failure rolls back to the previous job and generation
    unsigned run = lc.begin(kJobDemo);
    int prevJob = lc.runningJob; bool prevBusy = lc.busy;
    unsigned attempt = lc.begin(kJobNormal);
    lc.rollback(attempt, prevJob, prevBusy);
    CHECK(lc.isCurrent(run) && lc.busy && lc.runningJob == kJobDemo);
    // rollback of a generation that is not current is a no-op
    lc.rollback(attempt, -1, false);
    CHECK(lc.isCurrent(run) && lc.runningJob == kJobDemo);
    CHECK(lc.finish(run));

    // cluster-off: normal guidance never (re)starts, explicit tests may run
    CHECK(startNormalAfter(kJobNormal, false));
    CHECK(!startNormalAfter(kJobNormal, true));
    CHECK(!startNormalAfter(kJobDemo, true));
    CHECK(!startNormalAfter(kJobScan, true));
    CHECK(jobMayRun(kJobNormal, false) && !jobMayRun(kJobNormal, true));
    CHECK(jobMayRun(kJobDemo, true) && jobMayRun(kJobScan, true));

    printf("%d/%d checks passed\n", checks - failed, checks);
    return failed ? 1 : 0;
}
