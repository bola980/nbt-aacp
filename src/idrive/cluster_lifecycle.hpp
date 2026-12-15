// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// cluster_lifecycle.hpp - the one serialized state machine for nbt_cluster restarts in the plugin.
//
// Layout changes, the 30 s HUD demo and the HUD ID scan each used to spawn their own shell script that
// slayed nbt_cluster and restarted it, with nothing stopping two scripts from interleaving: a demo
// script could resurrect the old layout after a layout change, and a scan script restarted guidance
// even with cluster-off set. Now every request goes through this machine: begin() mints a generation,
// the plugin writes it to /fs/ram3/nbt-cluster.gen before spawning, and the shell script checks the
// file at every checkpoint (before slaying, before starting its job, before the final restart). Only
// the latest generation may start anything; a superseded script exits without touching the cluster.
// Latest request wins, which is what the driver pressing buttons in sequence means.
//
// Pure logic, host-tested in test_cluster_lifecycle_host.cpp. The plugin owns the file and the spawn;
// this header owns the decisions.
#pragma once

namespace clife {

enum Job { kJobNormal = 0, kJobDemo = 1, kJobScan = 2 };

struct Lifecycle {
    unsigned generation;
    int runningJob;   // Job, or -1 when idle
    bool busy;
    Lifecycle() : generation(0), runningJob(-1), busy(false) {}

    // Start a job, superseding whatever script is still running. Returns the generation the shell
    // script must carry and check.
    unsigned begin(int job) {
        ++generation;
        runningJob = job;
        busy = true;
        return generation;
    }
    bool isCurrent(unsigned gen) const { return gen == generation; }

    // A job's poll saw its done file (or timed out). A stale generation finishing must not clear the
    // state of the job that superseded it.
    bool finish(unsigned gen) {
        if (gen != generation) return false;
        busy = false;
        runningJob = -1;
        return true;
    }

    // The spawn itself failed: nothing was slayed or started, so the previous state is still the
    // truth. Restore it, including the generation, so the still-running script stays current.
    void rollback(unsigned gen, int prevJob, bool prevBusy) {
        if (gen != generation) return;
        --generation;
        runningJob = prevJob;
        busy = prevBusy;
    }
};

// cluster-off suppresses the normal guidance process, at boot and after every job. The demo and the
// scan are explicit driver-requested tests and may run with cluster-off set; what they must not do is
// leave normal guidance running behind them.
inline bool startNormalAfter(int /*job*/, bool clusterOff) { return !clusterOff; }
inline bool jobMayRun(int job, bool clusterOff) { return job != kJobNormal || !clusterOff; }

}  // namespace clife
