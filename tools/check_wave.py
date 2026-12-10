#!/usr/bin/env python3
"""Independent waveform check for sim/tb_stereo_delivery.vcd.

The testbench already checks the design from inside; this script reads the
dumped VCD and re-checks the same contract from the signal trace alone, so a
testbench bookkeeping mistake cannot hide a waveform that disagrees.

Checks, at every rising clock edge where out_valid & out_ready & !throttle:
  * out_l_id == out_r_id;
  * delivered ids strictly increase; the gaps sum equals dropped_count's final
    value (whole frames only);
  * idle no-backpressure run (ids 1..9): one handshake per cycle, no bubble;
  * frame 3 is TAG_ZERO, frame 4 is TAG_SILENCE;
  * frame 11 is present and carries the id-11 payload on both sides;
  * at every throttle release with occupancy != 0, a handshake occurs within
    the next four rising edges.

Usage:  python3 -I tools/check_wave.py sim/tb_stereo_delivery.vcd
"""
import re
import sys

TAG_ZERO, TAG_SILENCE = 1, 2


def _tscale_to_ps(unit, mag):
    base = {"s": 10**12, "ms": 10**9, "us": 10**6, "ns": 10**3,
            "ps": 1, "fs": 10**-3}[unit]
    return int(base) * mag


def parse_vcd(path):
    ids = {}
    changes = []          # (time_ps, {id: int})
    cur = {}
    t = 0
    scale_ps = 1
    with open(path) as f:
        raw = f.read()
    m = re.search(r"\$timescale\s+(\d+)\s*(fs|ps|ns|us|ms|s)", raw)
    if m:
        scale_ps = _tscale_to_ps(m.group(2), int(m.group(1)))
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("$var"):
                parts = line.split()
                # $var wire 16 <id> <name> [msb:lsb] $end
                width = int(parts[2])
                vid = parts[3]
                name = parts[4]
                ids[vid] = (name, width)
            elif line.startswith("$end") or line.startswith("$dump"):
                continue
            elif line.startswith("#"):
                t = int(line[1:]) * scale_ps
            elif line[0] in "01xz":
                # scalar change: 0<id>
                changes.append((t, {line[1:]: 1 if line[0] == "1" else 0}))
                cur[line[1:]] = 1 if line[0] == "1" else 0
            elif line[0] in "bB":
                bits, vid = line[1:].split()
                val = 0
                for c in bits:
                    val = (val << 1) | (1 if c == "1" else 0)
                changes.append((t, {vid: val}))
                cur[vid] = val
    return ids, changes


def build_trace(ids_by_name, changes):
    """Return list of (time, snapshot) where snapshot is pre-change at time."""
    name_of = {vid: name for vid, (name, _) in ids_by_name.items()}
    state = {name: 0 for name, _ in ids_by_name.values()}
    out = []
    for t, delta in changes:
        out.append((t, dict(state)))      # state just before changes at t
        for vid, val in delta.items():
            nm = name_of.get(vid)
            if nm:
                state[nm] = val
    out.append((10 ** 18, dict(state)))
    return out


def main(path):
    ids, changes = parse_vcd(path)
    trace = build_trace(ids, changes)

    # Rising edges of the 10 ns clock that starts low: t = 5000, 15000, ...
    samples = []
    for t, snap in trace:
        if t >= 5000 and (t - 5000) % 10000 == 0:
            samples.append((t, snap))
    # de-duplicate (VCD may have several changes at the same time)
    # Keep the first snapshot at each time: it is the state just before that
    # edge's register updates, which is what the DUT sampled.
    uniq = {}
    for t, snap in samples:
        if t not in uniq:
            uniq[t] = snap
    edges = [uniq[t] for t in sorted(uniq)]

    errs = 0
    last_id = -1
    gap = 0
    n_ok = 0
    idle_ok = True
    tag3 = tag4 = False
    f11 = False
    dlv_cycle = {}
    thr_prev = 0
    rec_armed = False
    rec_wait = 0
    rec_fail = 0
    rec_events = 0
    cyc = 0

    for snap in edges:
        rst = snap.get("rst_n", 0)
        thr = snap.get("throttle", 0)
        if not rst:
            thr_prev = thr
            continue
        cyc += 1
        if thr_prev and not thr and snap.get("occupancy", 0) != 0:
            rec_events += 1
            rec_armed = True
            rec_wait = 0
            if snap.get("out_valid", 0) and snap.get("out_ready", 0):
                rec_armed = False
        elif rec_armed:
            if snap.get("out_valid", 0) and snap.get("out_ready", 0) and not thr:
                rec_armed = False
            else:
                rec_wait += 1
                if rec_wait > 4:
                    rec_fail += 1
                    rec_armed = False
        thr_prev = thr

        if not (snap.get("out_valid", 0) and snap.get("out_ready", 0) and not thr):
            continue
        lid = snap.get("out_l_id", 0)
        rid = snap.get("out_r_id", 0)
        if lid != rid:
            print("FAIL: waveform id mismatch l=%d r=%d" % (lid, rid))
            errs += 1
            continue
        if lid <= last_id:
            print("FAIL: waveform id %d not increasing" % lid)
            errs += 1
            continue
        if lid >= 1 and last_id >= 1:
            gap += lid - last_id - 1
        last_id = lid
        dlv_cycle[lid] = cyc
        n_ok += 1
        if lid == 3 and snap.get("out_tag", 0) == TAG_ZERO:
            tag3 = True
        if lid == 4 and snap.get("out_tag", 0) == TAG_SILENCE:
            tag4 = True
        if lid == 11:
            # payloads generated by tools/gen_stimulus.py
            f11 = (snap.get("out_l_data", 0) == 34 and
                   snap.get("out_r_data", 0) == 65474)

    for i in range(2, 10):
        if dlv_cycle.get(i, -99) != dlv_cycle.get(i - 1, -100) + 1:
            idle_ok = False

    final = edges[-1] if edges else {}
    dropped = final.get("dropped_count", 0)

    def check(cond, msg):
        nonlocal errs
        if cond:
            print("PASS: " + msg)
        else:
            errs += 1
            print("FAIL: " + msg)

    print("--------------------------------------------------")
    print("waveform: %d coherent handshakes, last id %d, dropped=%d, gap=%d"
          % (n_ok, last_id, dropped, gap))
    check(n_ok > 0, "waveform shows delivered frames")
    check(gap == dropped, "waveform id gaps equal dropped_count")
    check(idle_ok, "waveform: one frame per cycle in the no-backpressure run")
    check(tag3, "waveform: sample 3 tagged as zero")
    check(tag4, "waveform: sample 4 tagged as silence")
    check(f11, "waveform: sample 11 pair carries its own payloads")
    check(rec_events >= 1 and rec_fail == 0,
          "waveform: recovery within four cycles of throttle release")

    # A frame that stays visible because of a throttle pulse must keep the
    # same id/tag/payload on the cycles on either side of the pulse.
    held = 0
    held_bad = 0
    prev = None
    for snap in edges[1:]:
        if not snap.get("rst_n", 0):
            prev = snap
            continue
        if prev is not None and prev.get("out_valid", 0):
            took = prev.get("out_ready", 0) and not prev.get("throttle", 0)
            if not took and snap.get("out_valid", 0):
                held += 1
                for f in ("out_l_id", "out_r_id", "out_l_data", "out_r_data",
                          "out_tag"):
                    if snap.get(f) != prev.get(f):
                        held_bad += 1
                        print("FAIL: %s changed while frame was held" % f)
                        break
        prev = snap
    check(held > 0 and held_bad == 0,
          "waveform: held frame keeps id/payload/tag across a throttle pulse")
    print("RESULT: " + ("PASS" if errs == 0 else "FAIL (%d errors)" % errs))
    return 1 if errs else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1
                  else "sim/tb_stereo_delivery.vcd"))
