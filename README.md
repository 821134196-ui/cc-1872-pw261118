# Pointwise stereo delivery block

Synthesizable RTL for pairing two independent mono sample streams into stereo
frames, buffering them under a hard 128-frame bound, and dropping whole frames
when downstream is too slow. The block never back-pressures the sample
sources.

## Layout

```
rtl/stereo_pair_align.v   per-channel elastic stage, pairs by sample number
rtl/frame_store.v         frame FIFO, whole-frame drop, per-class counters
rtl/stereo_delivery.v     top level: align -> store -> frame handshake
tb/tb_stereo_delivery.v   self-checking bench (integer script, no media files)
tools/gen_stimulus.py     generates the script (sim/stimulus.vh)
tools/check_wave.py       independent checks on the dumped VCD
synth/synth.ys            generic Yosys synthesis + structural check
scripts/run_sim.bat       Windows: generate, simulate, check, optional synth
scripts/run_sim.sh        same flow for Linux/WSL2
```

## Interface

Mono inputs `l_*` / `r_*` (`valid`, `id`, `data`, `silence`) have no ready: a
sample is accepted every cycle it is valid. The output is a frame handshake
`out_valid` / `out_ready` carrying both ids, both payloads, both silence flags
and `out_tag`.

`out_tag` distinguishes the three cases asked for:

| tag | value | meaning |
| --- | --- | --- |
| `TAG_NORMAL` | 0 | ordinary non-zero frame |
| `TAG_ZERO` | 1 | both payloads zero, neither channel flagged silent |
| `TAG_SILENCE` | 2 | at least one channel explicitly flagged silent |

Counters: `aligned_count` (matched pairs), `accepted_count` (frames entering
the store), `dropped_count` (whole frames dropped because the store was full)
with `dropped_{normal,zero,silence}_count`, `delivered_count` with
`delivered_{normal,zero,silence}_count`, and `occupancy`.

`throttle` is a downstream "cannot take a frame now" command. It does not
change any data path: a frame leaves only on `out_valid && out_ready &&
!throttle`, so a throttle arriving in the same cycle as a dequeue retains the
same left sample, right sample and tag for the next handshake. `out_valid` is
driven from the store occupancy, so release of the throttle with frames
buffered is served on the release cycle itself, far inside the four-cycle
bound.

## Behaviour details

* **Pairing.** Each side has a 2-entry elastic stage. A frame is emitted only
  when both effective heads carry the same sample number. A head that is older
  than the other side's head is discarded as an orphan, and overflow of a
  side's stage discards its oldest sample - so a side arriving one interval
  late is buffered, not glued to the old sample of the other side. Both cases
  are counted in `stat_orphan_l` / `stat_orphan_r`.
* **Throughput.** With both sides available each cycle and downstream
  accepting, one full frame is delivered per cycle (one sample per cycle per
  side). Bubbles are not inserted in that path.
* **Storage bound.** The aligner holds `ALIGN_DEPTH` frames (2 by default,
  i.e. two samples per side), the aligner output register holds one frame, and
  `STORE_FRAMES = 128 - ALIGN_DEPTH - 1` = 125 frames sit in the store, for
  128 frames total. A frame is written when a slot is free or when the same
  cycle frees one; otherwise it is dropped whole.
* **No upstream stall.** Throttling downstream never gates `l_valid` /
  `r_valid`; the aligner keeps consuming samples and the store absorbs or
  drops. The bench asserts this.

## Running

Linux/WSL2 dev box, tools already present (Icarus Verilog 11, Yosys 0.23,
Python 3.11):

```
./scripts/run_sim.sh          # generate, simulate, check waveform
./scripts/run_sim.sh synth    # also run generic synthesis
```

Windows (cmd.exe, iverilog + vvp + python + optional yosys on `PATH`):

```
scripts\run_sim.bat
scripts\run_sim.bat synth
```

The scripts only use what is installed. No Docker, no WSL nesting, nothing is
installed by them.

## What is verified

Testbench (`RESULT: PASS`, all checks):

* every generated sample was paired; `delivered + dropped == aligned && ==
  generated pairs`; delivered id gaps sum to `dropped_count`, so no half frame
  ever leaves;
* exact per-sample payload match for both channels, jittered right-lead and
  left-lead phases included; frame 11 (late side) is complete with its own
  payloads;
* tags: frame 3 is `TAG_ZERO`, frame 4 is `TAG_SILENCE`, per-class delivery
  and drop counters match the trace;
* one frame per cycle in the no-backpressure run; samples keep being paired
  while throttled; recovery within four cycles of every throttle release;
* the throttled burst (ids 52..251) contains both delivered intact frames and
  whole-frame gaps, so drops are exercised on numbered samples, not only on
  the counter;
* a throttle coinciding with a frame that was about to dequeue masks the
  handshake and the identical frame is delivered afterwards (3 such commands
  exercised).

Waveform (`tools/check_wave.py`, independent of the bench): 213 handshakes,
id gaps == 79 dropped, per-cycle throughput, tags 3/4, frame 11, held-frame
stability across a throttle pulse, recovery.

Synthesis: `yosys -s synth/synth.ys` completes with `check` clean
(`build/synth.log`). This is a generic gate-level structural check only.

## Unverified / limitations

* The generic Yosys run gives a gate-level structural check; no vendor FPGA
  tool (Vivado/Quartus) is installed here, so timing closure, actual block-RAM
  mapping and board-level behaviour are **not verified**. The store is
  modelled as registers with `ram_style = "distributed"` and a show-ahead
  read; if a target prefers block RAM it needs an output register and that
  costs one cycle of recovery latency (still inside the four-cycle bound).
* The 128-frame bound counts frames of storage; the 2-entry per-channel
  aligner plus its output register are included in that budget. If the
  parameter defaults are changed, `STORE_FRAMES` follows automatically.
* Simulation only (Icarus); no formal proof and no CDC/metastability analysis
  is included.
