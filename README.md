# tsn-digital-twin

CNC-side digital twin of the testbed's TTTech 802.1Qbv switches. For any port at any CNC time, it
tells you which gate window is open, when it opened and closes, and which frame is on the wire,
with a 1σ uncertainty.

## How it works

- **Gate lists:** taken from the package (tick-rounded like `configure_gcl.py`), then replaced
  live by what each switch actually runs (`tsntool st rdocl`, `ConfigChangeTime`, `GateEnabled`).
  `sync` discovers every TAS port on every topology switch, including ports the package doesn't gate.
- **Clock drift:** a Kalman filter per switch tracks offset and drift vs. the CNC's `CLOCK_TAI`,
  fed by `deptp_tool` offset-from-master (~50 ns) and an SSH clock read that catches gross faults.
- **Frames:** a store-and-forward replay of the flows through the gate lists (port of
  `check_schedule.py`, identical results) predicts which frame each port sends in each window.

### How the clock model is learned

While `sync` runs, every second and for every switch it:

1. reads the switch's PTP offset from the grandmaster (`deptp_tool`, ~50 ns precise) and folds it
   into that switch's Kalman filter as a measurement of *switch clock − CNC clock*;
2. reads the switch clock over SSH (±0.7 ms) as an independent check: a reading far outside
   the filter's prediction is rejected, five in a row mean the clock really jumped and the filter
   restarts from the new value;
3. records the filtered offset in the switch's **clock history** (up to ~28 h at 1 s), saved in
   the `--state` file.

The filter's state is the current offset and drift (ppb) with their uncertainty. A query about
a past instant inside the history uses the offset learned at that time; a query about now or the
near future uses the filter, extrapolating drift at most 10 s. The twin can't know a clock at a
time it wasn't syncing, so keep `sync` running during any traffic you want to compare
(`run_experiment.py --twin` does this).

Entry `i` of cycle `k` opens at switch time `ConfigChangeTime + k*cycle + start(i)`, which is
`theta(t)` earlier on the CNC clock, where `theta` is the switch's tracked offset.

## Use

```bash
cargo build --release
PKG=../Configure-TSN/GCL_Schedules/<package>/<run>
TOPO=../Configure-TSN/network-topology/network-topology-rtas-2027.json
T="target/release/tsn-twin --pkg $PKG --state twin-state.json"

$T --topology $TOPO sync --interval 1s     # keep twin synced with the switches (read-only)
$T state [--at now+5ms] [--port sw02-p4]   # what each port is doing at an instant
$T windows --port sw01-p4 [--queue 7] [--duration 2ms]   # gate windows on the CNC timeline
$T frames --port sw01-p4                   # frames sent per cycle vs. planned windows
$T show                                    # overview: clocks, GCL source, flow latencies
$T compare --results <run_experiment results dir>        # twin vs. real frames (needs --packet-log)
$T observe --port sw01-p4 --flow 3 --at <tai sec.nsec>   # refine timing from a real frame
```

Without `--state`, the twin uses the package alone (`basetime.json` for timing, clocks assumed
synced to ±200 ns). Add `--json` for machine-readable output.

## Step by step on the testbed

Everything runs on the CNC (S2), in three terminals:

| Terminal | Runs | Stays open? |
|---|---|---|
| 1 | build, check, deploy, admit, traffic, compare | no, each command finishes |
| 2 | `sync --windows` (the twin) | yes, until Ctrl-C |
| 3 | live views: `state`, `windows`, `frames`, `show` | optional |

**In every terminal, first paste this setup block.** Variables exist only in the terminal that set
them, and `$T` uses a path relative to Configure-TSN:

```bash
cd ~/Documents/github/Configure-TSN
PKG=GCL_Schedules/rerun-dataset-11-tree-rstp-settled/prob3-heuristic-c9-off/11-heuristic-c9off-matrix
TOPO=network-topology/network-topology-rtas-2027-tree.json
T="../tsn-digital-twin/target/release/tsn-twin --pkg $PKG --state /tmp/twin.json --hop-delay-ns 1500"
```

`echo $T` should print the long `tsn-twin` line; empty means the block wasn't run in that terminal.
Always write `$T`, not `T`. `TOPO` must match how the testbed is cabled (tree as of 2026-12-01).

### Terminal 1: set up the testbed

Skip to step 5 if the package is already deployed and its flows admitted.

```bash
# 1. build the twin (once, or after code changes)
(cd ../tsn-digital-twin && cargo build --release)

# 2. check the schedule -- must end with PASS
python3 deploy-GCL/check_schedule.py --pkg $PKG

# 3. deploy the gate schedule -- every port must print LIVE
python3 deploy-GCL/configure_gcl.py --gcl-dir $PKG/gcl --topology $TOPO --apply

# 4. admit the flows -- must end with "MST region: all 8 switches share digest" and "State saved"
#    (ERR(255) on createtree and SSH banner retries are normal); then let MSTP settle
(cd Network-Configure-Manager && python3 configureManager.py --topology ../$TOPO \
   --csv ../$PKG/stream-realizable.csv --endpoints ../$PKG/endpoints.json --mstp --apply --password S2=)
sleep 60
```

5. Start the twin in Terminal 2, wait for a few rounds, then continue at step 6 below.

### Terminal 2: the twin (keep running)

```bash
$T --topology $TOPO sync --interval 1s --windows
```

Every second it prints each switch's clock (offset from the CNC, drift in ppb, ±ns, PTP state),
then the window each gated port has open right now and which frame is on the wire. It also
writes `/tmp/twin.json`, which the other terminals read. Stop with Ctrl-C.

### Terminal 3: live views (optional)

```bash
watch -n 0.5 "$T state | grep -v 'gates disabled'"   # every gated port, refreshed twice a second
$T windows --port sw08-p2 --queue 7 --duration 2ms    # upcoming windows of one port
$T frames --port sw08-p2                              # frames a port sends each cycle
$T show                                               # overview of every switch and port
```

### Terminal 1 again: traffic and comparison (Terminal 2 still running)

```bash
# 6. 30 s of traffic with per-frame logs; --twin also runs the twin's sync during the traffic and
#    saves its state (with the clock history) as twin-state.json in the results folder.
#    Prints "Results: .../results/results-<date>"
(cd Spawning-Flows && python3 run_experiment.py --pkg ../$PKG --topology ../$TOPO \
   --duration 30 --ping --packet-log --twin)

# 7. compare the twin with the real frames, using the twin state recorded during the run
R=$(ls -td $PKG/results/results-* | head -1); echo $R   # newest results folder (step 6's)
$T --state $R/twin-state.json compare --results $R -v
```

In `compare`, a well-predicted flow shows a residual of about `430±100` ns: the constant cable/PHY
delay between the last switch starting the frame and the receiver's NIC timestamp. A flow far from
that is one the twin predicts wrongly. On 2026-12-01 (tree, 1.6 M frames) 18 of 23 flows were
within ~300 ns of it. Then stop the twin with Ctrl-C in Terminal 2.

If every route fails its ping in step 6, `TOPO` doesn't match the cabling. To use another
package, change `PKG` in every terminal and redo Terminal 1 from step 2.

## Reading the output

All examples below are real output from the tree testbed on 2026-12-01, package
`rerun-dataset-11-tree-rstp-settled/prob3-heuristic-c9-off/11-heuristic-c9off-matrix`.
Times are on the CNC clock (TAI) with each switch's tracked clock offset already applied;
`±ns` is the 1σ uncertainty of every time on that line.

**Masks.** Each gate state is a byte, bit *q* = queue *q*'s gate (1 = open). On this testbed
queues 6 and 7 are time-triggered (TT), queues 0–5 best-effort (BE):

| Mask | Bits (q7…q0) | Open gates |
|---|---|---|
| `0x3f` | 0011 1111 | queues 0–5: best-effort only |
| `0x40` | 0100 0000 | queue 6 only: TT window |
| `0x80` | 1000 0000 | queue 7 only: TT window |
| `0x7f` | 0111 1111 | queues 0–6: best-effort and queue 6 |
| `0xbf` | 1011 1111 | queues 0–5 and 7 |
| `0xff` | 1111 1111 | all (shown for ports with gates disabled) |

**Activity**, what the twin says the link is doing, in the order it checks:

| Activity | Meaning |
|---|---|
| `TT frame flow F (qQ, pcp P) on wire, -a .. +b us` | flow F's frame is being transmitted now; it started *a* µs ago and ends in *b* µs |
| `TT window qQ reserved for flows [...], wire idle` | the scheduler reserved this window for these flows, but no frame is on the wire right now (not arrived yet, or already sent) |
| `best-effort window (q[0..5])` | BE gates are open; ordinary traffic may use the link. The mask may also open a TT queue (`0x7f`, `0xbf`) with no TT frame predicted now |
| `TT gates [Q] open, nothing scheduled` | only TT gates are open and no flow is reserved or predicted at this instant |
| `all gates closed` | nothing may transmit |
| `gates disabled (all queues open)` | the port has no gate schedule in force |

### `sync`: clock table, every round

```
1796146947.101015040  sw    steps  ptp ofm  offset(ns)  drift ppb      ±ns  bracket(us)   rtt(us)     rej  ports
                     round 15  sw01      8       50           3      -2.41       31       +329.5      1738       0    5/5  (4 gated)
                     round 15  sw02      1       21          18       0.01       31       +173.3      1449       0    5/5  (4 gated)
                     round 15  sw03      7       64          28       7.62       31       +171.4      1700       0    5/5  (3 gated)
                     round 15  sw04      2       30          27       5.87       31       +226.5      1543       0    5/5  (3 gated)
                     round 15  sw05      6      -29         -32       3.01       31       +136.2      1765       0    5/5  (4 gated)
                     round 15  sw06      3       50         -18       1.71       31       +193.8      1532       0    5/5  (4 gated)
                     round 15  sw07      5       95          60       5.37       31        +91.0      1687       0    5/5  (3 gated)
                     round 15  sw08      4       83          30       4.18       31       +163.1      1532       0    5/5  (3 gated)
```

| Column | Meaning |
|---|---|
| first column | CNC time of the round (TAI s), then `round N` = rounds that switch has completed |
| `steps` | PTP hops from the grandmaster; `0` = the switch isn't locked to any master |
| `ptp ofm` | the switch's latest raw PTP offset from the grandmaster, ns |
| `offset(ns)` | the twin's filtered estimate of switch clock − CNC clock. A gate opens this much *earlier* on the CNC clock than the switch's schedule says (sw07: 60 ns) |
| `drift ppb` | how fast that offset is changing, ns per second |
| `±ns` | 1σ uncertainty of the offset (31 ns here) |
| `bracket(us)` | an independent SSH read of the switch clock minus the estimate. +90…+330 µs is normal (SSH reply delay); a sudden jump of milliseconds means a clock fault |
| `rtt(us)` | round trip of that SSH read |
| `rej` | clock readings rejected as implausible; should stay 0 |
| `ports` | ports running the switch's live gate list / ports found; `(N gated)` = ports with gates enabled |

Events print between tables when something changes, e.g. on start-up:

```
  [event] sw01-p1: discovered on switch (not in package), 1 entries, gates disabled
  [event] sw08-p2: gate grid anchor 1796145469.087200000 -> 1796145469.584800000
```

`discovered ... gates enabled` on a port the package doesn't gate means that port still runs an
older schedule; `OperControlList differs from twin` means a switch runs a different list than the
package; `CLOCK STEP detected` means a switch clock jumped.

### `sync --windows`: the window open on every gated port right now

One snapshot per round; all rows share the same instant (excerpt):

```
  port      entry   mask   opened(us)   closes(us)  activity
  sw01-p2       4   0x80     -248.383     +143.617  TT gates [7] open, nothing scheduled
  sw01-p3       7   0xbf      -43.903       +6.017  best-effort window (q[0, 1, 2, 3, 4, 5])
  sw02-p3       1   0x40     -382.158       +7.282  TT gates [6] open, nothing scheduled
  sw05-p4      12   0x40     -119.068       +0.932  TT gates [6] open, nothing scheduled
  sw08-p2      14   0x3f      -71.770      +72.550  best-effort window (q[0, 1, 2, 3, 4, 5])
  sw08-p5       3   0x80     -314.970     +143.590  TT window q7 reserved for flows [46], wire idle
```

| Column | Meaning |
|---|---|
| `port` | switch and egress port (`sw08-p2` = device `sw0p2` on sw08) |
| `entry` | which line of that port's gate control list is active (0 = first) |
| `mask` | gate state of that entry (table above) |
| `opened(us)` | when this entry started, µs relative to now (negative = in the past) |
| `closes(us)` | when it ends and the next entry starts, µs from now |
| `activity` | what the link is doing (table above) |

Reading the rows: sw08-p2 has been in a best-effort-only window (`0x3f`) for 71.770 µs and switches
in 72.550 µs. sw08-p5's queue-7 window has been open 314.970 µs and is reserved for flow 46, but
no frame is on the wire. (Flow 46 is S1→S3, which was not delivered in the test run.) sw01-p2 has
a long queue-7 window that no flow uses at this moment.

### `state`: one instant, more detail

```
$ $T state            # all ports, now
t = 1796146947.111113536 TAI (CNC clock)
sw01-p1   cyc        0 phase   0.000us  entry   0 mask 0xff  opened     0.000us closes    +0.000us  ±31ns  gates disabled (all queues open)
sw01-p2   cyc  1847529 phase 713.539us  entry   9 mask 0x7f  opened   -13.379us closes   +36.541us  ±31ns  best-effort window (q[0, 1, 2, 3, 4, 5])
sw01-p4   cyc  1847496 phase 713.539us  entry  24 mask 0x40  opened   -71.939us closes   +31.421us  ±31ns  TT gates [6] open, nothing scheduled
sw02-p2   cyc  1847470 phase 713.554us  entry  24 mask 0x80  opened   -46.994us closes    +7.406us  ±31ns  TT gates [7] open, nothing scheduled
```

```
$ $T state --port sw08-p2 --at 1796146947.114897470
t = 1796146947.114897470 TAI (CNC clock)
sw08-p2   cyc  1846912 phase 497.500us  entry  17 mask 0x80  opened    -1.500us closes   +10.980us  ±31ns  TT frame flow 3 (q7, pcp 7) on wire, -1.500 .. +2.660 us
```

The same columns as above plus `cyc` (gate cycle number since the port's schedule started),
`phase` (µs into the current 800 µs cycle) and `±ns`. The second query picks an instant inside a
predicted frame: flow 3's frame started leaving sw08-p2 1.5 µs ago and finishes in 2.66 µs. Its
queue-7 window opened 1.5 µs ago and closes in 10.98 µs. `--at` takes `now`, `now+5ms`, or a TAI
time.

### `windows`: upcoming gate windows on one port

```
$ $T windows --port sw08-p2 --queue 7 --duration 1ms
sw08-p2 windows from 1796146947.114757584 TAI (CNC clock), times relative to it:
   cycle entry   mask     open(us)    close(us)    len(us)     ±ns  frames
 1846912     -   0x80      138.386      150.866     12.480      31  flow 3 q7 @138.386us, flow 20 q7 @142.546us, flow 17 q7 @146.706us
 1846912     -   0x80      163.986      198.546     34.560      31  
 1846913     -   0x80      538.386      550.866     12.480      31  flow 3 q7 @538.386us, flow 20 q7 @542.546us, flow 17 q7 @546.706us
 1846913     -   0x80      563.986      576.466     12.480      31  flow 27 q7 @563.986us, flow 49 q7 @568.146us, flow 9 q7 @570.706us
 1846913     -   0x80      600.466      676.306     75.840      31  
 1846913     -   0x80      938.386      950.866     12.480      31  flow 3 q7 @938.386us, flow 20 q7 @942.546us, flow 17 q7 @946.706us
 1846913     -   0x80      963.986      998.546     34.560      31
```

| Column | Meaning |
|---|---|
| `cycle` | gate cycle number |
| `entry` | GCL entry, or `-` when `--queue` merges consecutive entries into one window |
| `mask` | gate state (with `--queue 7`: `0x80`) |
| `open(us)` / `close(us)` | when the window opens / closes, µs from the time in the header |
| `len(us)` | window length |
| `frames` | frames predicted to start in the window, `flow F qQ @t` = flow F's frame starts *t* µs from the header time |

Here queue 7 on sw08-p2 opens every 400 µs for 12.48 µs carrying flows 3, 20 and 17, plus other
windows; some are empty (no frame predicted).

### `frames`: what a port sends each cycle

```
$ $T frames --port sw08-p2
sw08-p2: 21 frames per 800000 ns cycle
        start       wire           flow  queue  hop  vs planned window (psi)
     66.560us  + 4.160us  flow        1  q6  pcp 6    4  inside (+0.000 us)
     70.720us  + 3.360us  flow        2  q6  pcp 6    5  EARLY -12.480 us
     74.080us  + 4.160us  flow        8  q6  pcp 6    5  EARLY -34.720 us
     96.000us  + 4.160us  flow        3  q7  pcp 7    4  inside (+0.000 us)
    100.160us  + 4.160us  flow       20  q7  pcp 7    4  EARLY -21.440 us
    104.320us  + 3.360us  flow       17  q7  pcp 7    4  EARLY -66.560 us
```

`start` = phase in the cycle at which the frame starts, `wire` = transmission time, `hop` = which
hop of the flow's route this port is (1 = first switch). The last column compares with the
scheduler's planned window (`psi`): `inside (+x us)` = within it; `EARLY -x us` = the gate is
already open when the frame arrives, so it goes out x µs before the planned window start; `LATE`
= after the planned window (it waited for a later window).

### `show`: overview

```
$ $T show
cycle 800000 ns, tick 320 ns, TT queues [6, 7]

sw01 (no ip) clock offset 3 ns ±31, drift -2.41 ppb, ptp ofm 50 ns, steps 8
  sw01-p1   sw0p1    1 entries  disabled anchor unknown  TT windows q6:1 q7:1  frames/cycle 0  reservations 0
  sw01-p2   sw0p2   11 entries  live    anchor 1796145469.087200000  TT windows q6:5 q7:5  frames/cycle 12  reservations 12
  ...
flows (replay, hop delay 1500 ns, guard 2400 ns):
  flow        1: 16/16 delivered, worst 66.560 us (deadline 200.000 us)
  flow        9: 4/4 delivered, worst 53.440 us (deadline 800.000 us)
  flow       17: 8/8 delivered, worst 41.600 us (deadline 400.000 us)
```

Per switch: clock offset ± uncertainty, drift, latest PTP reading. Per port: GCL entries,
where the list came from (`package`, `live` = read from the switch, `disabled` = gates off), the
gate grid `anchor` (switch time the schedule started, `ConfigChangeTime`), how many queue-6/7
windows per cycle, predicted frames per cycle, and planned reservations. `flows` lists each
flow's replay: frames delivered in the simulated cycles and the worst launch → last-hop latency
against its deadline (`LOST`/`MISS` flagged).

### `compare`: twin vs. real frames

```
$ $T --state $R/twin-state.json compare --results $R -v
23 flows, 1612458 frames compared, 0 received but not predicted, 0 without NIC timestamp

Latency (NIC launch -> NIC RX) minus the twin's launch -> last-hop transmission start:
  mean 2766 ns, std 8514 ns, min -22723, max 54679  (mean = wire/PHY constant)
Absolute timing, RX timestamp minus the twin's predicted CNC time of last-hop transmission:
  mean 2771 ns, std 8512 ns, min -22738, max 54708
  spread of per-flow means: 7317 ns

Largest per-flow deviation from the common offset: 27386 ns
    flow last hop   frames measured min/avg/max us predicted us resid mean±std ns unpred
       1 sw08-p2    150000         66.8/67.0/70.2        66.56           399±93      0
       5 sw02-p2    149997         53.2/53.6/54.0        53.18          426±140      0
       9 sw08-p2     37496         49.7/83.6/83.8        53.44        30157±198      0
      17 sw08-p2     75000         59.1/59.3/59.5        41.60         17679±93      0
      25 sw02-p2     37500         16.8/19.3/19.5        18.88           444±97      0
      42 sw01-p2     74999         20.1/37.7/75.0        22.07      15659±26319      0
```

| Column | Meaning |
|---|---|
| `last hop` | switch port that sends the flow to its receiver |
| `frames` | frames received with a NIC timestamp |
| `measured min/avg/max us` | real latency, NIC launch → NIC receive |
| `predicted us` | the twin's launch → last-hop transmission start |
| `resid mean±std ns` | receive timestamp − the twin's predicted transmission start, per frame |
| `unpred` | received frames the twin predicted no transmission for |

A correct prediction leaves a residual of about **430 ns**: the constant cable/PHY delay between
the last switch starting the frame and the receiver timestamping it. Flows 1, 5 and 25
(`399±93`, `426±140`, `444±97`) are predicted to within ~100 ns. Flows 9 and 17 arrive 30 µs and
18 µs later than predicted (the twin puts them in the wrong window), and flow 42's ±26 µs means it
alternates between windows. The pooled numbers at the top mix all flows; read the per-flow rows.

`compare` needs the switches' clock history over the traffic run, so pass the `twin-state.json`
that `run_experiment.py --twin` saves (or any `--state` file `sync` wrote during the run). It
prints `WARNING: <switch>: clock history covers ...` when the history doesn't cover the run.
A second run (results-2026-12-01_2) gave the same per-flow residuals to within ~30 ns.

## Limits

- The CNC's own offset from the grandmaster is assumed 0; set `--cnc-ptp-offset-ns` if known.
- Precision below ~50 ns needs hardware timestamps of real frames, fed in with `observe`.
- Only scheduled TT frames are predicted; best-effort windows are reported as windows.
