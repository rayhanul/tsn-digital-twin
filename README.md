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
# 6. 30 s of traffic with per-frame logs; prints "Results: .../results/results-<date>"
(cd Spawning-Flows && python3 run_experiment.py --pkg ../$PKG --topology ../$TOPO \
   --duration 30 --ping --packet-log)

# 7. compare the twin with the real frames (use the folder printed in step 6)
$T compare --results $PKG/results/results-<date> -v
```

In `compare`, a well-predicted flow shows a residual of about `430±100` ns: the constant cable/PHY
delay between the last switch starting the frame and the receiver's NIC timestamp. A flow far from
that is one the twin predicts wrongly. On 2026-12-01 (tree, 1.6 M frames) 18 of 23 flows were
within ~300 ns of it. Then stop the twin with Ctrl-C in Terminal 2.

If every route fails its ping in step 6, `TOPO` doesn't match the cabling. To use another
package, change `PKG` in every terminal and redo Terminal 1 from step 2.

## Reading the output

### Clock table (`sync`, every round)

```
<time>  sw    steps  ptp ofm  offset(ns)  drift ppb   ±ns  bracket(us)  rtt(us)  rej  ports
        sw01      8      -29         -33      -0.98    28       +247.4     1324    0    5/5  (4 gated)
```

| Column | Meaning |
|---|---|
| `<time>` | CNC time of the round, TAI seconds |
| `round N` | rounds that switch has completed |
| `steps` | PTP hops from the grandmaster; `0` means the switch isn't locked to any master |
| `ptp ofm` | the switch's latest PTP offset from the grandmaster, ns (raw reading) |
| `offset(ns)` | the twin's estimate of switch clock minus CNC clock, ns (filtered). A gate opens this much *earlier* on the CNC clock than the switch's schedule says |
| `drift ppb` | how fast that offset is changing, ns per second |
| `±ns` | 1σ uncertainty of the offset; every time the twin reports carries this uncertainty |
| `bracket(us)` | the SSH clock read minus the estimate, µs. About +150…+260 µs is normal (SSH reply delay); a sudden jump of milliseconds means a clock fault |
| `rtt(us)` | round trip of that SSH read |
| `rej` | clock readings rejected as implausible; it should stay 0 |
| `ports` | ports running the switch's live gate list / ports found; `(N gated)` = ports with gates enabled |

Events print in between, e.g. `gates DISABLED`, `OperControlList differs from twin, reloaded`,
`CLOCK STEP detected`.

### Window table (`sync --windows`, and `state`)

A snapshot of every gated port at one instant (all rows share the same "now"):

```
  port      entry   mask   opened(us)   closes(us)  activity
  sw01-p2       1   0x7f      -14.228      +23.212  best-effort window (q[0, 1, 2, 3, 4, 5])
  sw01-p4       1   0x40      -10.068       +2.412  TT window q6 reserved for flows [2], wire idle
  sw02-p3       1   0x40      -14.879     +374.561  TT gates [6] open, nothing scheduled
  sw05-p5       1   0x7f      -14.214      +23.226  TT frame flow 15 (q6, pcp 6) on wire, -2.034 .. +0.526 us
```

| Column | Meaning |
|---|---|
| `port` | switch and egress port (`sw05-p5` = device `sw0p5` on sw05) |
| `entry` | which line of the port's gate control list is active (0 = first line) |
| `mask` | gate state of that entry: bit *q* set = queue *q*'s gate open (below) |
| `opened(us)` | when this entry started, µs relative to now (negative = in the past) |
| `closes(us)` | when it ends and the next entry starts, µs from now |
| `activity` | what the link is doing (below) |

`opened` + `closes` is the entry's length: sw01-p4's q6 window opened 10.068 µs ago and closes in
2.412 µs, so it is 12.48 µs long. All times are on the CNC clock, with the switch's drift already
applied.

**Masks** (8 traffic classes, bit 0 = queue 0 ... bit 7 = queue 7; on this testbed queues 6 and 7
are time-triggered (TT), queues 0–5 best-effort (BE)):

| Mask | Bits | Open gates |
|---|---|---|
| `0x3f` | 0011 1111 | queues 0–5: best-effort only |
| `0x40` | 0100 0000 | queue 6 only: TT window |
| `0x80` | 1000 0000 | queue 7 only: TT window |
| `0x7f` | 0111 1111 | queues 0–6: best-effort and queue 6 together |
| `0xbf` | 1011 1111 | queues 0–5 and 7 |
| `0xff` | 1111 1111 | everything (as on ports with gates disabled) |

**Activity**, in the order the twin checks it:

| Activity | Meaning |
|---|---|
| `TT frame flow F (qQ, pcp P) on wire, -a .. +b us` | the twin predicts flow F's frame is being transmitted right now; it started *a* µs ago and ends in *b* µs. sw05-p5: flow 15 started 2.034 µs ago, ends in 0.526 µs |
| `TT window qQ reserved for flows [...], wire idle` | the scheduler reserved this window for these flows, but their frame isn't on the wire at this instant (not arrived yet, or already sent) |
| `best-effort window (q[0..5])` | best-effort gates are open; ordinary traffic may be using the link. The mask may also open a TT queue (`0x7f`), but no TT frame is predicted now |
| `TT gates [Q] open, nothing scheduled` | only TT gates are open and no flow is reserved or predicted at this instant (e.g. sw02-p3's long q6 window: no flow uses it now) |
| `all gates closed` | nothing may transmit |
| `gates disabled (all queues open)` | the port has no gate schedule in force (hidden by `grep -v` in the `watch` command) |

### `compare`

```
Absolute timing, RX timestamp minus the twin's predicted CNC time of last-hop transmission:
  mean -3171 ns, std 14781 ns, ...
    flow last hop   frames measured min/avg/max us predicted us resid mean±std ns unpred
       1 sw08-p2    150000         66.8/67.0/70.2        66.56           429±94      0
```

| Column | Meaning |
|---|---|
| `last hop` | the switch port that sends the flow to its receiver |
| `frames` | frames received with a NIC timestamp |
| `measured min/avg/max us` | real latency, NIC launch to NIC receive |
| `predicted us` | the twin's launch to last-hop transmission start |
| `resid mean±std ns` | receive timestamp minus the twin's predicted transmission start, per frame |
| `unpred` | received frames the twin predicted no transmission for |

A correct prediction leaves a residual of about **430 ns**: the fixed cable/PHY delay between the
switch starting the frame and the receiver timestamping it. `429±94` means flow 1 is predicted to
within ~100 ns. Far from 430 = the twin places that flow in the wrong time or window; a large
`±` = the flow alternates between windows. The pooled mean/std at the top mix all flows, so read
the per-flow rows.

## Limits

- The CNC's own offset from the grandmaster is assumed 0; set `--cnc-ptp-offset-ns` if known.
- Precision below ~50 ns needs hardware timestamps of real frames, fed in with `observe`.
- Only scheduled TT frames are predicted; best-effort windows are reported as windows.
