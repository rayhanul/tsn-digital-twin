# tsn-digital-twin

A digital twin of the testbed's TSN switches, run on the CNC.

For every switch port, at any moment, it tells **which gate window is open, when it opened,
when it closes, and which frame is on the wire**. It keeps each switch's clock drift up to date
from the live switches, so these times are accurate to about ±30 ns.

## Run it

All commands run on the CNC (S2).

### 1. Setup (paste into every new terminal)

**Just monitoring** (gate windows, clocks, drift): no schedule needed. The twin reads every
port's gate list straight from the switches.

```bash
cd ~/Documents/github/Configure-TSN
TOPO=network-topology/network-topology-rtas-2027-tree.json
T="../tsn-digital-twin/target/release/tsn-twin --state /tmp/twin.json"
```

**Also predicting frames** (which flow's frame is in which window, `frames`, `compare`): add the
schedule package. The switches don't know the flows, so they come from its `schedule.json`.

```bash
cd ~/Documents/github/Configure-TSN
PKG=GCL_Schedules/rerun-dataset-11-tree-rstp-settled/prob3-heuristic-c9-off/11-heuristic-c9off-matrix
TOPO=network-topology/network-topology-rtas-2027-tree.json
T="../tsn-digital-twin/target/release/tsn-twin --pkg $PKG --state $PKG/twin-state.json --hop-delay-ns 1500"
```

The paths are examples. `TOPO` is the topology file that matches the cabling; the twin uses it
to find the switches. `PKG` is the schedule package. With a new schedule or cabling, change only
these two lines. Always type
`$T`, not `T`.

### 2. Build (once)

```bash
(cd ../tsn-digital-twin && cargo build --release)
```

### 3. Put the schedule on the switches (skip if it's already there)

```bash
python3 deploy-GCL/check_schedule.py --pkg $PKG                                   # must say PASS
python3 deploy-GCL/configure_gcl.py --gcl-dir $PKG/gcl --topology $TOPO --apply    # all ports LIVE
(cd Network-Configure-Manager && python3 configureManager.py --topology ../$TOPO \
   --csv ../$PKG/stream-realizable.csv --endpoints ../$PKG/endpoints.json --mstp --apply --password S2=)
sleep 60                                                                           # let MSTP settle
```

### 4. Watch the switches live

**Terminal A** (keep it running):

```bash
$T --topology $TOPO sync --interval 1s --windows
```

**Terminal B** (any time, while A runs):

```bash
watch -n 0.5 "$T state | grep -v 'gates disabled'"   # every port, live
$T windows --port sw08-p2 --queue 7 --duration 2ms    # next windows of one port
```

### 5. Run traffic and check the twin

Stop terminal A first (Ctrl-C). `--twin` runs the twin itself during the traffic.

```bash
(cd Spawning-Flows && python3 run_experiment.py --pkg ../$PKG --topology ../$TOPO \
   --duration 30 --packet-log --twin)
R=$(ls -td $PKG/results/results-* | head -1)          # the folder it just wrote
$T --state $R/twin-state.json compare --results $R -v
```

## Monitoring

Use two terminals, both with the setup block from step 1.

| Terminal | Command | Shows |
|---|---|---|
| A (keep running) | `$T --topology $TOPO sync --interval 1s --windows` | every second: each switch's clock, then the window open on every port |
| B (any time) | `watch -n 0.5 "$T state \| grep -v 'gates disabled'"` | every port's window and frame, refreshed twice a second |
| B (any time) | `$T windows --port sw08-p2 --queue 7 --duration 2ms` | the next windows of one port |

Terminal A keeps the twin up to date and saves it to the `--state` file; every command in
terminal B reads that file. Without A running, B's answers are only as fresh as the last sync.

## Commands

Every command below starts with `$T` (from the setup block). Add `--json` to any of them for
machine-readable output. All times are on the CNC clock, with each switch's clock drift already
applied. The examples are real output from the testbed.

**Masks**, used in several outputs: one bit per queue, 1 = gate open. Queues 6 and 7 are
time-triggered (TT), 0–5 best-effort.

| mask | open |
|---|---|
| `0x3f` | best-effort only (q0–5) |
| `0x40` | q6 only (TT) |
| `0x80` | q7 only (TT) |
| `0x7f` | best-effort + q6 |
| `0xbf` | best-effort + q7 |
| `0xff` | everything (port has no schedule) |

---

### `sync`: keep the twin up to date (monitor clocks)

```bash
$T --topology $TOPO sync --interval 1s              # clocks only
$T --topology $TOPO sync --interval 1s --windows    # clocks + open window on every port
```

Runs until Ctrl-C. Every second it reads every switch's clock and gate schedule and prints:

```
sw    steps  ptp ofm  offset(ns)  drift ppb   ±ns  bracket(us)  rtt(us)  rej  ports
sw07      5       95          60       5.37    31        +91.0     1687    0    5/5  (3 gated)
sw08      4       83          30       4.18    31       +163.1     1532    0    5/5  (3 gated)
```

| Column | Meaning |
|---|---|
| `offset(ns)` | how far the switch clock is ahead of the CNC; its gates open this much earlier on the CNC clock |
| `drift ppb` | how fast that offset changes (ns per second) |
| `±ns` | how sure the twin is about the offset |
| `rej` | clock readings thrown out as wrong; should stay 0 |
| `ports` | ports read from the switch / ports found; `(N gated)` = ports with a schedule running |
| `steps`, `ptp ofm` | raw PTP reading: hops to the grandmaster, offset from it |
| `bracket`, `rtt` | a rough second clock check over SSH; a jump of milliseconds means a clock fault |

When something changes it prints an event, for example:

```
[event] sw01-p1: discovered on switch (not in package), 1 entries, gates disabled
```

Other events: `OperControlList differs` (the switch runs a different schedule than the package),
`gates DISABLED` / `ENABLED`, `CLOCK STEP detected` (a switch clock jumped).

With `--windows`, the window table from `state` (below) follows every clock table.

---

### `state`: what every port is doing at one moment

```bash
$T state                          # all ports, now
$T state --port sw08-p2           # one port
$T state --at now+5ms             # 5 ms from now (or a TAI time like 1796146947.114897470)
```

```
$ $T state
t = 1796146947.111113536 TAI (CNC clock)
sw01-p2   cyc  1847529 phase 713.539us  entry   9 mask 0x7f  opened   -13.379us closes   +36.541us  ±31ns  best-effort window (q[0, 1, 2, 3, 4, 5])
sw01-p4   cyc  1847496 phase 713.539us  entry  24 mask 0x40  opened   -71.939us closes   +31.421us  ±31ns  TT gates [6] open, nothing scheduled
sw02-p2   cyc  1847470 phase 713.554us  entry  24 mask 0x80  opened   -46.994us closes    +7.406us  ±31ns  TT gates [7] open, nothing scheduled
...

$ $T state --port sw08-p2 --at 1796146947.114897470
t = 1796146947.114897470 TAI (CNC clock)
sw08-p2   cyc  1846912 phase 497.500us  entry  17 mask 0x80  opened    -1.500us closes   +10.980us  ±31ns  TT frame flow 3 (q7, pcp 7) on wire, -1.500 .. +2.660 us
```

| Column | Meaning |
|---|---|
| `cyc` | gate cycle number since the schedule started |
| `phase` | how far into the current cycle (here 800 µs long) |
| `entry` | which line of the port's gate list is active |
| `mask` | which gates are open (table above) |
| `opened` / `closes` | µs since this window opened (negative) / until it closes |
| `±ns` | uncertainty of these times |
| last column | what the link is doing (below) |

What the link is doing:

| Shown | Meaning |
|---|---|
| `TT frame flow F (qQ, pcp P) on wire, -a .. +b us` | flow F's frame is being sent now; started *a* µs ago, ends in *b* µs |
| `TT window qQ reserved for flows [...], wire idle` | a window for those flows is open, but nothing is on the wire this instant |
| `best-effort window` | normal traffic may use the link |
| `TT gates [Q] open, nothing scheduled` | a TT window is open but no flow uses it now |
| `all gates closed` | nothing may send |
| `gates disabled (all queues open)` | the port has no schedule |

For example, `sw02-p2` is in a queue-7-only window that opened 46.994 µs ago and closes in
7.406 µs, with no frame on the wire. The second query asks about one exact moment: sw08-p2's
queue-7 window opened 1.5 µs before it, and flow 3's frame is on the wire, finishing 2.66 µs later.

---

### `windows`: when a port's gates will open

```bash
$T windows --port sw08-p2                            # every gate change in the next cycle
$T windows --port sw08-p2 --queue 7 --duration 2ms   # only queue 7's windows, next 2 ms
```

```
sw08-p2 windows from 1796146947.114757584 TAI (CNC clock), times relative to it:
   cycle entry   mask     open(us)    close(us)    len(us)     ±ns  frames
 1846912     -   0x80      138.386      150.866     12.480      31  flow 3 q7 @138.386us, flow 20 q7 @142.546us, flow 17 q7 @146.706us
 1846912     -   0x80      163.986      198.546     34.560      31
```

| Column | Meaning |
|---|---|
| `open(us)` / `close(us)` | when the window opens / closes, µs after the time in the header |
| `len(us)` | how long it stays open |
| `entry` | gate-list line (`-` when `--queue` joins several lines into one window) |
| `frames` | frames that will start in this window: `flow 3 q7 @138.386us` = flow 3 starts at 138.386 µs |

An empty `frames` column means the window opens but no scheduled frame uses it.

---

### `frames`: what a port sends every cycle

```bash
$T frames --port sw08-p2
```

```
sw08-p2: 21 frames per 800000 ns cycle
        start       wire           flow  queue  hop  vs planned window (psi)
     66.560us  + 4.160us  flow        1  q6  pcp 6    4  inside (+0.000 us)
     70.720us  + 3.360us  flow        2  q6  pcp 6    5  EARLY -12.480 us
```

| Column | Meaning |
|---|---|
| `start` | when in the cycle the frame starts going out |
| `wire` | how long it takes to send |
| `hop` | which switch along the flow's route this port is (1 = first) |
| last column | compared with the scheduler's plan: `inside` = in the planned window, `EARLY` = the gate was already open so it left before the planned time, `LATE` = it had to wait for a later window |

---

### `show`: summary of everything

```bash
$T show
```

```
sw01 (no ip) clock offset 3 ns ±31, drift -2.41 ppb, ptp ofm 50 ns, steps 8
  sw01-p1   sw0p1    1 entries  disabled anchor unknown  TT windows q6:1 q7:1  frames/cycle 0  reservations 0
  sw01-p2   sw0p2   11 entries  live    anchor 1796145469.087200000  TT windows q6:5 q7:5  frames/cycle 12  reservations 12
...
flows (replay, hop delay 1500 ns, guard 2400 ns):
  flow        1: 16/16 delivered, worst 66.560 us (deadline 200.000 us)
```

- **Per switch**: clock offset, drift and latest PTP reading.
- **Per port**: number of gate-list lines; where the list came from (`live` = read from the
  switch, `package` = from the files, `disabled` = no schedule); `anchor` = when the schedule
  started on the switch; windows per cycle for queues 6 and 7; frames sent per cycle.
- **Per flow**: the simulation's result: frames delivered and worst latency vs. the deadline
  (`MISS` or `LOST` is flagged).

---

### `compare`: check the twin against real traffic

```bash
(cd Spawning-Flows && python3 run_experiment.py --pkg ../$PKG --topology ../$TOPO \
   --duration 30 --packet-log --twin)
R=$(ls -td $PKG/results/results-* | head -1)
$T --state $R/twin-state.json compare --results $R -v
```

```
23 flows, 1612469 frames compared, 0 received but not predicted, 0 without NIC timestamp
...
flow last hop  frames  measured min/avg/max us  predicted us  resid mean±std ns  unpred
   1 sw08-p2   150000          66.8/67.0/70.3         66.56            424±94       0
   9 sw08-p2    37497          83.5/83.6/83.8         53.44          30182±93       0
```

| Column | Meaning |
|---|---|
| `last hop` | the switch port that delivers the flow to its receiver |
| `frames` | frames received |
| `measured` | real latency (sent → received) |
| `predicted` | the twin's latency to the last switch |
| `resid` | when each frame really arrived minus when the twin said it would leave the last switch |
| `unpred` | frames the twin didn't expect |

How to judge it: a correctly predicted flow has a `resid` equal to the cable and NIC delay (a
few hundred ns, about 430 ns on this testbed) with a small spread; the spread is the twin's timing
error. A `resid` tens of µs away from that means the twin has the flow in the wrong window. In the
output above, flow 1 (`424±94`) is right to ~100 ns, and flow 9 (`30182`) arrives 30 µs later
than predicted.

---

### `reconfig`: watch a schedule change (runtime reconfiguration)

Keep `sync` running (terminal A) while a schedule changes, e.g. with `configure_gcl.py`. Then:

```bash
$T reconfig              # staged schedules + the last 5 switchover waves
$T reconfig --last 1     # only the most recent change
```

```
Staged schedules: none (every port runs the schedule loaded on it)

Switchovers (2 wave(s), showing the last 2):

wave 2: 17 port(s) switched, first 1796152114.148000022 last 1796152114.744800034 (CNC): mixed old/new schedule for 596.800 ms
  +     0.000 ms  sw01-p2    11 entries, cycle 800000 ns
  +    68.000 ms  sw01-p4    27 entries, cycle 800000 ns
  +    98.400 ms  sw02-p2    27 entries, cycle 800000 ns
  ...
```

A schedule change happens in two steps on the switch, and the twin sees both:

1. **Staged**: the new gate list is loaded (`tsntool st wrcl`) but the old one still runs. The twin
   shows the port as `STAGED` within a second. A switch that holds the change for a future base
   time also gets the exact CNC switch time; these switches don't (below), so it says
   `switches when it is activated`.
2. **Switched**: the new list starts running (`tsntool st configure`). The twin records the exact
   CNC time (from the switch's `ConfigChangeTime`) and from then on predicts with the new list.

`sync` prints both as they happen:

```
[event] sw01-p5: new schedule STAGED (28 entries, cycle 800000 ns), switches when it is activated (tsntool st configure)
[event] sw01-p5: SWITCHED to a new schedule at 1796152093.981600079 (CNC), 28 entries, cycle 800000 ns
[event] sw01-p5: switch rejected the requested base time (1x), applied at the next cycle instead
```

`reconfig` groups switchovers less than 5 s apart (`--gap`) into **waves**, one per deploy, and
shows how long the network ran a **mix of old and new schedules**: from the first port switching to
the last. Above, a full deploy took 596.8 ms, port by port. Frames crossing switches in that window
can meet old and new gate lists.

**What these switches do** (measured 2026-12-01): they never hold a schedule for a future start time.
Any base time passed to `tsntool st configure` (0.3 s to 28 h ahead) is rejected as "in the past",
`ConfigChangeError` goes up, and the port switches at the next cycle boundary of its current gate
grid, right when `configure` runs. So a deploy can't make all ports switch at the same instant; the
mixed-schedule window is however long the deploy loop takes.

---

### `observe`: correct a port from one measured frame

```bash
$T observe --port sw08-p2 --flow 3 --at 1796146947.114897470
```

```
sw08-p2: residual 1452 ns, phase bias now 1452 ns ±100
```

Tells the twin that flow 3's frame really left sw08-p2 at that time (needs `--state`). Here the
time given was 1.452 µs after the twin's prediction (`residual`), so the twin shifts that port's
timing by that much (`phase bias`, ±100 ns uncertainty) and saves it. Repeated observations are
averaged. Only use it with real measured times: a wrong one shifts the port's predictions.

### `export-omnet`: hand the current state to OMNeT++/INET

The twin stays live; OMNeT++ is for what-if questions that can run faster than real time
(a new schedule, a switchover order, more drift). This writes the twin as it is now:

```bash
$T --topology $TOPO export-omnet --out /tmp/twin-omnet            # time 0 = now
$T --topology $TOPO export-omnet --out /tmp/twin-omnet --at 1796152114.148000000 --sim-time 1s
```

```
simulation time 0 = 1796312599.130997034 TAI (CNC clock)
```

It writes `TsnTwin.ned` and `omnetpp.ini`, containing:

| From the twin | In INET |
|---|---|
| cabling from `TOPO` | `TsnSwitch` / `TsnDevice` linked by 1 Gb/s links with the hop delay (`--hop-delay-ns`) |
| each port's live gate list | 8 `PeriodicGate`s per port, `offset` = where that port is in its cycle at time 0 |
| each switch's drift | `ConstantDriftOscillator`, e.g. `driftRate = 0.001527ppm` (1.5 ppb) |
| flows from `PKG` (if given) | UDP talkers with their PCP, launching at the same times as on the testbed |

OMNeT++ 6.5.0 and INET 4.7.0 are installed in `~/omnetpp-6.5.0` (headless). To run:

```bash
cd ~/omnetpp-6.5.0 && . .venv/bin/activate && . ./setenv -f && cd -
export INET_ROOT=~/omnetpp-6.5.0/samples/inet-4.7.0
cd /tmp/twin-omnet && opp_run -u Cmdenv -l $INET_ROOT/src/INET -n .:$INET_ROOT/src omnetpp.ini
```

Results land in `results/`. Each flow's latency is the `packetLifeTime` of its sink app
(`display-name = "flow N sink"` in `omnetpp.ini`), e.g.
`opp_scavetool export -f 'name=~"packetLifeTime:histogram"' -F CSV-R -o life.csv results/*.sca`.

Checked on the testbed schedule (20 ms simulated): all 29 flows were delivered, and each flow's
worst latency was within 0.1–0.64 µs of the twin's replay (INET is slightly earlier; the
export keeps the per-switch phase offsets the replay ignores). Flows whose frames have
different latencies within a cycle (e.g. 4 and 42) are bimodal in INET as on the testbed.

Things INET doesn't model the way the switches do: switch processing is link delay (so the
last link to a receiver adds one extra hop delay), the guard band is INET's implicit one (a
frame starts only if it ends before the gate closes), and the gate list is fixed for the run
(no switchover).

## How it works

- **Gate schedule**: read from each switch (the gate list it really runs and when it started),
  starting from the package's files.
- **Clock**: every second, `sync` reads each switch's PTP offset and feeds a Kalman filter that
  tracks the switch's clock offset and drift against the CNC. It saves the offset history, so
  past moments use what was measured then. `--twin` makes sure that history covers the traffic run.
- **Frames**: the flows are simulated through the gate lists (store-and-forward, 1500 ns per
  hop) to predict which frame goes out in each window.

Gate *i* of cycle *k* opens at switch time `start of schedule + k × cycle + offset of entry i`,
which is the switch's clock offset earlier on the CNC clock.

## Troubleshooting

- `T: command not found` or empty output: run the setup block in that terminal and type `$T`.
- Every route fails its ping: `TOPO` doesn't match how the testbed is cabled.
- `compare` prints `WARNING: ... clock history`: the twin wasn't syncing during the traffic; use `--twin`.
- `... needs --pkg`, or `TT gates [Q] open (add --pkg to see frames)`: the twin is running without a
  schedule package; add `--pkg` to see flows and frames.

## Limits

- The CNC's own offset from the PTP grandmaster is taken as 0 (`--cnc-ptp-offset-ns` to set it).
- Only scheduled TT frames are predicted; best-effort traffic is shown as open windows.
- The forwarding model doesn't capture every switch behaviour, so some flows can be predicted
  in the wrong window; `compare` shows which.
