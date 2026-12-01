# tsn-digital-twin

A digital twin of the testbed's TSN switches, run on the CNC.

For every switch port it tells you, at any moment: **which gate window is open, when it opened,
when it closes, and which frame is on the wire**. It keeps each switch's clock drift up to date
from the live switches, so these times are accurate to about ±30 ns.

## Run it

All commands run on the CNC (S2).

### 1. Setup (paste into every terminal you open)

```bash
cd ~/Documents/github/Configure-TSN
PKG=GCL_Schedules/rerun-dataset-11-tree-rstp-settled/prob3-heuristic-c9-off/11-heuristic-c9off-matrix
TOPO=network-topology/network-topology-rtas-2027-tree.json
T="../tsn-digital-twin/target/release/tsn-twin --pkg $PKG --state /tmp/twin.json --hop-delay-ns 1500"
```

`PKG` is the schedule, `TOPO` how the testbed is cabled (tree right now). Always type `$T`, not `T`.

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

## Read the output

### Clock table (`sync`)

```
sw    steps  ptp ofm  offset(ns)  drift ppb   ±ns  bracket(us)  rtt(us)  rej  ports
sw07      5       95          60       5.37    31        +91.0     1687    0    5/5  (3 gated)
```

- **offset(ns)**: how far the switch clock is ahead of the CNC. Its gates open this much earlier on the CNC clock.
- **drift ppb**: how fast that offset is changing (ns per second).
- **±ns**: how sure the twin is.
- **rej**: rejected clock readings. Should stay 0.
- Other columns (`steps`, `ptp ofm`, `bracket`, `rtt`) are the raw readings behind the estimate.

### Window table (`sync --windows`, `state`)

```
port      entry   mask   opened(us)   closes(us)  activity
sw08-p2      17   0x80      -1.500      +10.980   TT frame flow 3 (q7, pcp 7) on wire, -1.500 .. +2.660 us
sw08-p5       3   0x80    -314.970     +143.590   TT window q7 reserved for flows [46], wire idle
sw01-p3       7   0xbf     -43.903       +6.017   best-effort window (q[0, 1, 2, 3, 4, 5])
```

- **entry**: which line of the port's gate list is active.
- **mask**: which queues' gates are open (see below).
- **opened / closes**: µs ago that this window opened (negative) and µs until it closes.
- **activity**: what the link is doing:
  - `TT frame flow F ... on wire, -a .. +b us`: flow F's frame is being sent now; started *a* µs ago, ends in *b* µs.
  - `TT window ... reserved for flows [...], wire idle`: a time-triggered window is open for those flows, but nothing is on the wire this instant.
  - `best-effort window`: normal traffic may use the link.
  - `TT gates [Q] open, nothing scheduled`: a TT window is open but no flow uses it now.
  - `gates disabled`: the port has no schedule; everything is always open.

**Masks**: one bit per queue, 1 = open. Queues 6 and 7 are time-triggered (TT), 0–5 best-effort.

| mask | open |
|---|---|
| `0x3f` | best-effort only (q0–5) |
| `0x40` | q6 only (TT) |
| `0x80` | q7 only (TT) |
| `0x7f` | best-effort + q6 |
| `0xbf` | best-effort + q7 |

### Compare (`compare`)

```
flow last hop  frames  measured min/avg/max us  predicted us  resid mean±std ns
   1 sw08-p2   150000          66.8/67.0/70.2         66.56            424±94
   9 sw08-p2    37497          83.5/83.6/83.8         53.44          30182±93
```

- **resid**: when the frame really arrived minus when the twin said it would leave the last switch.
- About **430 ns** = correct: that's just the cable and NIC delay (flow 1 is right to ~100 ns).
- Far from 430 = the twin got that flow wrong (flow 9 is 30 µs late).

On the testbed (2026-12-01) 18 of 23 delivered flows came out correct.

## Other commands

```bash
$T show                        # summary of every switch and port
$T frames --port sw08-p2       # frames a port sends each cycle
$T state --at now+5ms          # all ports 5 ms from now
```

Add `--json` to any command for machine-readable output.

## How it works

- **Gate schedule**: read from each switch (the gate list it really runs and when it started),
  starting from the package's files.
- **Clock**: every second, `sync` reads each switch's PTP offset and feeds a Kalman filter that
  tracks the switch's clock offset and drift against the CNC. It saves the offset history, so
  past moments use what was measured then. `--twin` makes sure that history covers your traffic.
- **Frames**: the flows are simulated through the gate lists (store-and-forward, 1500 ns per
  hop) to predict which frame goes out in each window.

Gate *i* of cycle *k* opens at switch time `start of schedule + k × cycle + offset of entry i`,
which is the switch's clock offset earlier on the CNC clock.

## Troubleshooting

- `T: command not found` or empty output: run the setup block in that terminal and type `$T`.
- Every route fails its ping: `TOPO` doesn't match how the testbed is cabled.
- `compare` prints `WARNING: ... clock history`: the twin wasn't syncing during the traffic; use `--twin`.

## Limits

- The CNC's own offset from the PTP grandmaster is taken as 0 (`--cnc-ptp-offset-ns` to set it).
- Only scheduled TT frames are predicted; best-effort traffic is shown as open windows.
- Flows 9, 17 and 42 of the test package are still predicted in the wrong window.
