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

## Limits

- The CNC's own offset from the grandmaster is assumed 0; set `--cnc-ptp-offset-ns` if known.
- Precision below ~50 ns needs hardware timestamps of real frames, fed in with `observe`.
- Only scheduled TT frames are predicted; best-effort windows are reported as windows.
