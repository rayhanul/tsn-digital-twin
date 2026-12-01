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

## Monitor live

Terminal 1 keeps the twin synced and redraws the clock table and every gated port's open window:

```bash
$T --topology $TOPO sync --interval 1s --windows
```

Terminal 2 queries the same live state at any time:

```bash
watch -n 0.5 "$T state | grep -v 'gates disabled'"
```

## Compare with traffic

```bash
python3 Spawning-Flows/run_experiment.py --pkg $PKG --topology $TOPO --duration 30 --packet-log
$T --hop-delay-ns 1500 compare --results $PKG/results/results-<date> -v
```

Per-frame NIC RX timestamps are compared with the twin's predicted last-hop transmission start.
On the tree testbed (2026-12-01, 1.6 M frames), a 1500 ns hop delay put 18 of 23 flows within
~300 ns of a constant 430 ns wire delay.

Without `--state`, the twin uses the package alone (`basetime.json` for timing, clocks assumed
synced to ±200 ns). Add `--json` for machine-readable output.

## Limits

- The CNC's own offset from the grandmaster is assumed 0; set `--cnc-ptp-offset-ns` if known.
- Precision below ~50 ns needs hardware timestamps of real frames, fed in with `observe`.
- Only scheduled TT frames are predicted; best-effort windows are reported as windows.
