# tsn-digital-twin

A CNC-side digital twin of the testbed's TTTech IEEE 802.1Qbv switches (sw01–sw08), in Rust.

The CNC can compute when each gate *should* open from the schedule's base time, cycle time and
GCL entries. When the gate *actually* opens on the CNC's timeline also depends on the switch's
clock, which drifts against the CNC's despite gPTP. The CNC also can't assume the switch runs the
list it was sent: tick rounding, a failed promotion, a stale schedule or a port with gates
disabled all change it. The twin keeps one model per switch that:

- runs the gate list the switch **really** runs (`tsntool st rdocl`), on the switch's **real**
  gate grid (`ConfigChangeTime`), with its **real** gate-enable state;
- tracks the switch clock's **offset and frequency drift** against the CNC with a Kalman
  filter, updated continuously from the switches' gPTP state and an independent clock bracket;
- predicts **which frame is on the wire** in every window, by replaying the flows through the
  GCLs with the store-and-forward model of `Configure-TSN/deploy-GCL/check_schedule.py`. The
  replay matches that script exactly: 87 flows across 3 packages, identical worst-case latency
  for every flow;
- answers, on the CNC's own clock (`CLOCK_TAI`) with a 1σ uncertainty: *which GCL entry/window
  is open on port X at time t, when it opened, when it closes, and what is being transmitted.*

## Model

For port `p` of switch `s`, entry `i` of cycle `k` opens at switch-local time

```
local = ConfigChangeTime_p + k * cycle_p + start_p(i) + bias_p
```

and at CNC time `local - theta_s(t)`, where `theta_s(t) = theta0 + omega * (t - t0)` is the switch's
clock offset (ns) and residual drift (ppb) vs. the CNC.

| Part | Source | Precision |
|---|---|---|
| GCL, cycle, anchor, gate enable | `ieee8021ST/*` sysfs + `tsntool st rdocl`, re-read every `--gcl-every` rounds | exact (tick-aligned) |
| `theta`, `omega`: PTP | `deptp_tool --get-current-dataset` offset-from-master minus the CNC's own (`--cnc-ptp-offset-ns`) | ~50 ns |
| `theta`: bracket | `CurrentTime` read over a warm SSH shell, NTP-style min-RTT filter | ±RTT/2 ≈ ±700 µs. Catches gross faults only (wrong timescale, lost lock) |
| `bias_p` | real egress observations (`observe`) vs. predicted frame start | per observation σ |
| frames in each window | forwarding replay (store-and-forward, strict priority 7 > 6, guard band) | ≈2 µs vs. testbed runs |

The Kalman filter rejects observations more than 6σ from its prediction. Five rejections in a
row mean the clock really stepped (PTP step, reboot), and the filter re-initializes. Between
updates, the uncertainty grows with the process noise, so a stale twin reports itself as
uncertain.

Measured on the testbed (2026-12-01, 8 switches): offsets within ±130 ns of the CNC, residual drift
of a few ppb, 1σ ≈ 40 ns after a few rounds. The SSH bracket shows a steady +100…+220 µs bias from
reply-path asymmetry (pass `--bracket-asym-ns 150000` to remove most of it).

## Build

```bash
cargo build --release          # binary: target/release/tsn-twin
cargo test
```

## Use

All commands take `--pkg <schedule package>` (a package directory with `schedule.json`,
`gcl/*.cfg`, and optionally `basetime.json`). Add `--state twin-state.json` to use what `sync`
has learned. Add `--json` for machine-readable output.

```bash
PKG=../Configure-TSN/GCL_Schedules/prob3-heuristic-c9-off-hw/1-heuristic-c9off-matrix
TOPO=../Configure-TSN/network-topology/network-topology-rtas-2027.json
T=target/release/tsn-twin

# keep the twin synced with the live switches (read-only on the switches), Ctrl-C to stop
$T --pkg $PKG --topology $TOPO --state twin-state.json sync --interval 1s

# what every port is doing right now / 5 ms from now
$T --pkg $PKG --state twin-state.json state
$T --pkg $PKG --state twin-state.json state --at now+5ms --port sw02-p4

# exact gate windows on the CNC timeline (all entries, or one queue's merged windows)
$T --pkg $PKG --state twin-state.json windows --port sw01-p4 --duration 2ms
$T --pkg $PKG --state twin-state.json windows --port sw01-p4 --queue 7

# frames each port sends per cycle, and how far each is from its planned window
$T --pkg $PKG frames --port sw01-p4

# overview: GCL source (package/live), anchors, clock models, replayed flow latencies
$T --pkg $PKG --state twin-state.json show

# refine a port's phase from a real observation of flow 3's frame leaving sw01-p4
$T --pkg $PKG --state twin-state.json observe --port sw01-p4 --flow 3 --at 1796143884.080754611
```

Without `--state`, the twin is built from the package alone: GCLs tick-rounded the way
`configure_gcl.py` uploads them, the anchor from `basetime.json`, and clocks assumed synced
(±200 ns).

`sync` prints events as it reconciles the twin with the hardware, for example:

```
[event] sw01-p4: OperControlList differs from twin, reloaded (2 entries)
[event] sw01-p4: live cycle 1000000 ns != schedule cycle 800000 ns
[event] sw01-p4: gate grid anchor 1791559152.590399751 -> 1796139305.079000000
[event] sw01-p4: gates DISABLED
[event] sw04: CLOCK STEP detected, model re-initialized at 18250 ns
```

## As a library

```rust
use tsn_twin::{package::Package, replay::ReplayParams, NetworkTwin};

let pkg = Package::load("…/1-heuristic-c9off-matrix".as_ref())?;
let mut twin = NetworkTwin::from_package(&pkg, None, 320, "sw0", ReplayParams::default())?;
twin.load_state("twin-state.json".as_ref())?;            // live clocks/GCLs from `sync`
let t0 = tsn_twin::time::now_tai();
let st = twin.port_state("sw02-p4", t0)?;
println!("{:?} until {}", st.activity, st.entry_close_ref);
let w = twin.windows("sw02-p4", t0, t0 + 2_000_000, Some(7), 100)?;
```

Feed your own observations with `apply_clock_obs`, `apply_ptp`, `apply_port_snapshot` and
`apply_traffic_obs`. Implement `probe::SwitchProbe` to observe switches some other way (NETCONF,
a simulator).

## Layout

| File | What |
|---|---|
| `src/time.rs` | TAI ns timestamps, `CLOCK_TAI`, sysfs time/cycle formats |
| `src/gcl.rs` | `sgs` GCL parsing, tick rounding (same as `configure_gcl.py`), gate queries |
| `src/package.rs` | `schedule.json`, `gcl/*.cfg`, `basetime.json`, topology (passwords never read) |
| `src/clock.rs` | Kalman clock model (offset + drift), bracket filter |
| `src/replay.rs` | store-and-forward forwarding replay (port of `check_schedule.py`) |
| `src/probe.rs` | persistent-SSH probe of a switch: clock, `deptp`, TAS state |
| `src/twin.rs` | `NetworkTwin`: port state, windows, live reconciliation, persistence |
| `src/main.rs` | `tsn-twin` CLI |

## Limits

- The CNC's own offset from the grandmaster is taken from `--cnc-ptp-offset-ns` (default 0;
  `pmc` needs root). Measured within ±115 ns on the testbed.
- `deptp` offset-from-master is the servo's latest measurement, not a continuous phase readout.
  Sub-50 ns accuracy needs hardware timestamps of real frames, fed in through `observe`.
- Frame prediction covers scheduled TT flows only. Best-effort windows are reported as windows
  BE traffic may use, not as specific frames.
