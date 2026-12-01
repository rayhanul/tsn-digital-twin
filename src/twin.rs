//! The network digital twin: one [`SwitchTwin`] per switch, each with a clock model and one
//! [`PortTwin`] per gated egress port.
//!
//! A port's gate events are fully determined, *in the switch's own clock*, by its operational
//! GCL, cycle time and grid anchor (`ConfigChangeTime`): entry `i` of cycle `k` opens at
//!
//! ```text
//! local = anchor + k * cycle + start(i) + bias
//! ```
//!
//! (`bias` is a per-port phase calibration learned from real traffic, 0 until observed). The
//! clock model maps that to CNC time, which is what every query returns, together with a 1σ
//! uncertainty that grows between clock updates.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{anyhow, bail, Context, Result};
use serde::{Deserialize, Serialize};

use crate::clock::{ClockModel, ClockObservation, ObsSource, UpdateOutcome};
use crate::gcl::{open_queues, round_to_tick, Gcl, GclEntry};
use crate::package::{split_port, HwParams, Package, Schedule, TopoNode};
use crate::probe::{PortSnapshot, PtpStatus};
use crate::replay::{replay, FrameTx, ReplayParams, ReplayResult};
use crate::time::{fmt_sec_nsec, Ns};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GclSource {
    /// Tick-rounded from the package's `gcl/*.cfg` (what `configure_gcl.py` uploads).
    Package,
    /// Read back from the switch (`tsntool st rdocl`): what the hardware is really running.
    Live,
}

/// A flow's planned window at one hop (from `schedule.json`), one per period instance.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Reservation {
    pub flow_id: i64,
    pub queue: u8,
    pub start_phase: Ns,
    pub len: Ns,
}

/// A schedule loaded on a port (AdminControlList) that differs from the one running.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Staged {
    pub entries: Vec<GclEntry>,
    pub cycle_ns: Ns,
    /// Requested switch time on the switch clock, if the switch reports one.
    pub base_time_local: Option<Ns>,
    /// When it will become the running schedule, on the CNC clock: known only if the switch
    /// holds it pending for a base time. These switches don't: it runs as soon as
    /// `tsntool st configure` is called, at the next cycle boundary.
    pub switch_at_ref: Option<Ns>,
    /// CNC time the twin first saw it.
    pub seen_ref: Ns,
}

/// A port changing its running schedule.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Switchover {
    /// When the new schedule took effect (`ConfigChangeTime`), switch clock and CNC clock.
    pub at_local: Ns,
    pub at_ref: Ns,
    pub entries: usize,
    pub cycle_ns: Ns,
    /// CNC time the twin noticed it.
    pub detected_ref: Ns,
}

/// Switchovers kept per port.
pub const MAX_SWITCHOVERS: usize = 200;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PortTwin {
    pub name: String,
    pub iface: String,
    pub gcl: Gcl,
    pub source: GclSource,
    /// Gate grid anchor in switch-local TAI ns; `None` until known (package without
    /// `basetime.json` and no live read yet).
    pub anchor_local: Option<Ns>,
    pub gate_enabled: bool,
    /// Learned per-port phase bias (ns) and its variance, from traffic observations.
    pub bias_ns: f64,
    pub bias_var: f64,
    /// Loaded but not yet running schedule, if any.
    #[serde(default)]
    pub staged: Option<Staged>,
    /// Past schedule changes, oldest first.
    #[serde(default)]
    pub switchovers: Vec<Switchover>,
    #[serde(default)]
    pub config_change_error: Option<u64>,
    /// Predicted transmissions in the steady-state cycle (derived; rebuilt on load).
    #[serde(skip)]
    pub frames: Vec<FrameTx>,
    #[serde(skip)]
    pub reservations: Vec<Reservation>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SwitchTwin {
    pub name: String,
    pub ip: String,
    pub user: String,
    pub clock: ClockModel,
    pub ports: BTreeMap<String, PortTwin>,
    pub ptp: Option<PtpStatus>,
    pub last_probe: Option<Ns>,
}

/// What the twin believes a port's link is doing at an instant.
#[derive(Debug, Clone, Serialize)]
#[serde(tag = "kind")]
pub enum Activity {
    /// Gate scheduling is off on this port: every queue is always open.
    GatesDisabled,
    /// A scheduled time-triggered frame is on the wire.
    TtFrame { flow_id: i64, queue: u8, pcp: u8, hop: usize, start_ref: Ns, end_ref: Ns },
    /// A TT window reserved for these flows is open, but no frame is predicted on the wire now.
    TtReservedIdle { queue: u8, flows: Vec<i64> },
    /// Best-effort gates are open (BE traffic may be using the link).
    BestEffort { queues: Vec<u8> },
    /// Only TT gates are open, with nothing reserved or predicted.
    TtOpenUnused { queues: Vec<u8> },
    /// Every gate is closed.
    Closed,
}

#[derive(Debug, Clone, Serialize)]
pub struct PortState {
    pub port: String,
    pub t_ref: Ns,
    pub t_local: Ns,
    pub cycle_index: i64,
    pub phase_ns: Ns,
    pub entry_index: usize,
    pub gate_mask: u8,
    pub open_queues: Vec<u8>,
    /// CNC time the current GCL entry opened / will close.
    pub entry_open_ref: Ns,
    pub entry_close_ref: Ns,
    pub activity: Activity,
    /// 1σ uncertainty on every CNC-time value above, ns.
    pub sigma_ns: f64,
}

/// One concrete gate interval on the CNC timeline.
#[derive(Debug, Clone, Serialize)]
pub struct WindowInstance {
    pub port: String,
    pub cycle_index: i64,
    /// GCL entry index, or `None` for a merged per-queue window.
    pub entry_index: Option<usize>,
    pub gate_mask: u8,
    pub open_queues: Vec<u8>,
    pub open_local: Ns,
    pub close_local: Ns,
    pub open_ref: Ns,
    pub close_ref: Ns,
    pub sigma_ns: f64,
    /// Frames predicted to start inside this interval: (flow id, queue, CNC start time).
    pub frames: Vec<(i64, u8, Ns)>,
}

#[derive(Debug, Clone, Serialize)]
pub enum TwinEvent {
    ClockInitialized { switch: String, offset_ns: f64 },
    ClockReinitialized { switch: String, offset_ns: f64 },
    ClockObsRejected { switch: String, source: ObsSource, residual_ns: f64 },
    GclChanged { port: String, entries: usize },
    AnchorChanged { port: String, old: Option<Ns>, new: Ns },
    CycleMismatch { port: String, live_ns: Ns, schedule_ns: Ns },
    GatesEnabledChanged { port: String, enabled: bool },
    PtpUnlocked { switch: String },
    PortDiscovered { port: String, entries: usize, gates_enabled: bool },
    Staged { port: String, entries: usize, cycle_ns: Ns, switch_at_ref: Option<Ns> },
    StagedCleared { port: String },
    Switchover { port: String, at_ref: Ns, entries: usize, cycle_ns: Ns },
    BaseTimeRejected { port: String, times: u64 },
}

impl std::fmt::Display for TwinEvent {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        use TwinEvent::*;
        match self {
            ClockInitialized { switch, offset_ns } => write!(f, "{switch}: clock model initialized, offset {offset_ns:.0} ns"),
            ClockReinitialized { switch, offset_ns } => write!(f, "{switch}: CLOCK STEP detected, model re-initialized at {offset_ns:.0} ns"),
            ClockObsRejected { switch, source, residual_ns } => write!(f, "{switch}: {source:?} observation rejected (residual {residual_ns:.0} ns)"),
            GclChanged { port, entries } => write!(f, "{port}: OperControlList differs from twin, reloaded ({entries} entries)"),
            AnchorChanged { port, old, new } => write!(f, "{port}: gate grid anchor {} -> {}", old.map(fmt_sec_nsec).unwrap_or("unknown".into()), fmt_sec_nsec(*new)),
            CycleMismatch { port, live_ns, schedule_ns } => write!(f, "{port}: live cycle {live_ns} ns != schedule cycle {schedule_ns} ns"),
            GatesEnabledChanged { port, enabled } => write!(f, "{port}: gates {}", if *enabled { "ENABLED" } else { "DISABLED" }),
            PtpUnlocked { switch } => write!(f, "{switch}: PTP not locked (steps-removed 0 / no master)"),
            Staged { port, entries, cycle_ns, switch_at_ref } => write!(
                f,
                "{port}: new schedule STAGED ({entries} entries, cycle {cycle_ns} ns), {}",
                match switch_at_ref {
                    Some(t) => format!("switches at {} (CNC), in {:.3} s", fmt_sec_nsec(*t), (*t - crate::time::now_tai()) as f64 / 1e9),
                    None => "switches when it is activated (tsntool st configure)".into(),
                }
            ),
            StagedCleared { port } => write!(f, "{port}: staged schedule withdrawn"),
            Switchover { port, at_ref, entries, cycle_ns } => write!(
                f,
                "{port}: SWITCHED to a new schedule at {} (CNC), {entries} entries, cycle {cycle_ns} ns",
                fmt_sec_nsec(*at_ref)
            ),
            BaseTimeRejected { port, times } => {
                write!(f, "{port}: switch rejected the requested base time ({times}x), applied at the next cycle instead")
            }
            PortDiscovered { port, entries, gates_enabled } => write!(f, "{port}: discovered on switch (not in package), {entries} entries, gates {}", if *gates_enabled { "enabled" } else { "disabled" }),
        }
    }
}

impl SwitchTwin {
    fn new(name: &str, node: Option<&TopoNode>) -> Self {
        SwitchTwin {
            name: name.to_string(),
            ip: node.map(|n| n.ip.clone()).unwrap_or_default(),
            user: node.map(|n| n.username.clone()).filter(|u| !u.is_empty()).unwrap_or_else(|| "root".into()),
            clock: ClockModel::assumed_synced(ASSUMED_SYNC_SIGMA_NS),
            ports: BTreeMap::new(),
            ptp: None,
            last_probe: None,
        }
    }
}

pub struct NetworkTwin {
    pub schedule: Schedule,
    pub tick_ns: Ns,
    pub replay_params: ReplayParams,
    pub switches: BTreeMap<String, SwitchTwin>,
    pub replay: ReplayResult,
    /// Switch port device prefix (`sw0` -> `sw0p4`).
    pub port_prefix: String,
}

/// Default prior on a switch clock before any live data: README measured ±115 ns to the GM.
pub const ASSUMED_SYNC_SIGMA_NS: f64 = 200.0;

impl NetworkTwin {
    /// Build the twin from what the CNC configured: the package's schedule and GCLs (rounded to
    /// the hardware tick exactly as `configure_gcl.py` does) and `basetime.json` if present.
    pub fn from_package(
        pkg: &Package,
        topology: Option<&BTreeMap<String, TopoNode>>,
        tick_ns: Ns,
        port_prefix: &str,
        replay_params: ReplayParams,
    ) -> Result<Self> {
        let cycle = pkg.schedule.cycle_ns;
        let mut switches: BTreeMap<String, SwitchTwin> = BTreeMap::new();
        for (port, entries) in &pkg.gcls {
            let (sw, p) = split_port(port).ok_or_else(|| anyhow!("bad port name {port}"))?;
            let rounded = round_to_tick(entries, tick_ns, cycle).with_context(|| format!("{port}"))?;
            let iface = format!("{port_prefix}{p}");
            let anchor = pkg.basetime.as_ref().map(|b| {
                b.basetime_ns + b.port_offsets_ns.get(&format!("{sw}/{iface}")).copied().unwrap_or(0)
            });
            let st = switches.entry(sw.to_string()).or_insert_with(|| SwitchTwin::new(sw, topology.and_then(|t| t.get(sw))));
            st.ports.insert(
                port.clone(),
                PortTwin {
                    name: port.clone(),
                    iface,
                    gcl: Gcl::new(rounded, cycle)?,
                    source: GclSource::Package,
                    anchor_local: anchor,
                    gate_enabled: true,
                    bias_ns: 0.0,
                    bias_var: 0.0,
                    staged: None,
                    switchovers: vec![],
                    config_change_error: None,
                    frames: vec![],
                    reservations: vec![],
                },
            );
        }
        // switches in the topology that the package doesn't gate: their ports are discovered live
        for (name, node) in topology.into_iter().flatten() {
            if node.kind == "sw" {
                switches.entry(name.clone()).or_insert_with(|| SwitchTwin::new(name, Some(node)));
            }
        }
        let mut twin = NetworkTwin {
            schedule: pkg.schedule.clone(),
            tick_ns,
            replay_params,
            switches,
            replay: ReplayResult::default(),
            port_prefix: port_prefix.to_string(),
        };
        twin.rebuild();
        Ok(twin)
    }

    /// A twin with no package: switches from the topology, ports and gate lists discovered by
    /// `sync`. Gives gate windows, clocks and drift, but no flow/frame predictions.
    pub fn from_topology(
        topology: Option<&BTreeMap<String, TopoNode>>,
        tick_ns: Ns,
        port_prefix: &str,
        replay_params: ReplayParams,
    ) -> Self {
        let switches = topology
            .into_iter()
            .flatten()
            .filter(|(_, n)| n.kind == "sw")
            .map(|(name, n)| (name.clone(), SwitchTwin::new(name, Some(n))))
            .collect();
        NetworkTwin {
            schedule: Schedule { cycle_ns: 0, hw: HwParams::default(), flows: vec![] },
            tick_ns,
            replay_params,
            switches,
            replay: ReplayResult::default(),
            port_prefix: port_prefix.to_string(),
        }
    }

    /// Whether flow information (a package) is loaded, i.e. frames can be predicted.
    pub fn has_flows(&self) -> bool {
        self.schedule.cycle_ns > 0 && !self.schedule.flows.is_empty()
    }

    pub fn hw(&self) -> &HwParams {
        &self.schedule.hw
    }

    pub fn cycle_ns(&self) -> Ns {
        self.schedule.cycle_ns
    }

    pub fn port(&self, name: &str) -> Result<(&SwitchTwin, &PortTwin)> {
        let (sw, _) = split_port(name).ok_or_else(|| anyhow!("port must look like sw02-p4, got {name:?}"))?;
        let s = self.switches.get(sw).ok_or_else(|| anyhow!("no switch {sw} in twin"))?;
        let p = s.ports.get(name).ok_or_else(|| anyhow!("no gated port {name} in twin (have: {})", s.ports.keys().cloned().collect::<Vec<_>>().join(", ")))?;
        Ok((s, p))
    }

    pub fn ports(&self) -> impl Iterator<Item = (&SwitchTwin, &PortTwin)> {
        self.switches.values().flat_map(|s| s.ports.values().map(move |p| (s, p)))
    }

    /// Recompute derived data: planned reservations and the forwarding replay.
    pub fn rebuild(&mut self) {
        let cycle = self.cycle_ns();
        if !self.has_flows() {
            return; // no package: nothing to predict
        }
        let mut res: BTreeMap<String, Vec<Reservation>> = BTreeMap::new();
        for f in self.schedule.active_flows() {
            if f.period <= 0 {
                continue;
            }
            for h in &f.hops[1..] {
                for n in 0..(cycle / f.period).max(1) {
                    res.entry(h.port.clone()).or_default().push(Reservation {
                        flow_id: f.id,
                        queue: h.queue,
                        start_phase: (h.psi_ns + n * f.period).rem_euclid(cycle),
                        len: h.delta_ns,
                    });
                }
            }
        }
        // replay only over ports that run the schedule's cycle
        let gates: BTreeMap<String, Gcl> = self
            .ports()
            .filter(|(_, p)| p.gcl.cycle_ns == cycle && p.gate_enabled)
            .map(|(_, p)| (p.name.clone(), p.gcl.clone()))
            .collect();
        self.replay = replay(&self.schedule, &gates, &self.replay_params);
        for s in self.switches.values_mut() {
            for p in s.ports.values_mut() {
                p.reservations = res.remove(&p.name).unwrap_or_default();
                p.reservations.sort_by_key(|r| r.start_phase);
                p.frames = self.replay.per_port.get(&p.name).cloned().unwrap_or_default();
            }
        }
    }

    fn sigma(&self, s: &SwitchTwin, p: &PortTwin, t_ref: Ns) -> f64 {
        (s.clock.sigma_at(t_ref).powi(2) + p.bias_var).sqrt()
    }

    /// Switch-local grid time -> CNC time for a port (includes the learned phase bias).
    fn grid_to_ref(s: &SwitchTwin, p: &PortTwin, local: Ns) -> Ns {
        s.clock.ref_from_local(local + p.bias_ns.round() as Ns)
    }

    /// The state of `port` at CNC time `t_ref`.
    pub fn port_state(&self, port: &str, t_ref: Ns) -> Result<PortState> {
        let (s, p) = self.port(port)?;
        if !p.gate_enabled {
            // no gate schedule in force: every queue is open all the time
            return Ok(PortState {
                port: port.to_string(),
                t_ref,
                t_local: s.clock.local_from_ref(t_ref),
                cycle_index: 0,
                phase_ns: 0,
                entry_index: 0,
                gate_mask: 0xFF,
                open_queues: open_queues(0xFF),
                entry_open_ref: t_ref,
                entry_close_ref: t_ref,
                activity: Activity::GatesDisabled,
                sigma_ns: self.sigma(s, p, t_ref),
            });
        }
        let anchor = p.anchor_local.ok_or_else(|| anyhow!("{port}: gate grid anchor unknown (no basetime.json and not synced live)"))?;
        let cycle = p.gcl.cycle_ns;
        let t_local = s.clock.local_from_ref(t_ref);
        let grid = t_local - p.bias_ns.round() as Ns - anchor;
        let k = grid.div_euclid(cycle);
        let phase = grid.rem_euclid(cycle);
        let i = p.gcl.entry_at_phase(phase);
        let e = p.gcl.entries[i];
        let base_local = anchor + k * cycle;
        let entry_open_ref = Self::grid_to_ref(s, p, base_local + p.gcl.entry_start(i));
        let entry_close_ref = Self::grid_to_ref(s, p, base_local + p.gcl.entry_end(i));
        let queues = open_queues(e.gate_mask);

        let activity = if !p.gate_enabled {
            Activity::GatesDisabled
        } else if let Some((f, start_phase)) = p.frames.iter().find_map(|f| {
            // a frame may wrap the cycle boundary
            [f.start_phase, f.start_phase - cycle]
                .into_iter()
                .find(|&st| phase >= st && phase < st + f.tx_ns)
                .map(|st| (f, st))
        }) {
            let start_ref = Self::grid_to_ref(s, p, base_local + start_phase);
            Activity::TtFrame {
                flow_id: f.flow_id,
                queue: f.queue,
                pcp: f.pcp,
                hop: f.hop,
                start_ref,
                end_ref: start_ref + f.tx_ns,
            }
        } else {
            let tt = &self.hw().tt_queues;
            let reserved: Vec<&Reservation> = p
                .reservations
                .iter()
                .filter(|r| e.is_open(r.queue))
                .filter(|r| [r.start_phase, r.start_phase - cycle].iter().any(|&st| phase >= st && phase < st + r.len))
                .collect();
            let be: Vec<u8> = queues.iter().copied().filter(|q| !tt.contains(q)).collect();
            if let Some(r) = reserved.first() {
                let mut flows: Vec<i64> = reserved.iter().map(|r| r.flow_id).collect();
                flows.dedup();
                Activity::TtReservedIdle { queue: r.queue, flows }
            } else if !be.is_empty() {
                Activity::BestEffort { queues: be }
            } else if !queues.is_empty() {
                Activity::TtOpenUnused { queues: queues.clone() }
            } else {
                Activity::Closed
            }
        };

        Ok(PortState {
            port: port.to_string(),
            t_ref,
            t_local,
            cycle_index: k,
            phase_ns: phase,
            entry_index: i,
            gate_mask: e.gate_mask,
            open_queues: queues,
            entry_open_ref,
            entry_close_ref,
            activity,
            sigma_ns: self.sigma(s, p, t_ref),
        })
    }

    /// Every gate interval of `port` overlapping CNC time `[from_ref, to_ref)`. With `queue`,
    /// returns that queue's merged open windows instead of raw GCL entries.
    pub fn windows(&self, port: &str, from_ref: Ns, to_ref: Ns, queue: Option<u8>, limit: usize) -> Result<Vec<WindowInstance>> {
        let (s, p) = self.port(port)?;
        if !p.gate_enabled {
            bail!("{port}: gates are disabled on the switch (every queue always open), no windows");
        }
        let anchor = p.anchor_local.ok_or_else(|| anyhow!("{port}: gate grid anchor unknown"))?;
        let cycle = p.gcl.cycle_ns;
        let bias = p.bias_ns.round() as Ns;
        let g0 = s.clock.local_from_ref(from_ref) - bias - anchor;
        let g1 = s.clock.local_from_ref(to_ref) - bias - anchor;
        // spans in grid phase: (start, end, mask, entry index)
        let spans: Vec<(Ns, Ns, u8, Option<usize>)> = match queue {
            None => (0..p.gcl.len()).map(|i| (p.gcl.entry_start(i), p.gcl.entry_end(i), p.gcl.entries[i].gate_mask, Some(i))).collect(),
            Some(q) => p.gcl.queue_windows(q).into_iter().map(|w| (w.start, w.end, 1u8 << q, None)).collect(),
        };
        let mut out = Vec::new();
        let k_first = g0.div_euclid(cycle) - 1; // -1: a wrapping window from the previous cycle
        let k_last = g1.div_euclid(cycle);
        'outer: for k in k_first..=k_last {
            for &(st, en, mask, idx) in &spans {
                let (a, b) = (k * cycle + st, k * cycle + en);
                if b <= g0 || a >= g1 {
                    continue;
                }
                let (open_local, close_local) = (anchor + a + bias, anchor + b + bias);
                let frames = p
                    .frames
                    .iter()
                    .flat_map(|f| [f.start_phase, f.start_phase + cycle].map(|ph| (f, ph)))
                    .filter(|(f, ph)| *ph >= st && *ph < en && (mask >> f.queue & 1 == 1))
                    .map(|(f, ph)| (f.flow_id, f.queue, s.clock.ref_from_local(anchor + k * cycle + ph + bias)))
                    .collect();
                out.push(WindowInstance {
                    port: port.to_string(),
                    cycle_index: k,
                    entry_index: idx,
                    gate_mask: mask,
                    open_queues: open_queues(mask),
                    open_local,
                    close_local,
                    open_ref: s.clock.ref_from_local(open_local),
                    close_ref: s.clock.ref_from_local(close_local),
                    sigma_ns: self.sigma(s, p, from_ref),
                    frames,
                });
                if out.len() >= limit {
                    break 'outer;
                }
            }
        }
        Ok(out)
    }

    /// The state of every port at `t_ref` (ports without a known anchor are skipped).
    pub fn snapshot(&self, t_ref: Ns) -> Vec<PortState> {
        self.ports().filter_map(|(_, p)| self.port_state(&p.name, t_ref).ok()).collect()
    }

    // ---------------------------------------------------------------- live updates

    /// Fold a clock observation of `switch` into its model.
    pub fn apply_clock_obs(&mut self, switch: &str, obs: &ClockObservation) -> Result<Vec<TwinEvent>> {
        let s = self.switches.get_mut(switch).ok_or_else(|| anyhow!("no switch {switch}"))?;
        // the first live observation replaces the "assumed synced" prior
        if s.last_probe.is_none() {
            s.clock = ClockModel::default();
        }
        s.last_probe = Some(obs.t_ref);
        let mut ev = Vec::new();
        match s.clock.update(obs) {
            UpdateOutcome::Initialized => ev.push(TwinEvent::ClockInitialized { switch: switch.into(), offset_ns: obs.offset_ns }),
            UpdateOutcome::Reinitialized => ev.push(TwinEvent::ClockReinitialized { switch: switch.into(), offset_ns: obs.offset_ns }),
            UpdateOutcome::Rejected => ev.push(TwinEvent::ClockObsRejected {
                switch: switch.into(),
                source: obs.source,
                residual_ns: obs.offset_ns - s.clock.offset_at(obs.t_ref),
            }),
            UpdateOutcome::Accepted => {}
        }
        Ok(ev)
    }

    /// Record a PTP dataset read and turn it into a clock observation.
    /// `cnc_offset_ns` is the CNC's own offset from the grandmaster (0 if unknown).
    pub fn apply_ptp(&mut self, switch: &str, st: &PtpStatus, cnc_offset_ns: f64, sigma_ns: f64) -> Result<Vec<TwinEvent>> {
        let s = self.switches.get_mut(switch).ok_or_else(|| anyhow!("no switch {switch}"))?;
        s.ptp = Some(st.clone());
        if !st.locked() {
            return Ok(vec![TwinEvent::PtpUnlocked { switch: switch.into() }]);
        }
        let obs = ClockObservation {
            t_ref: st.t_ref,
            offset_ns: st.offset_from_master_ns as f64 - cnc_offset_ns,
            sigma_ns,
            source: ObsSource::Ptp,
        };
        self.apply_clock_obs(switch, &obs)
    }

    /// Reconcile a port with what the switch reports. Returns what changed; reruns the replay
    /// when the gate list changed.
    pub fn apply_port_snapshot(&mut self, switch: &str, snap: &PortSnapshot) -> Result<Vec<TwinEvent>> {
        let sched_cycle = self.cycle_ns();
        let prefix = self.port_prefix.clone();
        let s = self.switches.get_mut(switch).ok_or_else(|| anyhow!("no switch {switch}"))?;
        let mut ev = Vec::new();
        let mut dirty = false;
        if !s.ports.values().any(|p| p.iface == snap.iface) {
            // a port the package doesn't gate: add it from what the switch reports
            let pnum = snap.iface.strip_prefix(prefix.as_str()).filter(|p| p.starts_with('p')).ok_or_else(|| anyhow!("{switch}: iface {} lacks prefix {prefix}", snap.iface))?;
            let name = format!("{switch}-{pnum}");
            let (gcl, anchor) = if snap.cycle_ns > 0 && !snap.oper_list.is_empty() {
                (Gcl::new(snap.oper_list.clone(), snap.cycle_ns)?, Some(snap.config_change_time))
            } else {
                // never configured: placeholder all-open list, gates disabled
                let c = if sched_cycle > 0 { sched_cycle } else { 1_000_000 };
                (Gcl::new(vec![GclEntry { interval_ns: c, gate_mask: 0xFF }], c)?, None)
            };
            ev.push(TwinEvent::PortDiscovered { port: name.clone(), entries: gcl.len(), gates_enabled: snap.gate_enabled });
            if sched_cycle > 0 && snap.gate_enabled && snap.cycle_ns != sched_cycle {
                ev.push(TwinEvent::CycleMismatch { port: name.clone(), live_ns: snap.cycle_ns, schedule_ns: sched_cycle });
            }
            s.ports.insert(name.clone(), PortTwin {
                name,
                iface: snap.iface.clone(),
                gcl,
                source: GclSource::Live,
                anchor_local: anchor,
                gate_enabled: snap.gate_enabled,
                bias_ns: 0.0,
                bias_var: 0.0,
                staged: None,
                switchovers: vec![],
                config_change_error: None,
                frames: vec![],
                reservations: vec![],
            });
            dirty = true;
        }
        let clock = s.clock.clone();
        let p = s.ports.values_mut().find(|p| p.iface == snap.iface).unwrap();
        let was_live = p.source == GclSource::Live;
        let configured = snap.cycle_ns > 0 && !snap.oper_list.is_empty();
        if configured && (snap.oper_list != p.gcl.entries || snap.cycle_ns != p.gcl.cycle_ns) {
            match Gcl::new(snap.oper_list.clone(), snap.cycle_ns) {
                Ok(g) => {
                    ev.push(TwinEvent::GclChanged { port: p.name.clone(), entries: g.len() });
                    if sched_cycle > 0 && snap.cycle_ns != sched_cycle {
                        ev.push(TwinEvent::CycleMismatch { port: p.name.clone(), live_ns: snap.cycle_ns, schedule_ns: sched_cycle });
                    }
                    p.gcl = g;
                    dirty = true;
                }
                Err(e) => eprintln!("{}: ignoring unusable OperControlList: {e:#}", p.name),
            }
        }
        if configured {
            p.source = GclSource::Live;
        }
        if snap.config_change_time > 0 && p.anchor_local != Some(snap.config_change_time) {
            if was_live && p.anchor_local.is_some() {
                // the running schedule was (re)activated: a switchover
                let so = Switchover {
                    at_local: snap.config_change_time,
                    at_ref: clock.ref_from_local(snap.config_change_time),
                    entries: snap.oper_list.len(),
                    cycle_ns: snap.cycle_ns,
                    detected_ref: crate::time::now_tai(),
                };
                ev.push(TwinEvent::Switchover { port: p.name.clone(), at_ref: so.at_ref, entries: so.entries, cycle_ns: so.cycle_ns });
                p.switchovers.push(so);
                if p.switchovers.len() > MAX_SWITCHOVERS {
                    p.switchovers.remove(0);
                }
            } else {
                ev.push(TwinEvent::AnchorChanged { port: p.name.clone(), old: p.anchor_local, new: snap.config_change_time });
            }
            p.anchor_local = Some(snap.config_change_time);
        }

        // a loaded (Admin) schedule that isn't the running one: a switchover is coming
        let admin_cycle = if snap.admin_cycle_ns > 0 { snap.admin_cycle_ns } else { snap.cycle_ns };
        let differs = !snap.admin_list.is_empty() && (snap.admin_list != snap.oper_list || admin_cycle != snap.cycle_ns);
        if differs || snap.config_pending {
            let base = (snap.admin_base_time > 0).then_some(snap.admin_base_time);
            let switch_at_ref = match base {
                Some(b) if snap.config_pending => {
                    // 802.1Qbv: a base time in the past moves to the next cycle of the new grid
                    let now_local = clock.local_from_ref(crate::time::now_tai());
                    let at = if b >= now_local || admin_cycle <= 0 {
                        b
                    } else {
                        b + (now_local - b + admin_cycle - 1) / admin_cycle * admin_cycle
                    };
                    Some(clock.ref_from_local(at))
                }
                _ => None,
            };
            let new = p.staged.as_ref().map(|st| st.entries != snap.admin_list || st.cycle_ns != admin_cycle).unwrap_or(true);
            if new {
                ev.push(TwinEvent::Staged { port: p.name.clone(), entries: snap.admin_list.len(), cycle_ns: admin_cycle, switch_at_ref });
            }
            let seen_ref = p.staged.as_ref().filter(|_| !new).map(|st| st.seen_ref).unwrap_or_else(crate::time::now_tai);
            p.staged = Some(Staged { entries: snap.admin_list.clone(), cycle_ns: admin_cycle, base_time_local: base, switch_at_ref, seen_ref });
        } else if p.staged.take().is_some() && !ev.iter().any(|e| matches!(e, TwinEvent::Switchover { .. })) {
            ev.push(TwinEvent::StagedCleared { port: p.name.clone() });
        }

        if let Some(ce) = snap.config_change_error {
            if let Some(old) = p.config_change_error {
                if ce > old {
                    ev.push(TwinEvent::BaseTimeRejected { port: p.name.clone(), times: ce - old });
                }
            }
            p.config_change_error = Some(ce);
        }
        if p.gate_enabled != snap.gate_enabled {
            p.gate_enabled = snap.gate_enabled;
            ev.push(TwinEvent::GatesEnabledChanged { port: p.name.clone(), enabled: snap.gate_enabled });
            dirty = true;
        }
        if dirty {
            self.rebuild();
        }
        Ok(ev)
    }

    /// Learn from real traffic: `flow_id`'s frame was observed to *start* egress on `port` at
    /// CNC time `observed_ref` (e.g. from a hardware-timestamped tap or the next hop's ingress
    /// timestamp minus the link delay). The error against the nearest predicted transmission is
    /// folded into the port's phase bias (1-D Kalman, `sigma_ns` = measurement 1σ).
    /// Returns the residual, or `None` if the twin predicts no such frame on that port.
    pub fn apply_traffic_obs(&mut self, port: &str, flow_id: i64, observed_ref: Ns, sigma_ns: f64) -> Result<Option<f64>> {
        let (s, p) = self.port(port)?;
        let anchor = p.anchor_local.ok_or_else(|| anyhow!("{port}: anchor unknown"))?;
        let cycle = p.gcl.cycle_ns;
        let grid = s.clock.local_from_ref(observed_ref) - p.bias_ns.round() as Ns - anchor;
        let phase = grid.rem_euclid(cycle);
        let residual = p
            .frames
            .iter()
            .filter(|f| f.flow_id == flow_id)
            .map(|f| {
                let d = (phase - f.start_phase).rem_euclid(cycle);
                if d > cycle / 2 { d - cycle } else { d }
            })
            .min_by_key(|d| d.abs());
        let Some(residual) = residual else { return Ok(None) };
        let (sw, _) = split_port(port).unwrap();
        let p = self.switches.get_mut(sw).unwrap().ports.get_mut(port).unwrap();
        let r = sigma_ns.max(1.0).powi(2);
        let prior = if p.bias_var == 0.0 { 1e12 } else { p.bias_var + 25.0 };
        let k = prior / (prior + r);
        p.bias_ns += k * residual as f64;
        p.bias_var = (1.0 - k) * prior;
        Ok(Some(residual as f64))
    }

    // ---------------------------------------------------------------- persistence

    pub fn save_state(&self, path: &Path) -> Result<()> {
        let st = TwinState { saved_at: crate::time::now_tai(), cycle_ns: self.cycle_ns(), switches: self.switches.clone() };
        let tmp = path.with_extension("tmp");
        std::fs::write(&tmp, serde_json::to_vec_pretty(&st)?)?;
        std::fs::rename(&tmp, path)?;
        Ok(())
    }

    /// Overlay live-learned state (clock models, live GCLs, anchors, biases) saved by `sync`.
    pub fn load_state(&mut self, path: &Path) -> Result<()> {
        let st: TwinState = serde_json::from_slice(&std::fs::read(path).with_context(|| format!("reading {}", path.display()))?)
            .with_context(|| format!("parsing {}", path.display()))?;
        for (name, saved) in st.switches {
            let Some(s) = self.switches.get_mut(&name) else {
                self.switches.insert(name, saved);
                continue;
            };
            s.clock = saved.clock;
            s.ptp = saved.ptp;
            s.last_probe = saved.last_probe;
            for (pname, sp) in saved.ports {
                let Some(p) = s.ports.get_mut(&pname) else {
                    s.ports.insert(pname, sp); // discovered live by `sync`
                    continue;
                };
                {
                    p.gcl = sp.gcl;
                    p.source = sp.source;
                    p.anchor_local = sp.anchor_local;
                    p.gate_enabled = sp.gate_enabled;
                    p.bias_ns = sp.bias_ns;
                    p.bias_var = sp.bias_var;
                    p.staged = sp.staged;
                    p.switchovers = sp.switchovers;
                    p.config_change_error = sp.config_change_error;
                }
            }
        }
        self.rebuild();
        Ok(())
    }
}

#[derive(Serialize, Deserialize)]
struct TwinState {
    saved_at: Ns,
    cycle_ns: Ns,
    switches: BTreeMap<String, SwitchTwin>,
}

/// GCL entries -> `tsntool` text (for diffing/export).
pub fn render_gcl(entries: &[GclEntry]) -> String {
    entries.iter().map(|e| format!("sgs {} {:#04x}\n", e.interval_ns, e.gate_mask)).collect()
}
