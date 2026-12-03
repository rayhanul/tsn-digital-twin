//! Export the twin's current state as an OMNeT++ / INET TSN simulation.
//!
//! The Rust twin stays the live part (clock tracking, live gate lists, switchovers). This
//! writes a snapshot of it that INET can run faster than real time, for what-if questions:
//!
//! * the cabling from the topology file: `TsnSwitch` per switch, `TsnDevice` per end station;
//! * every port's **live** gate list as eight `PeriodicGate`s (one per queue), with the gate's
//!   `offset` set to where that port is in its cycle at simulation time 0, so the grids keep
//!   the offsets the twin measured between switches;
//! * every switch's drift learned against the CNC as a `ConstantDriftOscillator`;
//! * the package's flows (if any) as UDP talkers with their PCP, launching at the same instants
//!   as on the testbed (`n * period + psi` of their first hop).
//!
//! Simulation time 0 is CNC (TAI) time `t0`. Switch processing is modelled as link delay
//! (`hop_delay_ns`), so a frame's last link to its receiver carries one extra hop delay.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use anyhow::{bail, Result};

use crate::gcl::Gcl;
use crate::package::{split_port, Schedule, TopoNode};
use crate::time::{fmt_sec_nsec, Ns};
use crate::twin::NetworkTwin;

/// Bytes a frame of `size` (as in schedule.json) spends on headers below the UDP payload:
/// Ethernet 14 + 802.1Q 4 + FCS 4 + IPv4 20 + UDP 8.
pub const UDP_FRAME_OVERHEAD: u64 = 50;
/// First UDP port used for flows: flow `id` uses `FLOW_PORT_BASE + id`.
pub const FLOW_PORT_BASE: i64 = 10000;
/// Talkers send from `SRC_PORT_BASE + id` (fixed, so they never collide with a sink).
pub const SRC_PORT_BASE: i64 = 20000;

#[derive(Debug, Clone)]
pub struct OmnetOptions {
    pub network: String,
    /// CNC (TAI) time that becomes simulation time 0.
    pub t0_ref: Ns,
    pub sim_time_limit: String,
    pub hop_delay_ns: Ns,
    /// The package's gate-grid origin; flows launch relative to it.
    pub basetime_ns: Option<Ns>,
}

#[derive(Debug, Clone)]
pub struct Export {
    pub ned: String,
    pub ini: String,
    /// Things the user should know about this export (skipped flows, guessed anchors, ...).
    pub notes: Vec<String>,
}

/// One queue's gate as an INET `PeriodicGate`: `durations` alternate open/closed starting
/// with `initially_open`, and `offset_ns` is how far into that list the gate is at time 0.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GateSchedule {
    pub initially_open: bool,
    pub offset_ns: Ns,
    pub durations: Vec<Ns>,
}

/// Queue `queue`'s open/closed pattern from a gate list, positioned at `phase` of its cycle.
pub fn gate_schedule(gcl: &Gcl, queue: u8, phase: Ns) -> GateSchedule {
    let cycle = gcl.cycle_ns;
    let mut segs: Vec<(bool, Ns)> = Vec::new();
    for (i, e) in gcl.entries.iter().enumerate() {
        let (open, len) = (e.is_open(queue), gcl.entry_end(i) - gcl.entry_start(i));
        match segs.last_mut() {
            Some((s, d)) if *s == open => *d += len,
            _ => segs.push((open, len)),
        }
    }
    if segs.len() <= 1 {
        // never changes
        return GateSchedule { initially_open: segs.first().map(|s| s.0).unwrap_or(true), offset_ns: 0, durations: vec![] };
    }
    let mut offset = phase.rem_euclid(cycle);
    if segs.len() % 2 == 1 {
        // first and last segment have the same state: join them across the wrap so the list
        // alternates and has even length (PeriodicGate needs that), starting `last` earlier
        let (_, last) = segs.pop().unwrap();
        segs[0].1 += last;
        offset = (offset + last).rem_euclid(cycle);
    }
    GateSchedule { initially_open: segs[0].0, offset_ns: offset, durations: segs.iter().map(|s| s.1).collect() }
}

fn ned_ident(s: &str) -> Result<&str> {
    let ok = s.chars().next().is_some_and(|c| c.is_ascii_alphabetic() || c == '_')
        && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    if !ok {
        bail!("{s:?} is not a valid NED module name");
    }
    Ok(s)
}

/// A cable: (node, port) <-> (node, port), canonically ordered.
type Edge = ((String, String), (String, String));

/// Cables from the topology's `links`. Switches list `{pN: {node, port?}}`; end stations list
/// a single `{node, port}` (their own port is `p0`).
pub fn topology_edges(topo: &BTreeMap<String, TopoNode>) -> BTreeSet<Edge> {
    let peer = |v: &serde_json::Value| -> Option<(String, String)> {
        let node = v.get("node")?.as_str()?.to_string();
        let port = v.get("port").and_then(|p| p.as_str()).unwrap_or("p0").to_string();
        Some((node, port))
    };
    let mut edges = BTreeSet::new();
    for (name, n) in topo {
        let mut add = |mine: (String, String), other: (String, String)| {
            if topo.contains_key(&other.0) {
                edges.insert(if mine <= other { (mine, other) } else { (other, mine) });
            }
        };
        if n.links.get("node").is_some() {
            if let Some(o) = peer(&n.links) {
                add((name.clone(), "p0".into()), o);
            }
        } else if let Some(obj) = n.links.as_object() {
            for (port, v) in obj {
                if let Some(o) = peer(v) {
                    add((name.clone(), port.clone()), o);
                }
            }
        }
    }
    edges
}

fn launch_offset(schedule: &Schedule, flow_idx: usize, t0: Ns, grid: Ns) -> Ns {
    let f = &schedule.flows[flow_idx];
    (grid + f.hops[0].psi_ns - t0).rem_euclid(f.period)
}

pub fn export(twin: &NetworkTwin, topo: &BTreeMap<String, TopoNode>, opt: &OmnetOptions) -> Result<Export> {
    let mut notes = Vec::new();
    let net = ned_ident(&opt.network)?;
    let edges = topology_edges(topo);
    if edges.is_empty() {
        bail!("the topology has no links; export-omnet needs the cabling");
    }
    // ethg++ gets indices in the order connections appear, per node
    let mut next: BTreeMap<&str, usize> = BTreeMap::new();
    let mut eth: BTreeMap<(String, String), usize> = BTreeMap::new();
    for (a, b) in &edges {
        for end in [a, b] {
            let i = next.entry(end.0.as_str()).or_default();
            eth.insert(end.clone(), *i);
            *i += 1;
        }
    }
    let rate = twin.schedule.hw.link_rate_bps;
    let rate = if rate == 0 { 1_000_000_000 } else { rate };
    let is_sw = |n: &str| topo.get(n).is_some_and(|t| t.kind == "sw");

    // ---- NED ----
    let mut ned = String::new();
    writeln!(ned, "// generated by tsn-twin export-omnet; twin state at {} TAI (CNC) = simulation time 0", fmt_sec_nsec(opt.t0_ref))?;
    writeln!(ned, "import inet.networks.base.TsnNetworkBase;\nimport inet.node.tsn.TsnDevice;\nimport inet.node.tsn.TsnSwitch;\n")?;
    writeln!(ned, "// switch processing is folded into the link delay (store-and-forward hop delay)")?;
    writeln!(ned, "channel TwinLink extends ned.DatarateChannel\n{{\n    datarate = {rate}bps;\n    delay = {}ns;\n}}\n", opt.hop_delay_ns)?;
    writeln!(ned, "network {net} extends TsnNetworkBase\n{{\n    submodules:")?;
    for name in next.keys() {
        let ty = if is_sw(name) { "TsnSwitch" } else { "TsnDevice" };
        writeln!(ned, "        {}: {ty};", ned_ident(name)?)?;
    }
    writeln!(ned, "    connections:")?;
    for (a, b) in &edges {
        writeln!(ned, "        {}.ethg++ <--> TwinLink <--> {}.ethg++; // {}-{} <-> {}-{}", a.0, b.0, a.0, a.1, b.0, b.1)?;
    }
    writeln!(ned, "}}")?;

    // ---- ini ----
    let mut ini = String::new();
    let w = &mut ini;
    writeln!(w, "# generated by tsn-twin export-omnet")?;
    writeln!(w, "# simulation time 0 = {} TAI on the CNC clock", fmt_sec_nsec(opt.t0_ref))?;
    writeln!(w, "# ports: {}", eth.iter().map(|((n, p), i)| format!("{n}-{p}=eth[{i}]")).collect::<Vec<_>>().join(" "))?;
    writeln!(w, "\n[General]\nnetwork = {net}\nsim-time-limit = {}", opt.sim_time_limit)?;
    writeln!(w, "**.eth[*].bitrate = {rate}bps\n*.*.ipv4.arp.typename = \"GlobalArp\"")?;

    writeln!(w, "\n# ---- switch clocks: drift learned by the twin against the CNC ----")?;
    for (name, s) in &twin.switches {
        if !next.contains_key(name.as_str()) {
            notes.push(format!("{name}: in the twin but not cabled in the topology, left out"));
            continue;
        }
        writeln!(w, "*.{name}.clock.typename = \"OscillatorBasedClock\"")?;
        writeln!(w, "*.{name}.clock.oscillator.typename = \"ConstantDriftOscillator\"")?;
        // INET scales whole intervals by the drift factor, so ppb drift survives a 1 ns tick
        writeln!(w, "*.{name}.clock.oscillator.nominalTickLength = 1ns")?;
        writeln!(w, "*.{name}.clock.oscillator.driftRate = {:.6}ppm", s.clock.drift_ppb() / 1000.0)?;
        writeln!(w, "*.{name}.eth[*].macLayer.queue.transmissionGate[*].clockModule = \"^.^.^.^.clock\"")?;
        writeln!(w, "*.{name}.hasEgressTrafficShaping = true")?;
    }
    writeln!(w, "**.macLayer.queue.numTrafficClasses = 8")?;

    writeln!(w, "\n# ---- gate lists (live from the switches where synced), positioned at time 0 ----")?;
    let mut any_disabled = false;
    for (name, s) in &twin.switches {
        let local_t0 = s.clock.local_from_ref(opt.t0_ref);
        for (pname, p) in &s.ports {
            let Some((_, port)) = split_port(pname) else { continue };
            let Some(&idx) = eth.get(&(name.clone(), port.to_string())) else { continue };
            if !p.gate_enabled || p.gcl.cycle_ns <= 0 {
                writeln!(w, "# {pname} (eth[{idx}]): gates disabled, all queues open")?;
                any_disabled = true;
                continue;
            }
            let anchor = match (p.anchor_local, opt.basetime_ns) {
                (Some(a), _) => a,
                (None, Some(b)) => {
                    notes.push(format!("{pname}: grid anchor unknown, assumed the package basetime"));
                    b
                }
                (None, None) => {
                    notes.push(format!("{pname}: grid anchor unknown, gate phase 0 at time 0"));
                    local_t0
                }
            };
            let phase = (local_t0 - anchor - p.bias_ns.round() as Ns).rem_euclid(p.gcl.cycle_ns);
            writeln!(w, "# {pname} (eth[{idx}]): {:?} gate list, {} entries, cycle {} ns, phase {} ns at time 0",
                p.source, p.gcl.len(), p.gcl.cycle_ns, phase)?;
            for q in 0..8u8 {
                let g = gate_schedule(&p.gcl, q, phase);
                let k = format!("*.{name}.eth[{idx}].macLayer.queue.transmissionGate[{q}]");
                let d: Vec<String> = g.durations.iter().map(|d| format!("{d}ns")).collect();
                writeln!(w, "{k}.initiallyOpen = {}\n{k}.offset = {}ns\n{k}.durations = [{}]", g.initially_open, g.offset_ns, d.join(", "))?;
            }
        }
    }
    if any_disabled {
        writeln!(w, "# ports without a gate list keep every gate open")?;
        writeln!(w, "**.transmissionGate[*].initiallyOpen = true\n**.transmissionGate[*].durations = []")?;
    }

    // ---- flows ----
    let flows: Vec<usize> = (0..twin.schedule.flows.len())
        .filter(|&i| { let f = &twin.schedule.flows[i]; f.scheduled && !f.hops.is_empty() })
        .collect();
    if !flows.is_empty() {
        let grid = opt.basetime_ns.unwrap_or_else(|| {
            notes.push("no basetime.json: flows launch as if time 0 were the start of a cycle".into());
            opt.t0_ref
        });
        let mut src_apps: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
        let mut dst_apps: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
        for &i in &flows {
            let f = &twin.schedule.flows[i];
            if !next.contains_key(f.src.as_str()) || !next.contains_key(f.dst.as_str()) {
                notes.push(format!("flow {}: {} -> {} not both cabled in the topology, left out", f.id, f.src, f.dst));
                continue;
            }
            src_apps.entry(f.src.as_str()).or_default().push(i);
            dst_apps.entry(f.dst.as_str()).or_default().push(i);
        }
        writeln!(w, "\n# ---- flows from the package: UDP port {FLOW_PORT_BASE} + flow id ----")?;
        let hosts: BTreeSet<&str> = src_apps.keys().chain(dst_apps.keys()).copied().collect();
        for h in hosts {
            let srcs = src_apps.get(h).cloned().unwrap_or_default();
            let dsts = dst_apps.get(h).cloned().unwrap_or_default();
            writeln!(w, "*.{h}.numApps = {}", srcs.len() + dsts.len())?;
            for (a, &i) in srcs.iter().enumerate() {
                let f = &twin.schedule.flows[i];
                let k = format!("*.{h}.app[{a}]");
                writeln!(w, "{k}.typename = \"UdpSourceApp\"\n{k}.display-name = \"flow {}\"", f.id)?;
                writeln!(w, "{k}.io.destAddress = \"{}\"\n{k}.io.destPort = {}", f.dst, FLOW_PORT_BASE + f.id)?;
                writeln!(w, "{k}.io.localPort = {}", SRC_PORT_BASE + f.id)?;
                writeln!(w, "{k}.source.packetLength = {}B", f.size.saturating_sub(UDP_FRAME_OVERHEAD).max(1))?;
                writeln!(w, "{k}.source.productionInterval = {}ns", f.period)?;
                writeln!(w, "{k}.source.initialProductionOffset = {}ns", launch_offset(&twin.schedule, i, opt.t0_ref, grid))?;
            }
            for (a, &i) in dsts.iter().enumerate() {
                let f = &twin.schedule.flows[i];
                let k = format!("*.{h}.app[{}]", srcs.len() + a);
                writeln!(w, "{k}.typename = \"UdpSinkApp\"\n{k}.display-name = \"flow {} sink\"\n{k}.io.localPort = {}", f.id, FLOW_PORT_BASE + f.id)?;
            }
            if !srcs.is_empty() {
                let ids: Vec<String> = srcs.iter().map(|&i| {
                    let f = &twin.schedule.flows[i];
                    format!("{{stream: \"flow{}\", packetFilter: expr(udp.destPort == {})}}", f.id, FLOW_PORT_BASE + f.id)
                }).collect();
                let pcps: Vec<String> = srcs.iter().map(|&i| {
                    let f = &twin.schedule.flows[i];
                    format!("{{stream: \"flow{}\", pcp: {}}}", f.id, f.pcp)
                }).collect();
                writeln!(w, "*.{h}.hasOutgoingStreams = true")?;
                writeln!(w, "*.{h}.bridging.streamIdentifier.identifier.mapping = [{}]", ids.join(", "))?;
                writeln!(w, "*.{h}.bridging.streamCoder.encoder.mapping = [{}]", pcps.join(", "))?;
            }
        }
    }
    Ok(Export { ned, ini, notes })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcl::GclEntry;

    fn gcl(e: &[(Ns, u8)]) -> Gcl {
        let entries: Vec<GclEntry> = e.iter().map(|&(i, m)| GclEntry { interval_ns: i, gate_mask: m }).collect();
        let c = entries.iter().map(|e| e.interval_ns).sum();
        Gcl::new(entries, c).unwrap()
    }

    #[test]
    fn even_pattern_kept() {
        // q7 open 0..10, closed 10..30
        let g = gate_schedule(&gcl(&[(10, 0x80), (20, 0x3f)]), 7, 5);
        assert_eq!(g, GateSchedule { initially_open: true, offset_ns: 5, durations: vec![10, 20] });
    }

    #[test]
    fn odd_pattern_wraps() {
        // q0: open 0..10, closed 10..20, open 20..40 -> open 20..50(=10), closed 10..20
        let g = gate_schedule(&gcl(&[(10, 0x01), (10, 0x80), (20, 0x01)]), 0, 0);
        assert_eq!(g, GateSchedule { initially_open: true, offset_ns: 20, durations: vec![30, 10] });
        // still open at time 0 (phase 0) and closes after 10 ns, like the original list
        assert_eq!(g.durations[0] - g.offset_ns, 10);
    }

    #[test]
    fn constant_gate() {
        let g = gate_schedule(&gcl(&[(10, 0x01), (10, 0x03)]), 0, 7);
        assert_eq!(g, GateSchedule { initially_open: true, offset_ns: 0, durations: vec![] });
        let g = gate_schedule(&gcl(&[(10, 0x01), (10, 0x03)]), 5, 7);
        assert!(!g.initially_open && g.durations.is_empty());
    }

    #[test]
    fn edges_from_topology() {
        let topo: BTreeMap<String, TopoNode> = serde_json::from_str(r#"{
            "sw01": {"type": "sw", "links": {"p2": {"node": "S1"}, "p4": {"node": "sw02", "port": "p4"}}},
            "sw02": {"type": "sw", "links": {"p4": {"node": "sw01", "port": "p4"}, "p5": {}}},
            "S1": {"type": "end-station", "links": {"node": "sw01", "port": "p2"}}
        }"#).unwrap();
        let e: Vec<_> = topology_edges(&topo).into_iter().collect();
        assert_eq!(e.len(), 2);
        assert_eq!(e[0], (("S1".into(), "p0".into()), ("sw01".into(), "p2".into())));
        assert_eq!(e[1], (("sw01".into(), "p4".into()), ("sw02".into(), "p4".into())));
    }
}
