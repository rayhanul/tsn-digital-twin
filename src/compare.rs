//! Compare the twin's predictions with real traffic.
//!
//! Input: `gen_traffic.py --packet-log` receive logs (`packets_<node>.rx`), raw native-endian
//! int64 triples `(flow id, scheduled NIC launch time, NIC RX timestamp or 0)`, all TAI ns.
//!
//! For every received frame the twin predicts when it starts leaving the last switch on its
//! route, from the replay and that switch's own gate grid and tracked clock:
//!
//! ```text
//! predicted_ref = clock.ref_from_local(launch + d + grid_offset_port + bias_port)
//! ```
//!
//! `d` is the replayed launch -> last-hop transmission delay and `grid_offset_port` that port's
//! `ConfigChangeTime` offset from the package's basetime. The receiver's NIC stamps the frame a
//! near-constant time later (preamble, cable, PHY), so the **spread** of `rx - predicted` is the
//! twin's timing error; its mean is that wire constant.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{bail, Context, Result};
use serde::Serialize;

use crate::package::Schedule;
use crate::time::Ns;
use crate::twin::NetworkTwin;

#[derive(Debug, Clone, Copy)]
pub struct RxRecord {
    pub flow_id: i64,
    pub launch: Ns,
    pub rx: Ns,
}

pub fn read_rx_log(path: &Path) -> Result<Vec<RxRecord>> {
    let b = std::fs::read(path).with_context(|| format!("reading {}", path.display()))?;
    if b.len() % 24 != 0 {
        bail!("{}: size {} is not a multiple of 24 (3 x int64)", path.display(), b.len());
    }
    Ok(b.chunks_exact(24)
        .map(|c| {
            let v = |i: usize| i64::from_ne_bytes(c[i * 8..i * 8 + 8].try_into().unwrap());
            RxRecord { flow_id: v(0), launch: v(1), rx: v(2) }
        })
        .collect())
}

#[derive(Debug, Default, Clone, Serialize)]
pub struct Stats {
    pub n: u64,
    pub mean: f64,
    pub std: f64,
    pub min: f64,
    pub max: f64,
}

impl Stats {
    pub fn of(v: &[f64]) -> Stats {
        if v.is_empty() {
            return Stats::default();
        }
        let n = v.len() as f64;
        let mean = v.iter().sum::<f64>() / n;
        let var = v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n;
        Stats {
            n: v.len() as u64,
            mean,
            std: var.sqrt(),
            min: v.iter().cloned().fold(f64::INFINITY, f64::min),
            max: v.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
        }
    }
}

#[derive(Debug, Serialize)]
pub struct FlowComparison {
    pub flow_id: i64,
    pub last_port: String,
    /// Measured latency (NIC launch -> NIC RX), ns.
    pub measured: Stats,
    /// Twin's predicted launch -> last-hop transmission start, ns.
    pub predicted: Stats,
    /// rx - predicted absolute start on the CNC timeline, ns.
    pub residual: Stats,
    /// Received frames the twin predicts no transmission for.
    pub unpredicted: u64,
    /// Frames with no NIC RX timestamp (not comparable).
    pub no_ts: u64,
}

#[derive(Debug, Serialize)]
pub struct Comparison {
    pub flows: Vec<FlowComparison>,
    /// All residuals pooled.
    pub residual: Stats,
    /// Per-flow mean residuals' spread: how well the twin orders/places flows relative to each other.
    pub flow_mean_residual_std: f64,
    /// Measured - predicted latency, pooled.
    pub latency_error: Stats,
    /// Reasons the absolute-timing comparison may be off.
    pub warnings: Vec<String>,
}

/// Each received frame's (port, predicted absolute CNC time) and launch->last-hop delay.
pub fn compare(twin: &NetworkTwin, schedule: &Schedule, basetime_ns: Ns, recs: &[RxRecord]) -> Comparison {
    let cycle = schedule.cycle_ns;
    let last_port: BTreeMap<i64, String> =
        schedule.active_flows().filter_map(|f| Some((f.id, f.hops.last()?.port.clone()))).collect();
    let mut per: BTreeMap<i64, (Vec<f64>, Vec<f64>, Vec<f64>, u64, u64)> = BTreeMap::new();
    for r in recs {
        let e = per.entry(r.flow_id).or_default();
        if r.rx == 0 {
            e.4 += 1;
            continue;
        }
        let pred = last_port.get(&r.flow_id).and_then(|port| {
            let (s, p) = twin.port(port).ok()?;
            let nhops = schedule.flows.iter().find(|f| f.id == r.flow_id)?.hops.len();
            let lp = (r.launch - basetime_ns).rem_euclid(cycle);
            let ftx = p.frames.iter().find(|x| x.flow_id == r.flow_id && x.hop == nhops - 1 && x.launch_phase == lp)?;
            let d = (ftx.start_phase - ftx.launch_phase).rem_euclid(cycle);
            // this port's grid offset from the package basetime, folded to ±cycle/2
            let off = p.anchor_local.map(|a| {
                let o = (a - basetime_ns).rem_euclid(cycle);
                if o > cycle / 2 { o - cycle } else { o }
            }).unwrap_or(0);
            let local = r.launch + d + off + p.bias_ns.round() as Ns;
            Some((d, s.clock.ref_from_local(local)))
        });
        match pred {
            Some((d, t_ref)) => {
                e.0.push((r.rx - r.launch) as f64);
                e.1.push(d as f64);
                e.2.push((r.rx - t_ref) as f64);
            }
            None => e.3 += 1,
        }
    }
    // the clock models are only exact near the data they were learned from
    let mut warnings = Vec::new();
    if let (Some(t0), Some(t1)) = (recs.iter().map(|r| r.launch).min(), recs.iter().map(|r| r.launch).max()) {
        for (name, s) in &twin.switches {
            let h = s.clock.history();
            match (h.first(), h.last()) {
                (Some(a), Some(b)) if a.0 <= t0 && b.0 >= t1 => {}
                (Some(a), Some(b)) => warnings.push(format!(
                    "{name}: clock history covers {:.0}..{:.0} s relative to the traffic start, not the whole run; \
                     keep `sync --state` running during traffic (run_experiment.py --twin)",
                    (a.0 - t0) as f64 / 1e9, (b.0 - t0) as f64 / 1e9
                )),
                _ => warnings.push(format!("{name}: no clock history (never synced live)")),
            }
        }
    }
    let mut flows = Vec::new();
    let (mut all_res, mut all_lat_err, mut means) = (Vec::new(), Vec::new(), Vec::new());
    for (id, (m, p, res, unp, nots)) in per {
        all_res.extend(&res);
        all_lat_err.extend(m.iter().zip(&p).map(|(a, b)| a - b));
        let rs = Stats::of(&res);
        if rs.n > 0 {
            means.push(rs.mean);
        }
        flows.push(FlowComparison {
            flow_id: id,
            last_port: last_port.get(&id).cloned().unwrap_or_default(),
            measured: Stats::of(&m),
            predicted: Stats::of(&p),
            residual: rs,
            unpredicted: unp,
            no_ts: nots,
        });
    }
    Comparison {
        flows,
        residual: Stats::of(&all_res),
        flow_mean_residual_std: Stats::of(&means).std,
        latency_error: Stats::of(&all_lat_err),
        warnings,
    }
}
