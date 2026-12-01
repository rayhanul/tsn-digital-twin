//! Predict which scheduled frame each port actually transmits, and when, by replaying the
//! flows through the GCLs the way the TTTech switches forward. This is a port of
//! `Configure-TSN/deploy-GCL/check_schedule.py`, whose model reproduces testbed runs to within
//! ~2 µs mean per-flow latency:
//!
//! * store-and-forward: a frame is ready at the next hop `tx + hop_delay` after its
//!   transmission starts (`tsntool brport getdelays`: 1.7–4.0 µs rx+relay+tx)
//! * strict priority between TT queues (higher queue first), FIFO within a queue
//! * a frame starts only if its gate is open and `max(tx, guard)` fits before the gate closes
//! * talkers launch at `n * period + psi` of their first (NIC) hop, on the gate grid
//!
//! Times here are grid phases: 0 is the gate grid anchor (`ConfigChangeTime`). After a few
//! warm-up cycles the pattern is periodic, and the last simulated cycle is returned.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap, VecDeque};

use serde::{Deserialize, Serialize};

use crate::gcl::Gcl;
use crate::package::Schedule;
use crate::time::Ns;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ReplayParams {
    /// Per-hop rx+relay delay after the frame's own wire time, ns.
    pub hop_delay_ns: Ns,
    /// Time that must remain before a gate closes for any frame to start, ns.
    pub guard_ns: Ns,
    /// Cycles simulated; the last is reported as steady state.
    pub cycles: i64,
}

impl Default for ReplayParams {
    fn default() -> Self {
        ReplayParams { hop_delay_ns: 3000, guard_ns: 2400, cycles: 4 }
    }
}

/// A predicted frame transmission on a switch egress port, as a phase within the cycle.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FrameTx {
    pub flow_id: i64,
    pub queue: u8,
    pub pcp: u8,
    /// Index of this hop in the flow's `hops` (1 = first switch).
    pub hop: usize,
    pub start_phase: Ns,
    pub tx_ns: Ns,
    /// Grid time the frame left its talker (phase within the cycle).
    pub launch_phase: Ns,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct ReplayResult {
    /// port -> transmissions in the steady-state cycle, sorted by start.
    pub per_port: BTreeMap<String, Vec<FrameTx>>,
    /// flow id -> (frames sent, frames delivered, worst latency ns to last-hop tx start).
    pub per_flow: BTreeMap<i64, (u64, u64, Ns)>,
    /// Egress ports on some route that have no GCL in the twin (not simulated).
    pub ungated_ports: Vec<String>,
}

enum Ev {
    Arrive { flow: usize, hop: usize, t0: Ns, c: Ns },
    Retry { port: usize },
}

pub fn replay(schedule: &Schedule, gates: &BTreeMap<String, Gcl>, params: &ReplayParams) -> ReplayResult {
    let cycle = schedule.cycle_ns;
    let horizon = cycle * params.cycles;
    let mut tt: Vec<u8> = schedule.hw.tt_queues.clone();
    tt.sort_unstable_by(|a, b| b.cmp(a)); // strict priority: highest first

    let port_names: Vec<&String> = gates.keys().collect();
    let port_idx: BTreeMap<&str, usize> = port_names.iter().enumerate().map(|(i, p)| (p.as_str(), i)).collect();
    let gcl: Vec<&Gcl> = gates.values().collect();

    let flows: Vec<_> = schedule.active_flows().collect();
    let mut result = ReplayResult::default();
    let mut ungated = std::collections::BTreeSet::new();
    let flow_ok: Vec<bool> = flows
        .iter()
        .map(|f| {
            let missing: Vec<_> = f.hops[1..].iter().filter(|h| !port_idx.contains_key(h.port.as_str())).collect();
            for h in &missing {
                ungated.insert(h.port.clone());
            }
            missing.is_empty()
        })
        .collect();
    result.ungated_ports = ungated.into_iter().collect();

    let mut heap: BinaryHeap<Reverse<(Ns, u64)>> = BinaryHeap::new();
    let mut evs: Vec<Ev> = Vec::new();
    let push = |heap: &mut BinaryHeap<Reverse<(Ns, u64)>>, evs: &mut Vec<Ev>, t: Ns, e: Ev| {
        evs.push(e);
        heap.push(Reverse((t, (evs.len() - 1) as u64)));
    };

    let mut queues: Vec<BTreeMap<u8, VecDeque<(usize, usize, Ns, Ns)>>> =
        (0..gcl.len()).map(|_| tt.iter().map(|&q| (q, VecDeque::new())).collect()).collect();
    let mut busy = vec![Ns::MIN; gcl.len()];
    let mut txs: Vec<(usize, FrameTx, Ns)> = Vec::new(); // (port, tx, absolute start)

    for (fi, f) in flows.iter().enumerate() {
        let st = result.per_flow.entry(f.id).or_insert((0, 0, 0));
        if !flow_ok[fi] || f.period <= 0 || f.hops.len() < 2 {
            continue;
        }
        let c = schedule.tx_ns(f);
        let n_frames = horizon / f.period;
        for n in 0..n_frames {
            let t0 = n * f.period + f.hops[0].psi_ns;
            st.0 += 1;
            push(&mut heap, &mut evs, t0 + c + params.hop_delay_ns, Ev::Arrive { flow: fi, hop: 1, t0, c });
        }
    }

    let stop = horizon + 3 * cycle;
    while let Some(Reverse((t, id))) = heap.pop() {
        if t > stop {
            break;
        }
        let port = match evs[id as usize] {
            Ev::Retry { port } => port,
            Ev::Arrive { flow, hop, t0, c } => {
                let h = &flows[flow].hops[hop];
                let p = port_idx[h.port.as_str()];
                queues[p].entry(h.queue).or_default().push_back((flow, hop, t0, c));
                p
            }
        };
        // try_send(port, t)
        if busy[port] > t {
            continue;
        }
        let mut sent = false;
        for &q in &tt {
            let Some(&(fi, hop, t0, c)) = queues[port].get(&q).and_then(|d| d.front()) else { continue };
            let Some(end) = gcl[port].open_until(q, t) else { continue };
            if t + c.max(params.guard_ns) > end {
                continue;
            }
            queues[port].get_mut(&q).unwrap().pop_front();
            busy[port] = t + c;
            let f = flows[fi];
            txs.push((
                port,
                FrameTx {
                    flow_id: f.id,
                    queue: q,
                    pcp: f.pcp,
                    hop,
                    start_phase: t.rem_euclid(cycle),
                    tx_ns: c,
                    launch_phase: t0.rem_euclid(cycle),
                },
                t,
            ));
            if hop + 1 < f.hops.len() {
                push(&mut heap, &mut evs, t + c + params.hop_delay_ns, Ev::Arrive { flow: fi, hop: hop + 1, t0, c });
            } else {
                let st = result.per_flow.get_mut(&f.id).unwrap();
                st.1 += 1;
                st.2 = st.2.max(t - t0);
            }
            push(&mut heap, &mut evs, t + c, Ev::Retry { port });
            sent = true;
            break;
        }
        if !sent && queues[port].values().any(|d| !d.is_empty()) {
            let nc = gcl[port].next_change(t);
            push(&mut heap, &mut evs, nc, Ev::Retry { port });
        }
    }

    let (lo, hi) = ((params.cycles - 1) * cycle, params.cycles * cycle);
    for (p, tx, t) in txs {
        if t >= lo && t < hi {
            result.per_port.entry(port_names[p].clone()).or_default().push(tx);
        }
    }
    for v in result.per_port.values_mut() {
        v.sort_by_key(|x| x.start_phase);
    }
    result
}
