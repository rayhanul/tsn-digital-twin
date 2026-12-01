//! IEEE 802.1Qbv gate control lists, in the `tsntool` record format the testbed uses:
//!
//! ```text
//! sgs 105920 0x3F # 00111111
//! sgs  12480 0x80
//! ```
//!
//! Each `sgs <interval-ns> <gate-mask>` entry holds bit `q` of the mask open for traffic class
//! (queue) `q` for `interval-ns`. The entries repeat every cycle.

use anyhow::{bail, Context, Result};
use serde::{Deserialize, Serialize};

use crate::time::{rem, Ns};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct GclEntry {
    pub interval_ns: Ns,
    pub gate_mask: u8,
}

impl GclEntry {
    pub fn is_open(&self, queue: u8) -> bool {
        self.gate_mask >> queue & 1 == 1
    }
}

/// Parse `sgs` records. Accepts the generator's trailing `# ...` comments, whole-line comments,
/// float intervals (`7592.0`) and `tsntool st rdocl`'s multi-space output.
pub fn parse_cfg(text: &str) -> Result<Vec<GclEntry>> {
    let mut out = Vec::new();
    for (lineno, line) in text.lines().enumerate() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let f: Vec<&str> = line.split_whitespace().collect();
        if f.len() != 3 {
            bail!("line {}: expected `sgs <interval> <mask>`, got {line:?}", lineno + 1);
        }
        if f[0] != "sgs" {
            bail!("line {}: unsupported GCL operation {:?} (only sgs)", lineno + 1, f[0]);
        }
        let interval: f64 = f[1].parse().with_context(|| format!("line {}: bad interval", lineno + 1))?;
        let mask = if let Some(h) = f[2].strip_prefix("0x").or_else(|| f[2].strip_prefix("0X")) {
            u8::from_str_radix(h, 16)
        } else {
            f[2].parse::<u8>()
        }
        .with_context(|| format!("line {}: bad gate mask {:?}", lineno + 1, f[2]))?;
        out.push(GclEntry { interval_ns: interval.round() as Ns, gate_mask: mask });
    }
    Ok(out)
}

/// Round cumulative boundaries to the switch tick, exactly as `deploy-GCL/configure_gcl.py`
/// does before `tsntool st wrcl`, so the twin models the list the hardware really runs.
/// Zero-length entries are dropped and equal neighbours re-merged.
pub fn round_to_tick(entries: &[GclEntry], tick_ns: Ns, cycle_ns: Ns) -> Result<Vec<GclEntry>> {
    let total: Ns = entries.iter().map(|e| e.interval_ns).sum();
    if total != cycle_ns {
        bail!("entries sum to {total} ns, cycle is {cycle_ns} ns");
    }
    if tick_ns <= 1 {
        return Ok(entries.to_vec());
    }
    let mut out: Vec<GclEntry> = Vec::new();
    let (mut cum, mut cum_r) = (0i64, 0i64);
    for e in entries {
        cum += e.interval_ns;
        // round half away from zero, like Python's round() on these non-tie values
        let target = ((cum as f64 / tick_ns as f64).round() as i64) * tick_ns;
        let len = target - cum_r;
        cum_r = target;
        if len <= 0 {
            continue;
        }
        match out.last_mut() {
            Some(last) if last.gate_mask == e.gate_mask => last.interval_ns += len,
            _ => out.push(GclEntry { interval_ns: len, gate_mask: e.gate_mask }),
        }
    }
    let new_total: Ns = out.iter().map(|e| e.interval_ns).sum();
    if new_total != cycle_ns {
        bail!("rounded list sums to {new_total} ns, cycle {cycle_ns} ns is not a multiple of tick {tick_ns} ns");
    }
    Ok(out)
}

/// A gate control list with precomputed entry start phases.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Gcl {
    pub entries: Vec<GclEntry>,
    pub cycle_ns: Ns,
    /// `starts[i]` = phase (ns into the cycle) at which entry `i` begins; `starts[0] == 0`.
    starts: Vec<Ns>,
}

/// One maximal span during which a queue's gate is continuously open, as phases within a cycle.
/// `end` may exceed `cycle_ns` when the window wraps across the cycle boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct QueueWindow {
    pub queue: u8,
    pub start: Ns,
    pub end: Ns,
}

impl Gcl {
    pub fn new(entries: Vec<GclEntry>, cycle_ns: Ns) -> Result<Self> {
        if entries.is_empty() {
            bail!("empty gate control list");
        }
        if entries.iter().any(|e| e.interval_ns <= 0) {
            bail!("gate control list has a non-positive interval");
        }
        let total: Ns = entries.iter().map(|e| e.interval_ns).sum();
        if total != cycle_ns {
            bail!("entries sum to {total} ns but the cycle is {cycle_ns} ns");
        }
        let mut starts = Vec::with_capacity(entries.len());
        let mut t = 0;
        for e in &entries {
            starts.push(t);
            t += e.interval_ns;
        }
        Ok(Gcl { entries, cycle_ns, starts })
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn entry_start(&self, idx: usize) -> Ns {
        self.starts[idx]
    }

    pub fn entry_end(&self, idx: usize) -> Ns {
        self.starts[idx] + self.entries[idx].interval_ns
    }

    /// Index of the entry active at `phase` (any integer; reduced modulo the cycle).
    pub fn entry_at_phase(&self, phase: Ns) -> usize {
        let p = rem(phase, self.cycle_ns);
        match self.starts.binary_search(&p) {
            Ok(i) => i,
            Err(i) => i - 1,
        }
    }

    /// Maximal open spans of `queue` within one cycle, merging adjacent entries and a window
    /// that wraps from the end of the cycle into its start (reported starting at the late part).
    pub fn queue_windows(&self, queue: u8) -> Vec<QueueWindow> {
        let mut spans: Vec<(Ns, Ns)> = Vec::new();
        for (i, e) in self.entries.iter().enumerate() {
            if !e.is_open(queue) {
                continue;
            }
            let (s, en) = (self.entry_start(i), self.entry_end(i));
            match spans.last_mut() {
                Some(last) if last.1 == s => last.1 = en,
                _ => spans.push((s, en)),
            }
        }
        if spans.len() > 1 && spans[0].0 == 0 && spans.last().unwrap().1 == self.cycle_ns {
            let first = spans.remove(0);
            spans.last_mut().unwrap().1 = self.cycle_ns + first.1;
        }
        spans.into_iter().map(|(start, end)| QueueWindow { queue, start, end }).collect()
    }

    /// If `queue`'s gate is open at `phase`, the phase (possibly beyond the cycle end) at which
    /// it closes; `None` if it is closed. A gate open for the whole cycle returns `i64::MAX`.
    pub fn open_until(&self, queue: u8, phase: Ns) -> Option<Ns> {
        let p = rem(phase, self.cycle_ns);
        let base = phase - p;
        let mut i = self.entry_at_phase(p);
        if !self.entries[i].is_open(queue) {
            return None;
        }
        let mut end = self.entry_end(i);
        for _ in 0..self.entries.len() {
            i = (i + 1) % self.entries.len();
            if !self.entries[i].is_open(queue) {
                return Some(base + end);
            }
            end += self.entries[i].interval_ns;
        }
        Some(Ns::MAX)
    }

    /// The next entry boundary strictly after `phase` (absolute in the same units as `phase`).
    pub fn next_change(&self, phase: Ns) -> Ns {
        let p = rem(phase, self.cycle_ns);
        let i = self.entry_at_phase(p);
        phase - p + self.entry_end(i)
    }
}

/// The 8 traffic classes whose gates are open in `mask`.
pub fn open_queues(mask: u8) -> Vec<u8> {
    (0..8).filter(|q| mask >> q & 1 == 1).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const CFG: &str = "sgs 105920 0x3F # 00111111\nsgs 12480 0x80 # 10000000\n# c\n\
                       sgs 669120 0x3F\nsgs 12480 0x40\n";

    #[test]
    fn parse_and_query() {
        let e = parse_cfg(CFG).unwrap();
        assert_eq!(e.len(), 4);
        assert_eq!(e[1], GclEntry { interval_ns: 12480, gate_mask: 0x80 });
        let g = Gcl::new(e, 800_000).unwrap();
        assert_eq!(g.entry_at_phase(0), 0);
        assert_eq!(g.entry_at_phase(105_920), 1);
        assert_eq!(g.entry_at_phase(800_000 + 105_919), 0);
        assert_eq!(g.open_until(7, 110_000), Some(118_400));
        assert_eq!(g.open_until(7, 0), None);
        // queue 0 is open in entries 0 and 2 -> two windows
        let w = g.queue_windows(0);
        assert_eq!(w.len(), 2);
        // queue 6 window is the last entry
        assert_eq!(g.queue_windows(6), vec![QueueWindow { queue: 6, start: 787_520, end: 800_000 }]);
    }

    #[test]
    fn wrap_merge() {
        let e = parse_cfg("sgs 100 0x01\nsgs 800 0x02\nsgs 100 0x01").unwrap();
        let g = Gcl::new(e, 1000).unwrap();
        assert_eq!(g.queue_windows(0), vec![QueueWindow { queue: 0, start: 900, end: 1100 }]);
        assert_eq!(g.open_until(0, 950), Some(1100));
        assert_eq!(g.open_until(0, 1050), Some(1100));
    }

    #[test]
    fn rdocl_format_and_rounding() {
        let e = parse_cfg("sgs  16640  0x7F\nsgs  12480  0x40\n").unwrap();
        assert_eq!(e[0].gate_mask, 0x7F);
        let r = round_to_tick(&parse_cfg("sgs 7592.0 0x3F\nsgs 408 0x80").unwrap(), 320, 8000).unwrap();
        assert_eq!(r, vec![GclEntry { interval_ns: 7680, gate_mask: 0x3F }, GclEntry { interval_ns: 320, gate_mask: 0x80 }]);
    }
}
