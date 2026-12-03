//! Loading what the CNC already knows offline: a schedule package
//! (`schedule.json`, `gcl/<switch>-<port>.cfg`, optional `basetime.json`) and the topology file.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use anyhow::{bail, Context, Result};
use serde::{Deserialize, Serialize};

use crate::gcl::{parse_cfg, GclEntry};
use crate::time::Ns;

fn d_rate() -> u64 { 1_000_000_000 }
fn d_tick() -> Ns { 320 }
fn d_overhead() -> u64 { 20 }
fn d_tt() -> Vec<u8> { vec![6, 7] }
fn d_be_mask() -> u8 { 0x3F }

/// The `hw` block of `schedule.json` (only fields the twin uses; the rest are ignored).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HwParams {
    #[serde(default = "d_rate")]
    pub link_rate_bps: u64,
    #[serde(default = "d_tick")]
    pub t_tick_ns: Ns,
    #[serde(default = "d_overhead")]
    pub frame_overhead_bytes: u64,
    #[serde(default = "d_tt")]
    pub tt_queues: Vec<u8>,
    #[serde(default = "d_be_mask")]
    pub be_queue_mask: u8,
    #[serde(default)]
    pub store_and_forward: bool,
}

impl Default for HwParams {
    fn default() -> Self {
        HwParams {
            link_rate_bps: d_rate(),
            t_tick_ns: d_tick(),
            frame_overhead_bytes: d_overhead(),
            tt_queues: d_tt(),
            be_queue_mask: d_be_mask(),
            store_and_forward: true,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Hop {
    /// Egress port, `<node>-p<n>`, e.g. `sw02-p4` (the first hop is the talker's NIC, `S1-p0`).
    pub port: String,
    pub queue: u8,
    /// Window open phase reserved for this flow at this hop (ns into its period/cycle).
    pub psi_ns: Ns,
    /// Reserved window length.
    pub delta_ns: Ns,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Flow {
    pub id: i64,
    #[serde(default)]
    pub src: String,
    #[serde(default)]
    pub dst: String,
    #[serde(default)]
    pub route: Vec<String>,
    /// Payload size in bytes (frame overhead from `hw.frame_overhead_bytes` is added on top).
    pub size: u64,
    pub period: Ns,
    #[serde(default)]
    pub deadline: Ns,
    #[serde(default)]
    pub pcp: u8,
    #[serde(default)]
    pub scheduled: bool,
    #[serde(default)]
    pub hops: Vec<Hop>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Schedule {
    pub cycle_ns: Ns,
    #[serde(default)]
    pub hw: HwParams,
    #[serde(default)]
    pub flows: Vec<Flow>,
}

impl Schedule {
    /// Scheduled flows that actually have a route through the network.
    pub fn active_flows(&self) -> impl Iterator<Item = &Flow> {
        self.flows.iter().filter(|f| f.scheduled && !f.hops.is_empty())
    }

    /// Wire time of one frame of `flow` on a link of this schedule's rate.
    pub fn tx_ns(&self, flow: &Flow) -> Ns {
        let bits = (flow.size + self.hw.frame_overhead_bytes) * 8;
        ((bits as u128 * 1_000_000_000).div_ceil(self.hw.link_rate_bps as u128)) as Ns
    }
}

/// `basetime.json` written by `deploy-GCL/configure_gcl.py --apply`: the gate grid read back
/// from the switches' `ConfigChangeTime`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BaseTime {
    pub basetime_ns: Ns,
    pub cycle_ns: Ns,
    /// `"<switch>/<iface>"` -> offset of that port's grid from `basetime_ns`, folded to ±cycle/2.
    #[serde(default)]
    pub port_offsets_ns: BTreeMap<String, Ns>,
}

/// A port name `sw02-p4` split into switch `sw02`, port `p4`.
pub fn split_port(name: &str) -> Option<(&str, &str)> {
    let (sw, p) = name.rsplit_once('-')?;
    if p.starts_with('p') && p[1..].chars().all(|c| c.is_ascii_digit()) && !p[1..].is_empty() {
        Some((sw, p))
    } else {
        None
    }
}

/// Everything loaded from a package directory.
#[derive(Debug, Clone)]
pub struct Package {
    pub dir: PathBuf,
    pub schedule: Schedule,
    /// `sw02-p4` -> entries as written by the scheduler (not yet tick-rounded).
    pub gcls: BTreeMap<String, Vec<GclEntry>>,
    pub basetime: Option<BaseTime>,
}

impl Package {
    pub fn load(dir: &Path) -> Result<Self> {
        let sched_path = dir.join("schedule.json");
        let schedule: Schedule = serde_json::from_str(
            &std::fs::read_to_string(&sched_path).with_context(|| format!("reading {}", sched_path.display()))?,
        )
        .with_context(|| format!("parsing {}", sched_path.display()))?;

        let gcl_dir = dir.join("gcl");
        let mut gcls = BTreeMap::new();
        let rd = std::fs::read_dir(&gcl_dir).with_context(|| format!("reading {}", gcl_dir.display()))?;
        for ent in rd {
            let path = ent?.path();
            let Some(name) = path.file_name().and_then(|n| n.to_str()) else { continue };
            let Some(stem) = name.strip_suffix(".cfg") else { continue };
            if split_port(stem).is_none() {
                continue;
            }
            let text = std::fs::read_to_string(&path)?;
            let entries = parse_cfg(&text).with_context(|| format!("parsing {}", path.display()))?;
            gcls.insert(stem.to_string(), entries);
        }
        if gcls.is_empty() {
            bail!("no <switch>-p<n>.cfg files in {}", gcl_dir.display());
        }

        let bt_path = dir.join("basetime.json");
        let basetime = if bt_path.exists() {
            Some(serde_json::from_str(&std::fs::read_to_string(&bt_path)?).with_context(|| format!("parsing {}", bt_path.display()))?)
        } else {
            None
        };
        Ok(Package { dir: dir.to_path_buf(), schedule, gcls, basetime })
    }
}

/// A switch entry from the topology JSON. Passwords are deliberately not deserialized: the
/// twin only talks to switches over key/none-auth `ssh` from the CNC.
#[derive(Debug, Clone, Deserialize)]
pub struct TopoNode {
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub ip: String,
    #[serde(default)]
    pub username: String,
    /// Cabling: switches `{pN: {node, port?}}`, end stations `{node, port}`.
    #[serde(default)]
    pub links: serde_json::Value,
}

pub fn load_topology(path: &Path) -> Result<BTreeMap<String, TopoNode>> {
    let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    serde_json::from_str(&text).with_context(|| format!("parsing {}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ports() {
        assert_eq!(split_port("sw02-p4"), Some(("sw02", "p4")));
        assert_eq!(split_port("S1-p0"), Some(("S1", "p0")));
        assert_eq!(split_port("sw02"), None);
        assert_eq!(split_port("sw02-px"), None);
    }

    #[test]
    fn tx_time() {
        let s = Schedule { cycle_ns: 800_000, hw: HwParams::default(), flows: vec![] };
        let f = Flow { id: 1, src: "".into(), dst: "".into(), route: vec![], size: 200, period: 200_000, deadline: 0, pcp: 6, scheduled: true, hops: vec![] };
        assert_eq!(s.tx_ns(&f), 1760);
    }
}
