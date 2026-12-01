//! Reading the real switches: clock, PTP state, and the gate configuration actually running.
//!
//! [`SshProbe`] keeps one `ssh <user>@<switch> sh` session open per switch (the switches' sshd
//! throttles rapid reconnects, and a warm channel gives the tightest clock brackets) and talks
//! to the TTTech DE-IP tooling through it:
//!
//! | what | how |
//! |---|---|
//! | switch clock | `read -r t < /sys/class/net/<if>/ieee8021ST/CurrentTime` (shell builtin, no fork) |
//! | PTP | `deptp_tool --get-current-dataset` (offset-from-master-ns, steps-removed) |
//! | gate config | `ieee8021ST/{GateEnabled,OperCycleTime,ConfigChangeTime,...}` + `tsntool st rdocl` |

use std::io::{BufRead, BufReader, Write};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::time::Duration;

use anyhow::{anyhow, bail, Context, Result};
use serde::{Deserialize, Serialize};

use crate::gcl::{parse_cfg, GclEntry};
use crate::time::{now_tai, parse_cycle_fraction, parse_sec_nsec, Ns};

/// What a switch reports about one TAS port.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PortSnapshot {
    pub iface: String,
    pub gate_enabled: bool,
    pub config_pending: bool,
    pub cycle_ns: Ns,
    /// When the current OperControlList took effect, switch-local TAI ns: the gate grid anchor.
    pub config_change_time: Ns,
    pub tick_ns: Option<Ns>,
    pub oper_list: Vec<GclEntry>,
    /// The schedule loaded with `tsntool st wrcl` (AdminControlList) and its cycle/base time.
    /// It becomes the running one when `configure` activates it.
    #[serde(default)]
    pub admin_list: Vec<GclEntry>,
    #[serde(default)]
    pub admin_cycle_ns: Ns,
    /// Requested switch time, switch-local TAI ns (0 = none; these switches always report 0).
    #[serde(default)]
    pub admin_base_time: Ns,
    /// Times the switch rejected a requested base time and applied the change at once.
    #[serde(default)]
    pub config_change_error: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PtpStatus {
    /// CNC time the dataset was read.
    pub t_ref: Ns,
    pub offset_from_master_ns: i64,
    pub steps_removed: i64,
    pub mean_path_delay_ns: i64,
    pub source_clock_id: String,
}

impl PtpStatus {
    /// steps-removed 0 on a switch means it is not following any master.
    pub fn locked(&self) -> bool {
        self.steps_removed > 0
    }
}

/// Anything that can observe a switch. Implemented over SSH for the testbed; tests and
/// simulations can plug in their own.
pub trait SwitchProbe: Send {
    /// `n` clock brackets `(t_send_ref, t_switch, t_recv_ref)` against `iface`'s CurrentTime.
    fn clock_samples(&mut self, iface: &str, n: usize) -> Result<Vec<(Ns, Ns, Ns)>>;
    fn ptp_status(&mut self) -> Result<PtpStatus>;
    fn port_snapshot(&mut self, iface: &str) -> Result<PortSnapshot>;
    /// Every port named `<prefix>p<n>` that has 802.1Qbv support (`ieee8021ST`), sorted.
    fn list_tas_ifaces(&mut self, prefix: &str) -> Result<Vec<String>>;
}

pub struct SshProbe {
    target: String,
    child: Child,
    stdin: ChildStdin,
    lines: Receiver<String>,
    seq: u64,
    pub timeout: Duration,
}

impl SshProbe {
    pub fn connect(user: &str, host: &str) -> Result<Self> {
        let target = format!("{user}@{host}");
        let mut child = Command::new("ssh")
            .args([
                "-T",
                "-o", "BatchMode=yes",
                "-o", "ConnectTimeout=8",
                "-o", "ServerAliveInterval=5",
                "-o", "ServerAliveCountMax=3",
                &target,
                "sh",
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .context("spawning ssh")?;
        let stdin = child.stdin.take().unwrap();
        let stdout = child.stdout.take().unwrap();
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if tx.send(line).is_err() {
                    break;
                }
            }
        });
        let mut p = SshProbe { target, child, stdin, lines: rx, seq: 0, timeout: Duration::from_secs(10) };
        p.exec("true").with_context(|| format!("connecting to {}", p.target))?;
        p.timeout = Duration::from_secs(5);
        Ok(p)
    }

    fn recv(&self) -> Result<String> {
        match self.lines.recv_timeout(self.timeout) {
            Ok(l) => Ok(l),
            Err(RecvTimeoutError::Timeout) => bail!("{}: timed out", self.target),
            Err(RecvTimeoutError::Disconnected) => bail!("{}: ssh session closed", self.target),
        }
    }

    /// Run a shell command in the persistent session; returns its stdout lines.
    pub fn exec(&mut self, cmd: &str) -> Result<Vec<String>> {
        self.seq += 1;
        let marker = format!("__TWIN_END_{}__", self.seq);
        writeln!(self.stdin, "{cmd}\necho {marker}")?;
        self.stdin.flush()?;
        let mut out = Vec::new();
        loop {
            let l = self.recv()?;
            if l == marker {
                return Ok(out);
            }
            out.push(l);
        }
    }
}

impl Drop for SshProbe {
    fn drop(&mut self) {
        let _ = writeln!(self.stdin, "exit");
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn st_path(iface: &str, f: &str) -> String {
    format!("/sys/class/net/{iface}/ieee8021ST/{f}")
}

impl SwitchProbe for SshProbe {
    fn list_tas_ifaces(&mut self, prefix: &str) -> Result<Vec<String>> {
        if !prefix.chars().all(|c| c.is_ascii_alphanumeric()) {
            bail!("bad port prefix {prefix:?}");
        }
        let lines = self.exec(&format!(
            "for d in /sys/class/net/{prefix}p*; do [ -d \"$d/ieee8021ST\" ] && echo \"${{d##*/}}\"; done; true"
        ))?;
        Ok(parse_iface_list(&lines, prefix))
    }

    fn clock_samples(&mut self, iface: &str, n: usize) -> Result<Vec<(Ns, Ns, Ns)>> {
        if !iface.chars().all(|c| c.is_ascii_alphanumeric()) {
            bail!("bad iface {iface:?}");
        }
        let cmd = format!("read -r t < {}; echo \"T $t\"\n", st_path(iface, "CurrentTime"));
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            let t1 = now_tai();
            self.stdin.write_all(cmd.as_bytes())?;
            self.stdin.flush()?;
            let line = self.recv()?;
            let t3 = now_tai();
            let v = line.strip_prefix("T ").ok_or_else(|| anyhow!("{}: unexpected reply {line:?}", self.target))?;
            out.push((t1, parse_sec_nsec(v)?, t3));
        }
        Ok(out)
    }

    fn ptp_status(&mut self) -> Result<PtpStatus> {
        let t1 = now_tai();
        let lines = self.exec("deptp_tool --get-current-dataset 2>&1")?;
        let t3 = now_tai();
        parse_deptp(&lines, t1 + (t3 - t1) / 2)
    }

    fn port_snapshot(&mut self, iface: &str) -> Result<PortSnapshot> {
        if !iface.chars().all(|c| c.is_ascii_alphanumeric()) {
            bail!("bad iface {iface:?}");
        }
        let mut cmd = String::new();
        for (k, f) in [
            ("GE", "GateEnabled"),
            ("CP", "ConfigPending"),
            ("CT", "OperCycleTime"),
            ("CCT", "ConfigChangeTime"),
            ("TG", "TickGranularity"),
            ("ACT", "AdminCycleTime"),
            ("ABT", "AdminBaseTime"),
            ("CE", "ConfigChangeError"),
        ] {
            cmd += &format!("echo \"{k} $(cat {} 2>/dev/null)\"; ", st_path(iface, f));
        }
        cmd += &format!("echo '== OCL'; tsntool st rdocl {iface} 2>/dev/null; echo '== ACL'; tsntool st rdacl {iface} 2>/dev/null");
        let lines = self.exec(&cmd)?;
        parse_port_snapshot(iface, &lines)
    }
}

/// Keep `<prefix>p<n>` names, sorted by port number.
pub fn parse_iface_list(lines: &[String], prefix: &str) -> Vec<String> {
    let mut v: Vec<(u32, String)> = lines
        .iter()
        .map(|l| l.trim())
        .filter_map(|l| Some((l.strip_prefix(prefix)?.strip_prefix('p')?.parse().ok()?, l.to_string())))
        .collect();
    v.sort();
    v.into_iter().map(|(_, n)| n).collect()
}

pub fn parse_deptp(lines: &[String], t_ref: Ns) -> Result<PtpStatus> {
    let mut st = PtpStatus { t_ref, offset_from_master_ns: 0, steps_removed: -1, mean_path_delay_ns: 0, source_clock_id: String::new() };
    let mut have_offset = false;
    for l in lines {
        let mut it = l.split_whitespace();
        let (Some(k), Some(v)) = (it.next(), it.next()) else { continue };
        match k {
            "offset-from-master-ns" => {
                st.offset_from_master_ns = v.parse()?;
                have_offset = true;
            }
            "steps-removed" => st.steps_removed = v.parse()?,
            "mean-path-delay-ns" => st.mean_path_delay_ns = v.parse()?,
            "source-clock-id" => st.source_clock_id = v.to_string(),
            _ => {}
        }
    }
    if !have_offset {
        bail!("deptp_tool output has no offset-from-master-ns: {:?}", lines.join(" | "));
    }
    Ok(st)
}

pub fn parse_port_snapshot(iface: &str, lines: &[String]) -> Result<PortSnapshot> {
    let mut kv = std::collections::HashMap::new();
    let (mut sgs, mut asgs) = (String::new(), String::new());
    let mut in_admin = false;
    for l in lines {
        if l.trim() == "== OCL" {
            in_admin = false;
        } else if l.trim() == "== ACL" {
            in_admin = true;
        } else if l.trim_start().starts_with("sgs") {
            let buf = if in_admin { &mut asgs } else { &mut sgs };
            buf.push_str(l);
            buf.push('\n');
        } else if let Some((k, v)) = l.split_once(' ') {
            kv.insert(k.to_string(), v.trim().to_string());
        }
    }
    let get = |k: &str| kv.get(k).filter(|v| !v.is_empty()).ok_or_else(|| anyhow!("could not read {k}"));
    let gate_enabled = get("GE")? == "1";
    // A port that never had a schedule has GateEnabled 0, no OperCycleTime file and
    // ConfigChangeTime 0: report it as "gates disabled" rather than failing.
    let (cycle_ns, cct) = match (get("CT"), gate_enabled) {
        (Ok(ct), _) => (parse_cycle_fraction(ct)?, parse_sec_nsec(get("CCT")?)?),
        (Err(_), false) => (0, 0),
        (Err(e), true) => return Err(e),
    };
    Ok(PortSnapshot {
        iface: iface.to_string(),
        gate_enabled,
        config_pending: kv.get("CP").map(|v| v == "1").unwrap_or(false),
        cycle_ns,
        config_change_time: cct,
        // sysfs reports TickGranularity in 1/10 ns
        tick_ns: kv.get("TG").and_then(|v| v.parse::<i64>().ok()).map(|t| t / 10),
        oper_list: parse_cfg(&sgs)?,
        admin_list: parse_cfg(&asgs)?,
        admin_cycle_ns: kv.get("ACT").and_then(|v| parse_cycle_fraction(v).ok()).unwrap_or(0),
        admin_base_time: kv.get("ABT").and_then(|v| parse_sec_nsec(v).ok()).unwrap_or(0),
        config_change_error: kv.get("CE").and_then(|v| v.parse().ok()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(v: &[&str]) -> Vec<String> {
        v.iter().map(|x| x.to_string()).collect()
    }

    #[test]
    fn deptp() {
        let l = s(&["source-clock-id                  00:80:82:ff:fe:87:d3:26", "steps-removed                    8",
                    "offset-from-master-ns            -62", "mean-path-delay-ns               0", "", "success"]);
        let p = parse_deptp(&l, 5).unwrap();
        assert_eq!(p.offset_from_master_ns, -62);
        assert_eq!(p.steps_removed, 8);
        assert!(p.locked());
    }

    #[test]
    fn snapshot() {
        let l = s(&["GE 1", "CP 0", "CT 1/1250", "CCT 1795108195.822399751", "TG 3200", "sgs  16640  0x7F", "sgs  783360  0x40"]);
        let p = parse_port_snapshot("sw0p4", &l).unwrap();
        assert!(p.gate_enabled);
        assert_eq!(p.cycle_ns, 800_000);
        assert_eq!(p.tick_ns, Some(320));
        assert_eq!(p.config_change_time, 1_795_108_195_822_399_751);
        assert_eq!(p.oper_list.len(), 2);
    }

    #[test]
    fn iface_list() {
        let l = s(&["sw0p10", "sw0p2", "sw0ep", "sw0p1", "eth0", "sw0p*"]);
        assert_eq!(parse_iface_list(&l, "sw0"), vec!["sw0p1", "sw0p2", "sw0p10"]);
    }

    #[test]
    fn snapshot_with_staged_list() {
        let l = s(&["GE 1", "CP 0", "CT 1/1250", "CCT 1795108195.822399751", "TG 3200", "ACT 1/1000", "ABT 0.000000000", "CE 7",
                    "== OCL", "sgs  16640  0x7F", "sgs  783360  0x40", "== ACL", "sgs  500000  0x3F", "sgs  500000  0x80"]);
        let p = parse_port_snapshot("sw0p4", &l).unwrap();
        assert_eq!(p.oper_list.len(), 2);
        assert_eq!(p.oper_list[0].interval_ns, 16_640);
        assert_eq!(p.admin_list[1].gate_mask, 0x80);
        assert_eq!(p.admin_cycle_ns, 1_000_000);
        assert_eq!(p.admin_base_time, 0);
        assert_eq!(p.config_change_error, Some(7));
    }

    #[test]
    fn unconfigured_port() {
        let l = s(&["GE 0", "CP 0", "CT ", "CCT 0.000000000", "TG 3200"]);
        let p = parse_port_snapshot("sw0p2", &l).unwrap();
        assert!(!p.gate_enabled);
        assert_eq!(p.cycle_ns, 0);
        assert!(p.oper_list.is_empty());
        assert!(parse_port_snapshot("sw0p2", &s(&["GE 1", "CT "])).is_err());
    }
}
