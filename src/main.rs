use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::mpsc;
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use clap::{Args, Parser, Subcommand};

use tsn_twin::clock::bracket_observation;
use tsn_twin::package::{load_topology, Package};
use tsn_twin::probe::{PortSnapshot, PtpStatus, SshProbe, SwitchProbe};
use tsn_twin::replay::ReplayParams;
use tsn_twin::time::{fmt_sec_nsec, now_tai, parse_duration, parse_user_time, Ns};
use tsn_twin::twin::{Activity, GclSource, NetworkTwin, PortState};

#[derive(Parser)]
#[command(name = "tsn-twin", version, about = "CNC digital twin of the TSN switches: exact gate-window timing with live clock-drift tracking")]
struct Cli {
    #[command(flatten)]
    common: Common,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Args)]
struct Common {
    /// Schedule package directory (schedule.json + gcl/*.cfg [+ basetime.json]). Optional: without
    /// it the twin is built from what the switches report (windows, clocks), with no frame predictions
    #[arg(long, global = true)]
    pkg: Option<PathBuf>,
    /// Topology JSON (switch IPs/usernames; passwords are never read)
    #[arg(long, global = true)]
    topology: Option<PathBuf>,
    /// Twin state file: live-learned clocks/GCLs/anchors. `sync` writes it, queries read it.
    #[arg(long, global = true)]
    state: Option<PathBuf>,
    /// Hardware gate tick (TickGranularity), ns
    #[arg(long, global = true, default_value_t = 320)]
    tick_ns: Ns,
    /// Switch port device prefix (sw0 -> sw0p4)
    #[arg(long, global = true, default_value = "sw0")]
    port_prefix: String,
    /// Replay: per-hop rx+relay delay beyond the frame time, ns
    #[arg(long, global = true, default_value_t = 3000)]
    hop_delay_ns: Ns,
    /// Replay: a frame never starts within this long of its gate closing, ns
    #[arg(long, global = true, default_value_t = 2400)]
    guard_ns: Ns,
    /// Print JSON instead of tables
    #[arg(long, global = true)]
    json: bool,
}

#[derive(Subcommand)]
enum Cmd {
    /// Summarize the twin: switches, ports, GCL source, anchors, predicted frames and flows
    Show,
    /// State of every (or one) port at an instant: open gates, frame on the wire, next change
    State {
        /// `now`, `now+5ms`, or TAI `<sec>.<nsec>`
        #[arg(long, default_value = "now")]
        at: String,
        #[arg(long)]
        port: Option<String>,
    },
    /// Concrete gate windows of a port on the CNC timeline
    Windows {
        #[arg(long)]
        port: String,
        #[arg(long, default_value = "now")]
        from: String,
        /// Span to list (e.g. 2ms); default one cycle
        #[arg(long)]
        duration: Option<String>,
        /// Only this queue's merged open windows
        #[arg(long)]
        queue: Option<u8>,
        #[arg(long, default_value_t = 200)]
        limit: usize,
    },
    /// Steady-state frames a port transmits each cycle (forwarding replay)
    Frames {
        #[arg(long)]
        port: String,
    },
    /// Continuously sync the twin with the live switches and track clock drift
    Sync {
        /// Seconds between rounds
        #[arg(long, default_value = "1s")]
        interval: String,
        /// Stop after this many rounds (default: run until killed)
        #[arg(long)]
        rounds: Option<u64>,
        /// Clock brackets per round (min-RTT one is used)
        #[arg(long, default_value_t = 8)]
        samples: usize,
        /// Re-read gate config every N rounds (1 = catch staged schedules and switchovers within a round)
        #[arg(long, default_value_t = 1)]
        gcl_every: u64,
        /// CNC's own offset from the PTP grandmaster, ns (0: CNC assumed at GM time)
        #[arg(long, default_value_t = 0.0)]
        cnc_ptp_offset_ns: f64,
        /// 1σ of a PTP offset observation, ns
        #[arg(long, default_value_t = 50.0)]
        ptp_sigma_ns: f64,
        /// Known one-way asymmetry of the SSH clock bracket, ns (testbed: ~150000)
        #[arg(long, default_value_t = 0.0)]
        bracket_asym_ns: f64,
        /// Don't use the SSH bracket as a clock observation (report it only)
        #[arg(long)]
        no_bracket: bool,
        /// Only these switches
        #[arg(long, num_args = 1..)]
        only: Vec<String>,
        /// Also print the window every gated port has open right now, each round
        #[arg(long)]
        windows: bool,
    },
    /// Runtime reconfiguration: staged (loaded, not yet running) schedules and past switchovers,
    /// grouped into waves (one deploy = one wave)
    Reconfig {
        /// Switchovers further apart than this start a new wave (a deploy takes < 1 s here)
        #[arg(long, default_value = "5s")]
        gap: String,
        /// Show only the last N waves
        #[arg(long, default_value_t = 5)]
        last: usize,
    },
    /// Compare the twin's predictions with real traffic (run_experiment.py --packet-log results)
    Compare {
        /// Results folder holding packets_<node>.rx
        #[arg(long)]
        results: PathBuf,
        /// Also list every flow
        #[arg(short, long)]
        verbose: bool,
    },
    /// Feed one observed egress time of a flow's frame to refine a port's phase (needs --state)
    Observe {
        #[arg(long)]
        port: String,
        #[arg(long)]
        flow: i64,
        /// Observed transmission start, TAI `<sec>.<nsec>` on the CNC timeline
        #[arg(long)]
        at: String,
        #[arg(long, default_value_t = 100.0)]
        sigma_ns: f64,
    },
    /// Write the twin's current state as an OMNeT++/INET TSN simulation (needs --topology)
    ExportOmnet {
        /// Output folder for <network>.ned and omnetpp.ini
        #[arg(long)]
        out: PathBuf,
        /// CNC time that becomes simulation time 0: `now`, `now+5ms`, or TAI `<sec>.<nsec>`
        #[arg(long, default_value = "now")]
        at: String,
        /// Simulated time to run
        #[arg(long, default_value = "100ms")]
        sim_time: String,
        /// NED network name
        #[arg(long, default_value = "TsnTwin")]
        network: String,
    },
}

static NO_FLOWS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn build(c: &Common) -> Result<NetworkTwin> {
    let topo = c.topology.as_ref().map(|p| load_topology(p)).transpose()?;
    let rp = ReplayParams { hop_delay_ns: c.hop_delay_ns, guard_ns: c.guard_ns, ..Default::default() };
    let mut twin = match &c.pkg {
        Some(dir) => NetworkTwin::from_package(&Package::load(dir)?, topo.as_ref(), c.tick_ns, &c.port_prefix, rp)?,
        None => NetworkTwin::from_topology(topo.as_ref(), c.tick_ns, &c.port_prefix, rp),
    };
    NO_FLOWS.store(!twin.has_flows(), std::sync::atomic::Ordering::Relaxed);
    if let Some(st) = &c.state {
        if st.exists() {
            twin.load_state(st)?;
        }
    }
    if c.pkg.is_none() && c.state.is_none() && c.topology.is_none() {
        bail!("give --pkg, or --topology (for sync) / --state (for queries) to build the twin from the switches");
    }
    Ok(twin)
}

/// Commands that predict frames need the package's flows.
fn need_pkg(c: &Common, what: &str) -> Result<()> {
    if c.pkg.is_none() {
        bail!("{what} needs --pkg: the flows come from the package's schedule.json; the switches don't know them");
    }
    Ok(())
}

fn us(ns: f64) -> String {
    format!("{:.3}", ns / 1000.0)
}

fn activity_str(a: &Activity, t: Ns) -> String {
    match a {
        Activity::GatesDisabled => "gates disabled (all queues open)".into(),
        Activity::TtFrame { flow_id, queue, pcp, start_ref, end_ref, .. } => format!(
            "TT frame flow {flow_id} (q{queue}, pcp {pcp}) on wire, {} .. +{} us",
            us((start_ref - t) as f64),
            us((end_ref - t) as f64)
        ),
        Activity::TtReservedIdle { queue, flows } => format!("TT window q{queue} reserved for flows {flows:?}, wire idle"),
        Activity::BestEffort { queues } => format!("best-effort window (q{queues:?})"),
        Activity::TtOpenUnused { queues } if NO_FLOWS.load(std::sync::atomic::Ordering::Relaxed) => {
            format!("TT gates {queues:?} open (add --pkg to see frames)")
        }
        Activity::TtOpenUnused { queues } => format!("TT gates {queues:?} open, nothing scheduled"),
        Activity::Closed => "all gates closed".into(),
    }
}

fn print_state(s: &PortState) {
    println!(
        "{:<9} cyc {:>8} phase {:>7.3}us  entry {:>3} mask {:#04x}  opened {:>9}us closes {:>9}us  ±{:.0}ns  {}",
        s.port,
        s.cycle_index,
        s.phase_ns as f64 / 1000.0,
        s.entry_index,
        s.gate_mask,
        us((s.entry_open_ref - s.t_ref) as f64),
        format!("+{}", us((s.entry_close_ref - s.t_ref) as f64)),
        s.sigma_ns,
        activity_str(&s.activity, s.t_ref)
    );
}

fn main() -> Result<()> {
    // behave like a normal CLI when piped into `head`
    unsafe { libc::signal(libc::SIGPIPE, libc::SIG_DFL) };
    let cli = Cli::parse();
    let c = &cli.common;
    match &cli.cmd {
        Cmd::Show => {
            let twin = build(c)?;
            if twin.has_flows() {
                println!("cycle {} ns, tick {} ns, TT queues {:?}", twin.cycle_ns(), twin.tick_ns, twin.hw().tt_queues);
            } else {
                println!("no package: gate windows and clocks from the switches only (add --pkg for frames and flows)");
            }
            for s in twin.switches.values() {
                let ptp = s.ptp.as_ref().map(|p| format!("ptp ofm {} ns, steps {}", p.offset_from_master_ns, p.steps_removed)).unwrap_or_else(|| "ptp ?".into());
                println!(
                    "\n{} ({}) clock offset {:.0} ns ±{:.0}, drift {:.2} ppb, {}",
                    s.name, if s.ip.is_empty() { "no ip" } else { &s.ip },
                    s.clock.offset_at(now_tai()), s.clock.sigma_at(now_tai()), s.clock.drift_ppb(), ptp
                );
                for p in s.ports.values() {
                    let tt: Vec<String> = twin.hw().tt_queues.iter().map(|&q| format!("q{q}:{}", p.gcl.queue_windows(q).len())).collect();
                    println!(
                        "  {:<9} {:<6} {:>3} entries  {:<7} anchor {}  TT windows {}  frames/cycle {}  reservations {}",
                        p.name, p.iface, p.gcl.len(),
                        if !p.gate_enabled { "disabled" } else { match p.source { GclSource::Package => "package", GclSource::Live => "live" } },
                        p.anchor_local.map(fmt_sec_nsec).unwrap_or_else(|| "unknown".into()),
                        tt.join(" "), p.frames.len(), p.reservations.len()
                    );
                    if let Some(st) = &p.staged {
                        println!("      STAGED: {} entries, cycle {} ns, not yet running", st.entries.len(), st.cycle_ns);
                    }
                }
            }
            if !twin.has_flows() {
                return Ok(());
            }
            println!("\nflows (replay, hop delay {} ns, guard {} ns):", c.hop_delay_ns, c.guard_ns);
            let deadline: BTreeMap<i64, Ns> = twin.schedule.active_flows().map(|f| (f.id, f.deadline)).collect();
            for (id, (sent, recv, worst)) in &twin.replay.per_flow {
                let dl = deadline.get(id).copied().unwrap_or(0);
                let flag = if *recv < *sent && *recv == 0 { "  LOST" } else if dl > 0 && *worst > dl { "  MISS" } else { "" };
                println!("  flow {id:>8}: {recv}/{sent} delivered, worst {} us (deadline {} us){flag}", us(*worst as f64), us(dl as f64));
            }
            if !twin.replay.ungated_ports.is_empty() {
                println!("  (ports on routes with no GCL, flows through them not replayed: {:?})", twin.replay.ungated_ports);
            }
        }
        Cmd::State { at, port } => {
            let twin = build(c)?;
            let t = parse_user_time(at)?;
            let states = match port {
                Some(p) => vec![twin.port_state(p, t)?],
                None => twin.snapshot(t),
            };
            if c.json {
                println!("{}", serde_json::to_string_pretty(&states)?);
            } else {
                println!("t = {} TAI (CNC clock)", fmt_sec_nsec(t));
                if states.is_empty() {
                    println!("no port has a known gate grid anchor: add basetime.json to the package or run `sync` with --state");
                }
                for s in &states {
                    print_state(s);
                }
            }
        }
        Cmd::Windows { port, from, duration, queue, limit } => {
            let twin = build(c)?;
            let t0 = parse_user_time(from)?;
            let span = match duration.as_deref() {
                Some(d) => parse_duration(d)?,
                None => twin.port(port)?.1.gcl.cycle_ns, // one cycle of that port
            };
            let w = twin.windows(port, t0, t0 + span, *queue, *limit)?;
            if c.json {
                println!("{}", serde_json::to_string_pretty(&w)?);
            } else {
                println!("{port} windows from {} TAI (CNC clock), times relative to it:", fmt_sec_nsec(t0));
                println!("{:>8} {:>5} {:>6} {:>12} {:>12} {:>10} {:>7}  frames", "cycle", "entry", "mask", "open(us)", "close(us)", "len(us)", "±ns");
                for x in &w {
                    let fr: Vec<String> = x.frames.iter().map(|(f, q, t)| format!("flow {f} q{q} @{}us", us((t - t0) as f64))).collect();
                    println!(
                        "{:>8} {:>5} {:>#6x} {:>12} {:>12} {:>10} {:>7.0}  {}",
                        x.cycle_index,
                        x.entry_index.map(|i| i.to_string()).unwrap_or("-".into()),
                        x.gate_mask,
                        us((x.open_ref - t0) as f64),
                        us((x.close_ref - t0) as f64),
                        us((x.close_ref - x.open_ref) as f64),
                        x.sigma_ns,
                        fr.join(", ")
                    );
                }
            }
        }
        Cmd::Frames { port } => {
            need_pkg(c, "frames")?;
            let twin = build(c)?;
            let (_, p) = twin.port(port)?;
            if c.json {
                println!("{}", serde_json::to_string_pretty(&p.frames)?);
            } else {
                println!("{port}: {} frames per {} ns cycle", p.frames.len(), twin.cycle_ns());
                let cyc = twin.cycle_ns();
                println!("  {:>11}  {:>9}  {:>13}  queue  hop  vs planned window (psi)", "start", "wire", "flow");
                for f in &p.frames {
                    // signed distance to the nearest planned window of the same flow on this port
                    let d = p
                        .reservations
                        .iter()
                        .filter(|r| r.flow_id == f.flow_id)
                        .map(|r| {
                            let d = (f.start_phase - r.start_phase).rem_euclid(cyc);
                            let d = if d > cyc / 2 { d - cyc } else { d };
                            (d, r.len)
                        })
                        .min_by_key(|(d, _)| d.abs());
                    let rel = match d {
                        Some((d, len)) if d >= 0 && d < len => format!("inside (+{} us)", us(d as f64)),
                        Some((d, _)) if d < 0 => format!("EARLY {} us", us(d as f64)),
                        Some((d, _)) => format!("LATE +{} us", us(d as f64)),
                        None => "no planned window".into(),
                    };
                    println!(
                        "  {:>9}us  +{:>6}us  flow {:>8}  q{}  pcp {}  {:>3}  {}",
                        us(f.start_phase as f64), us(f.tx_ns as f64), f.flow_id, f.queue, f.pcp, f.hop, rel
                    );
                }
            }
        }
        Cmd::ExportOmnet { out, at, sim_time, network } => {
            let Some(tp) = &c.topology else { bail!("export-omnet needs --topology: the cabling comes from it") };
            let topo = load_topology(tp)?;
            let twin = build(c)?;
            let basetime_ns = match &c.pkg {
                Some(dir) => Package::load(dir)?.basetime.map(|b| b.basetime_ns),
                None => None,
            };
            let opt = tsn_twin::omnet::OmnetOptions {
                network: network.clone(),
                t0_ref: parse_user_time(at)?,
                sim_time_limit: sim_time.clone(),
                hop_delay_ns: c.hop_delay_ns,
                basetime_ns,
            };
            let ex = tsn_twin::omnet::export(&twin, &topo, &opt)?;
            std::fs::create_dir_all(out)?;
            let ned = out.join(format!("{network}.ned"));
            std::fs::write(&ned, &ex.ned)?;
            std::fs::write(out.join("omnetpp.ini"), &ex.ini)?;
            for n in &ex.notes {
                println!("note: {n}");
            }
            println!("wrote {} and {}", ned.display(), out.join("omnetpp.ini").display());
            println!("simulation time 0 = {} TAI (CNC clock)", fmt_sec_nsec(opt.t0_ref));
            println!("run:  cd {} && opp_run -u Cmdenv -l $INET_ROOT/src/INET -n .:$INET_ROOT/src omnetpp.ini", out.display());
        }
        Cmd::Observe { port, flow, at, sigma_ns } => {
            need_pkg(c, "observe")?;
            let Some(st) = &c.state else { bail!("observe needs --state to persist what it learns") };
            let mut twin = build(c)?;
            let t = parse_user_time(at)?;
            match twin.apply_traffic_obs(port, *flow, t, *sigma_ns)? {
                Some(r) => {
                    let (_, p) = twin.port(port)?;
                    println!("{port}: residual {r:.0} ns, phase bias now {:.0} ns ±{:.0}", p.bias_ns, p.bias_var.sqrt());
                    twin.save_state(st)?;
                }
                None => bail!("the twin predicts no frame of flow {flow} on {port}"),
            }
        }
        Cmd::Sync { interval, rounds, samples, gcl_every, cnc_ptp_offset_ns, ptp_sigma_ns, bracket_asym_ns, no_bracket, only, windows } => {
            let mut twin = build(c)?;
            let interval = Duration::from_nanos(parse_duration(interval)?.max(1) as u64);
            sync(&mut twin, c, interval, *rounds, *samples, *gcl_every, *cnc_ptp_offset_ns, *ptp_sigma_ns, *bracket_asym_ns, *no_bracket, only, *windows)?;
        }
        Cmd::Reconfig { gap, last } => {
            let twin = build(c)?;
            reconfig(&twin, parse_duration(gap)?, *last, c.json)?;
        }
        Cmd::Compare { results, verbose } => {
            let twin = build(c)?;
            need_pkg(c, "compare")?;
            let pkg = Package::load(c.pkg.as_ref().unwrap())?;
            let Some(bt) = &pkg.basetime else { bail!("package has no basetime.json (deploy it with configure_gcl.py)") };
            let mut recs = Vec::new();
            for e in std::fs::read_dir(results)? {
                let path = e?.path();
                let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
                if name.starts_with("packets_") && name.ends_with(".rx") {
                    recs.extend(tsn_twin::compare::read_rx_log(&path)?);
                }
            }
            if recs.is_empty() {
                bail!("no packets_*.rx in {} (run run_experiment.py with --packet-log)", results.display());
            }
            let cmp = tsn_twin::compare::compare(&twin, &pkg.schedule, bt.basetime_ns, &recs);
            if c.json {
                println!("{}", serde_json::to_string_pretty(&cmp)?);
            } else {
                print_comparison(&cmp, *verbose);
            }
        }
    }
    Ok(())
}

enum Msg {
    Port(String, PortSnapshot),
    Bracket(String, Vec<(Ns, Ns, Ns)>),
    Ptp(String, PtpStatus),
    Round(String),
    Error(String, String),
}

#[allow(clippy::too_many_arguments)]
fn sync(
    twin: &mut NetworkTwin,
    c: &Common,
    interval: Duration,
    rounds: Option<u64>,
    samples: usize,
    gcl_every: u64,
    cnc_ofs: f64,
    ptp_sigma: f64,
    asym: f64,
    no_bracket: bool,
    only: &[String],
    show_windows: bool,
) -> Result<()> {
    if c.topology.is_none() {
        bail!("sync needs --topology to find the switches");
    }
    let (tx, rx) = mpsc::channel::<Msg>();
    let mut active = Vec::new();
    for s in twin.switches.values() {
        if !only.is_empty() && !only.contains(&s.name) {
            continue;
        }
        if s.ip.is_empty() {
            eprintln!("{}: not in topology, skipped", s.name);
            continue;
        }
        let (name, user, ip) = (s.name.clone(), s.user.clone(), s.ip.clone());
        // start from the package's ports; every gate-config round rediscovers all TAS ports
        let mut ifaces: Vec<String> = s.ports.values().map(|p| p.iface.clone()).collect();
        let prefix = c.port_prefix.clone();
        let tx = tx.clone();
        active.push(name.clone());
        std::thread::spawn(move || {
            let mut round = 0u64;
            loop {
                let mut probe = match SshProbe::connect(&user, &ip) {
                    Ok(p) => p,
                    Err(e) => {
                        let _ = tx.send(Msg::Error(name.clone(), format!("{e:#}")));
                        std::thread::sleep(Duration::from_secs(5));
                        continue;
                    }
                };
                let res: Result<()> = (|| loop {
                    let started = Instant::now();
                    if round % gcl_every.max(1) == 0 {
                        match probe.list_tas_ifaces(&prefix) {
                            Ok(found) if !found.is_empty() => ifaces = found,
                            Ok(_) => tx.send(Msg::Error(name.clone(), format!("no {prefix}p* port with ieee8021ST found")))?,
                            Err(e) => tx.send(Msg::Error(name.clone(), format!("port discovery: {e:#}")))?,
                        }
                        for i in &ifaces {
                            match probe.port_snapshot(i) {
                                Ok(s) => tx.send(Msg::Port(name.clone(), s))?,
                                Err(e) => tx.send(Msg::Error(name.clone(), format!("{i}: {e:#}")))?,
                            }
                        }
                    }
                    // PTP first, so the precise source initializes the clock model
                    tx.send(Msg::Ptp(name.clone(), probe.ptp_status()?))?;
                    let Some(clock_if) = ifaces.first() else { bail!("no TAS port to read the clock from") };
                    tx.send(Msg::Bracket(name.clone(), probe.clock_samples(clock_if, samples)?))?;
                    tx.send(Msg::Round(name.clone()))?;
                    round += 1;
                    if let Some(left) = interval.checked_sub(started.elapsed()) {
                        std::thread::sleep(left);
                    }
                })();
                if let Err(e) = res {
                    if tx.send(Msg::Error(name.clone(), format!("{e:#}"))).is_err() {
                        return; // main loop finished
                    }
                    std::thread::sleep(Duration::from_secs(2));
                }
            }
        });
    }
    drop(tx);
    if active.is_empty() {
        bail!("no switches to sync");
    }
    eprintln!("syncing {} switch(es): {}", active.len(), active.join(" "));

    let mut done: BTreeMap<String, u64> = active.iter().map(|n| (n.clone(), 0)).collect();
    let mut last_rtt: BTreeMap<String, Ns> = BTreeMap::new();
    let mut next_print = Instant::now() + interval;
    loop {
        match rx.recv_timeout(Duration::from_millis(100)) {
            Ok(Msg::Port(sw, snap)) => {
                for e in twin.apply_port_snapshot(&sw, &snap)? {
                    println!("  [event] {e}");
                }
            }
            Ok(Msg::Bracket(sw, smp)) => {
                if let Some(obs) = bracket_observation(&smp, asym) {
                    let min_rtt = smp.iter().map(|s| s.2 - s.0).min().unwrap_or(0);
                    last_rtt.insert(sw.clone(), min_rtt);
                    if no_bracket {
                        // keep the residual visible without feeding the filter
                        if let Some(s) = twin.switches.get_mut(&sw) {
                            s.clock.last_residual_bracket = Some(obs.offset_ns - s.clock.offset_at(obs.t_ref));
                        }
                    } else {
                        for e in twin.apply_clock_obs(&sw, &obs)? {
                            println!("  [event] {e}");
                        }
                    }
                }
            }
            Ok(Msg::Ptp(sw, st)) => {
                for e in twin.apply_ptp(&sw, &st, cnc_ofs, ptp_sigma)? {
                    println!("  [event] {e}");
                }
            }
            Ok(Msg::Round(sw)) => *done.entry(sw).or_default() += 1,
            Ok(Msg::Error(sw, e)) => println!("  [error] {sw}: {e}"),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
        if Instant::now() >= next_print {
            next_print += interval;
            print_sync_table(twin, &last_rtt, &done);
            if show_windows {
                print_windows_now(twin);
            }
            if let Some(st) = &c.state {
                twin.save_state(st).with_context(|| format!("saving {}", st.display()))?;
            }
            if let Some(n) = rounds {
                if done.values().all(|&d| d >= n) {
                    break;
                }
            }
        }
    }
    Ok(())
}

fn print_sync_table(twin: &NetworkTwin, rtt: &BTreeMap<String, Ns>, done: &BTreeMap<String, u64>) {
    let t = now_tai();
    println!(
        "\n{}  {:<5} {:>5} {:>8} {:>11} {:>10} {:>8} {:>12} {:>9} {:>7} {:>6}",
        fmt_sec_nsec(t), "sw", "steps", "ptp ofm", "offset(ns)", "drift ppb", "±ns", "bracket(us)", "rtt(us)", "rej", "ports"
    );
    for (name, n) in done {
        let Some(s) = twin.switches.get(name) else { continue };
        let live = s.ports.values().filter(|p| p.source == GclSource::Live).count();
        let gated = s.ports.values().filter(|p| p.gate_enabled).count();
        println!(
            "{:>29}  {:<5} {:>5} {:>8} {:>11.0} {:>10.2} {:>8.0} {:>12} {:>9} {:>7} {:>6}{}",
            format!("round {n}"),
            name,
            s.ptp.as_ref().map(|p| p.steps_removed.to_string()).unwrap_or("-".into()),
            s.ptp.as_ref().map(|p| p.offset_from_master_ns.to_string()).unwrap_or("-".into()),
            s.clock.offset_at(t),
            s.clock.drift_ppb(),
            s.clock.sigma_at(t),
            s.clock.last_residual_bracket.map(|r| format!("{:+.1}", r / 1000.0)).unwrap_or("-".into()),
            rtt.get(name).map(|r| format!("{:.0}", *r as f64 / 1000.0)).unwrap_or("-".into()),
            s.clock.n_rejected,
            format!("{live}/{}", s.ports.len()),
            if gated < s.ports.len() { format!("  ({} gated)", gated) } else { String::new() }
        );
    }
}

/// One line per gated port: the window open right now and what is on the wire.
fn print_windows_now(twin: &NetworkTwin) {
    let t = now_tai();
    println!("  {:<9} {:>5} {:>6} {:>12} {:>12}  activity", "port", "entry", "mask", "opened(us)", "closes(us)");
    for s in twin.snapshot(t).iter().filter(|s| !matches!(s.activity, Activity::GatesDisabled)) {
        println!(
            "  {:<9} {:>5} {:>#6x} {:>12} {:>12}  {}",
            s.port, s.entry_index, s.gate_mask,
            us((s.entry_open_ref - t) as f64), format!("+{}", us((s.entry_close_ref - t) as f64)),
            activity_str(&s.activity, t)
        );
    }
}

fn print_comparison(c: &tsn_twin::compare::Comparison, verbose: bool) {
    let frames: u64 = c.flows.iter().map(|f| f.residual.n).sum();
    let unp: u64 = c.flows.iter().map(|f| f.unpredicted).sum();
    let nots: u64 = c.flows.iter().map(|f| f.no_ts).sum();
    for w in &c.warnings {
        println!("WARNING: {w}");
    }
    println!("{} flows, {frames} frames compared, {unp} received but not predicted, {nots} without NIC timestamp\n", c.flows.len());
    println!("Latency (NIC launch -> NIC RX) minus the twin's launch -> last-hop transmission start:");
    println!("  mean {:.0} ns, std {:.0} ns, min {:.0}, max {:.0}  (mean = wire/PHY constant)", c.latency_error.mean, c.latency_error.std, c.latency_error.min, c.latency_error.max);
    println!("Absolute timing, RX timestamp minus the twin's predicted CNC time of last-hop transmission:");
    println!("  mean {:.0} ns, std {:.0} ns, min {:.0}, max {:.0}", c.residual.mean, c.residual.std, c.residual.min, c.residual.max);
    println!("  spread of per-flow means: {:.0} ns\n", c.flow_mean_residual_std);
    let worst = c.flows.iter().filter(|f| f.residual.n > 0).map(|f| (f.residual.mean - c.residual.mean).abs()).fold(0.0, f64::max);
    println!("Largest per-flow deviation from the common offset: {:.0} ns", worst);
    if verbose || unp > 0 {
        println!("\n{:>8} {:<9} {:>7} {:>22} {:>12} {:>16} {:>6}", "flow", "last hop", "frames", "measured min/avg/max us", "predicted us", "resid mean±std ns", "unpred");
        for f in &c.flows {
            println!(
                "{:>8} {:<9} {:>7} {:>22} {:>12} {:>16} {:>6}",
                f.flow_id, f.last_port, f.residual.n,
                format!("{:.1}/{:.1}/{:.1}", f.measured.min / 1e3, f.measured.mean / 1e3, f.measured.max / 1e3),
                format!("{:.2}", f.predicted.mean / 1e3),
                format!("{:.0}±{:.0}", f.residual.mean, f.residual.std),
                f.unpredicted
            );
        }
    }
}

fn reconfig(twin: &NetworkTwin, gap: Ns, last: usize, json: bool) -> Result<()> {
    let now = now_tai();
    let staged: Vec<_> = twin.ports().filter_map(|(_, p)| p.staged.as_ref().map(|st| (p.name.clone(), st))).collect();
    let mut all: Vec<(Ns, String, usize, Ns)> = twin
        .ports()
        .flat_map(|(_, p)| p.switchovers.iter().map(move |so| (so.at_ref, p.name.clone(), so.entries, so.cycle_ns)))
        .collect();
    all.sort();
    let mut waves: Vec<Vec<(Ns, String, usize, Ns)>> = Vec::new();
    for x in all {
        match waves.last_mut() {
            Some(w) if x.0 - w.last().unwrap().0 <= gap => w.push(x),
            _ => waves.push(vec![x]),
        }
    }
    let skip = waves.len().saturating_sub(last);
    if json {
        let w: Vec<_> = waves[skip..]
            .iter()
            .map(|w| serde_json::json!({
                "first_ref": w[0].0, "last_ref": w.last().unwrap().0,
                "spread_ns": w.last().unwrap().0 - w[0].0,
                "ports": w.iter().map(|(t, p, n, c)| serde_json::json!({"port": p, "at_ref": t, "entries": n, "cycle_ns": c})).collect::<Vec<_>>(),
            }))
            .collect();
        let st: Vec<_> = staged.iter().map(|(p, st)| serde_json::json!({"port": p, "staged": st})).collect();
        println!("{}", serde_json::to_string_pretty(&serde_json::json!({"staged": st, "waves": w}))?);
        return Ok(());
    }
    if staged.is_empty() {
        println!("Staged schedules: none (every port runs the schedule loaded on it)");
    } else {
        println!("Staged schedules (loaded, not yet running): {} port(s)", staged.len());
        for (p, st) in &staged {
            let when = match st.switch_at_ref {
                Some(t) => format!("switches at {} (CNC), in {:.3} s", fmt_sec_nsec(t), (t - now) as f64 / 1e9),
                None => "switches when activated (tsntool st configure)".into(),
            };
            println!("  {p:<9} {:>3} entries, cycle {} ns, seen {:.0} s ago, {when}", st.entries.len(), st.cycle_ns, (now - st.seen_ref) as f64 / 1e9);
        }
    }
    if waves.is_empty() {
        println!("\nSwitchovers: none seen yet (run `sync` while the schedule is changed)");
        return Ok(());
    }
    println!("\nSwitchovers ({} wave(s), showing the last {}):", waves.len(), waves.len() - skip);
    for (i, w) in waves.iter().enumerate().skip(skip) {
        let (t0, t1) = (w[0].0, w.last().unwrap().0);
        println!(
            "\nwave {}: {} port(s) switched, first {} last {} (CNC): mixed old/new schedule for {:.3} ms",
            i + 1, w.len(), fmt_sec_nsec(t0), fmt_sec_nsec(t1), (t1 - t0) as f64 / 1e6
        );
        for (t, p, n, cyc) in w {
            println!("  +{:>10.3} ms  {p:<9} {n:>3} entries, cycle {cyc} ns", (t - t0) as f64 / 1e6);
        }
    }
    Ok(())
}
