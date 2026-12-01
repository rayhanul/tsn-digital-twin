//! End-to-end tests of the twin on a small synthetic package: one flow S1 -> sw01 -> sw02 -> S2.

use std::path::PathBuf;

use tsn_twin::clock::{ClockObservation, ObsSource};
use tsn_twin::gcl::parse_cfg;
use tsn_twin::package::Package;
use tsn_twin::probe::PortSnapshot;
use tsn_twin::replay::ReplayParams;
use tsn_twin::twin::{Activity, GclSource, NetworkTwin};

const CYCLE: i64 = 96_000;
const ANCHOR: i64 = 1_800_000_000_000_000_000;

fn package() -> PathBuf {
    let dir = std::env::temp_dir().join(format!("tsn-twin-test-{}-{:?}", std::process::id(), std::thread::current().id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("gcl")).unwrap();
    let sched = serde_json::json!({
        "cycle_ns": CYCLE,
        "hw": {"link_rate_bps": 1_000_000_000u64, "t_tick_ns": 320, "tt_queues": [6, 7], "frame_overhead_bytes": 20},
        "flows": [{
            "id": 7, "src": "S1", "dst": "S2", "size": 100, "period": CYCLE, "deadline": CYCLE, "pcp": 7,
            "scheduled": true,
            "hops": [
                {"port": "S1-p0",   "queue": 7, "psi_ns": 0,     "delta_ns": 3200},
                {"port": "sw01-p4", "queue": 7, "psi_ns": 10240, "delta_ns": 3200},
                {"port": "sw02-p4", "queue": 7, "psi_ns": 20480, "delta_ns": 3200}
            ]
        }]
    });
    std::fs::write(dir.join("schedule.json"), sched.to_string()).unwrap();
    // q7 open [10240, 15360) on sw01, [20480, 25600) on sw02; BE (0x3F) otherwise
    std::fs::write(dir.join("gcl/sw01-p4.cfg"), "sgs 10240 0x3F\nsgs 5120 0x80\nsgs 80640 0x3F\n").unwrap();
    std::fs::write(dir.join("gcl/sw02-p4.cfg"), "sgs 20480 0x3F\nsgs 5120 0x80\nsgs 70400 0x3F\n").unwrap();
    std::fs::write(dir.join("basetime.json"), serde_json::json!({"basetime_ns": ANCHOR, "cycle_ns": CYCLE}).to_string()).unwrap();
    dir
}

fn twin() -> NetworkTwin {
    let pkg = Package::load(&package()).unwrap();
    NetworkTwin::from_package(&pkg, None, 320, "sw0", ReplayParams { hop_delay_ns: 3000, guard_ns: 0, cycles: 4 }).unwrap()
}

#[test]
fn predicts_frames_and_activity() {
    let t = twin();
    // frame: 120 B -> 960 ns wire; ready at sw01 at 960 + 3000 = 3960, waits for gate at 10240
    let (_, p1) = t.port("sw01-p4").unwrap();
    assert_eq!(p1.frames.len(), 1);
    assert_eq!(p1.frames[0].start_phase, 10_240);
    assert_eq!(p1.frames[0].tx_ns, 960);
    let (_, p2) = t.port("sw02-p4").unwrap();
    assert_eq!(p2.frames[0].start_phase, 20_480);

    let k = 1000;
    let st = t.port_state("sw01-p4", ANCHOR + k * CYCLE + 10_500).unwrap();
    assert_eq!(st.cycle_index, k);
    assert_eq!(st.gate_mask, 0x80);
    assert!(matches!(st.activity, Activity::TtFrame { flow_id: 7, queue: 7, .. }));
    assert_eq!(st.entry_open_ref, ANCHOR + k * CYCLE + 10_240);
    assert_eq!(st.entry_close_ref, ANCHOR + k * CYCLE + 15_360);

    let st = t.port_state("sw01-p4", ANCHOR + k * CYCLE + 12_000).unwrap();
    assert!(matches!(st.activity, Activity::TtReservedIdle { queue: 7, .. }));
    let st = t.port_state("sw01-p4", ANCHOR + k * CYCLE + 50_000).unwrap();
    assert!(matches!(st.activity, Activity::BestEffort { .. }));
}

#[test]
fn clock_drift_shifts_windows_on_cnc_timeline() {
    let mut t = twin();
    let k = 1_000_000;
    let t_obs = ANCHOR + k * CYCLE;
    // sw01's clock runs 10 µs ahead of the CNC and keeps gaining 50 ppb
    for i in 0..60 {
        let tr = t_obs + i * 1_000_000_000;
        let off = 10_000.0 + 50.0 * i as f64;
        t.apply_clock_obs("sw01", &ClockObservation { t_ref: tr, offset_ns: off, sigma_ns: 20.0, source: ObsSource::Ptp }).unwrap();
    }
    let t_last = t_obs + 59 * 1_000_000_000;
    let w = t.windows("sw01-p4", t_last, t_last + CYCLE, Some(7), 10).unwrap();
    assert_eq!(w.len(), 1);
    // switch-local open time is on the grid; on the CNC timeline it is earlier by the offset
    assert_eq!((w[0].open_local - ANCHOR).rem_euclid(CYCLE), 10_240);
    let expected_offset = 10_000.0 + 50.0 * 59.0;
    let shift = (w[0].open_local - w[0].open_ref) as f64;
    assert!((shift - expected_offset).abs() < 30.0, "shift {shift}, expected {expected_offset}");
    assert!(w[0].sigma_ns < 30.0);
    // sw02 has no observations: still on the grid
    let w2 = t.windows("sw02-p4", t_last, t_last + CYCLE, Some(7), 10).unwrap();
    assert_eq!(w2[0].open_local, w2[0].open_ref);
}

#[test]
fn live_gcl_change_is_picked_up() {
    let mut t = twin();
    // the switch actually runs a list whose q7 window opens at 30720, on a new anchor
    let new_anchor = ANCHOR + 12_345;
    let snap = PortSnapshot {
        iface: "sw0p4".into(),
        gate_enabled: true,
        config_pending: false,
        cycle_ns: CYCLE,
        config_change_time: new_anchor,
        tick_ns: Some(320),
        oper_list: parse_cfg("sgs 30720 0x3F\nsgs 5120 0x80\nsgs 60160 0x3F").unwrap(),
        ..Default::default()
    };
    let ev = t.apply_port_snapshot("sw01", &snap).unwrap();
    assert!(ev.len() >= 2, "{ev:?}");
    let (_, p) = t.port("sw01-p4").unwrap();
    assert_eq!(p.source, GclSource::Live);
    assert_eq!(p.anchor_local, Some(new_anchor));
    assert_eq!(p.frames[0].start_phase, 30_720);
    // applying the same snapshot again changes nothing
    assert!(t.apply_port_snapshot("sw01", &snap).unwrap().is_empty());
}

#[test]
fn traffic_observation_learns_port_bias() {
    let mut t = twin();
    let k = 5000;
    // the frame is really seen 400 ns after the predicted start, every cycle
    for i in 0..20 {
        let obs = ANCHOR + (k + i) * CYCLE + 10_240 + 400;
        t.apply_traffic_obs("sw01-p4", 7, obs, 50.0).unwrap().unwrap();
    }
    let (_, p) = t.port("sw01-p4").unwrap();
    assert!((p.bias_ns - 400.0).abs() < 20.0, "bias {}", p.bias_ns);
    let st = t.port_state("sw01-p4", ANCHOR + (k + 30) * CYCLE + 10_240 + 400 + 100).unwrap();
    assert!(matches!(st.activity, Activity::TtFrame { flow_id: 7, .. }));
}

#[test]
fn state_roundtrip() {
    let mut t = twin();
    t.apply_clock_obs("sw02", &ClockObservation { t_ref: ANCHOR, offset_ns: 777.0, sigma_ns: 10.0, source: ObsSource::Ptp }).unwrap();
    let path = std::env::temp_dir().join(format!("tsn-twin-state-{}.json", std::process::id()));
    t.save_state(&path).unwrap();
    let mut t2 = twin();
    t2.load_state(&path).unwrap();
    assert!((t2.switches["sw02"].clock.offset_at(ANCHOR) - 777.0).abs() < 1e-6);
    let _ = std::fs::remove_file(path);
}

#[test]
fn sync_discovers_ports_not_in_package() {
    let mut t = twin();
    // a configured port the package doesn't know
    let snap = PortSnapshot {
        iface: "sw0p5".into(),
        gate_enabled: true,
        config_pending: false,
        cycle_ns: CYCLE,
        config_change_time: ANCHOR,
        tick_ns: Some(320),
        oper_list: parse_cfg("sgs 48000 0x3F\nsgs 48000 0x80").unwrap(),
        ..Default::default()
    };
    let ev = t.apply_port_snapshot("sw01", &snap).unwrap();
    assert!(format!("{}", ev[0]).contains("sw01-p5: discovered"), "{ev:?}");
    let st = t.port_state("sw01-p5", ANCHOR + 50_000).unwrap();
    assert_eq!(st.gate_mask, 0x80);
    // an unconfigured one: reported as gates disabled, no windows
    let snap = PortSnapshot { iface: "sw0p2".into(), gate_enabled: false, cycle_ns: 0, config_change_time: 0, oper_list: vec![], ..snap };
    t.apply_port_snapshot("sw01", &snap).unwrap();
    assert!(matches!(t.port_state("sw01-p2", ANCHOR).unwrap().activity, Activity::GatesDisabled));
    assert!(t.windows("sw01-p2", ANCHOR, ANCHOR + CYCLE, None, 10).is_err());
    // repeating a snapshot is quiet
    assert!(t.apply_port_snapshot("sw01", &snap).unwrap().is_empty());
}

#[test]
fn twin_without_package_from_switches() {
    use std::collections::BTreeMap;
    let topo: BTreeMap<String, tsn_twin::package::TopoNode> =
        serde_json::from_str(r#"{"sw01": {"type": "sw", "ip": "10.0.0.1", "username": "root"}, "S1": {"type": "end-station"}}"#).unwrap();
    let mut t = NetworkTwin::from_topology(Some(&topo), 320, "sw0", ReplayParams::default());
    assert!(!t.has_flows());
    assert_eq!(t.switches.len(), 1);
    // sync reports a gated port and an unconfigured one
    let snap = PortSnapshot {
        iface: "sw0p4".into(), gate_enabled: true, config_pending: false, cycle_ns: CYCLE,
        config_change_time: ANCHOR, tick_ns: Some(320),
        oper_list: parse_cfg("sgs 48000 0x3F\nsgs 48000 0x80").unwrap(),
        ..Default::default()
    };
    t.apply_port_snapshot("sw01", &snap).unwrap();
    let off = PortSnapshot { iface: "sw0p2".into(), gate_enabled: false, cycle_ns: 0, config_change_time: 0, oper_list: vec![], ..snap };
    t.apply_port_snapshot("sw01", &off).unwrap();
    let st = t.port_state("sw01-p4", ANCHOR + 50_000).unwrap();
    assert_eq!(st.gate_mask, 0x80);
    assert!(matches!(st.activity, Activity::TtOpenUnused { .. }));
    let w = t.windows("sw01-p4", ANCHOR, ANCHOR + CYCLE, Some(7), 10).unwrap();
    assert_eq!((w[0].open_ref - ANCHOR, w[0].close_ref - ANCHOR), (48_000, 96_000));
    assert!(matches!(t.port_state("sw01-p2", ANCHOR).unwrap().activity, Activity::GatesDisabled));
}

#[test]
fn staged_schedule_then_switchover() {
    use tsn_twin::twin::TwinEvent;
    let mut t = twin();
    let running = parse_cfg("sgs 10240 0x3F\nsgs 5120 0x80\nsgs 80640 0x3F").unwrap();
    let next = parse_cfg("sgs 20480 0x3F\nsgs 5120 0x80\nsgs 70400 0x3F").unwrap();
    let base = PortSnapshot {
        iface: "sw0p4".into(), gate_enabled: true, cycle_ns: CYCLE, config_change_time: ANCHOR,
        oper_list: running.clone(), admin_list: running.clone(), admin_cycle_ns: CYCLE,
        config_change_error: Some(3), ..Default::default()
    };
    t.apply_port_snapshot("sw01", &base).unwrap(); // now read live
    // 1. a new list is loaded (wrcl) but not activated: staged, no known switch time
    let staged = PortSnapshot { admin_list: next.clone(), ..base.clone() };
    let ev = t.apply_port_snapshot("sw01", &staged).unwrap();
    assert!(matches!(ev.as_slice(), [TwinEvent::Staged { switch_at_ref: None, entries: 3, .. }]), "{ev:?}");
    assert!(t.port("sw01-p4").unwrap().1.staged.is_some());
    assert!(t.apply_port_snapshot("sw01", &staged).unwrap().is_empty()); // reported once
    // 2. activated: running list and ConfigChangeTime change, base time rejected once
    let new_cct = ANCHOR + 5_000 * CYCLE;
    let after = PortSnapshot { oper_list: next.clone(), config_change_time: new_cct, config_change_error: Some(4), ..staged.clone() };
    let ev = t.apply_port_snapshot("sw01", &after).unwrap();
    assert!(ev.iter().any(|e| matches!(e, TwinEvent::Switchover { at_ref, .. } if *at_ref == new_cct)), "{ev:?}");
    assert!(ev.iter().any(|e| matches!(e, TwinEvent::BaseTimeRejected { times: 1, .. })), "{ev:?}");
    let (_, p) = t.port("sw01-p4").unwrap();
    assert!(p.staged.is_none());
    assert_eq!(p.switchovers.len(), 1);
    assert_eq!(p.frames[0].start_phase, 20_480); // predictions follow the new schedule
}

#[test]
fn pending_base_time_gives_switch_time() {
    use tsn_twin::twin::TwinEvent;
    let mut t = twin();
    let running = parse_cfg("sgs 10240 0x3F\nsgs 5120 0x80\nsgs 80640 0x3F").unwrap();
    let base = PortSnapshot {
        iface: "sw0p4".into(), gate_enabled: true, cycle_ns: CYCLE, config_change_time: ANCHOR,
        oper_list: running.clone(), admin_list: running.clone(), ..Default::default()
    };
    t.apply_port_snapshot("sw01", &base).unwrap();
    // a standards-compliant switch holding the change for a future base time
    let at = tsn_twin::time::now_tai() + 60_000_000_000;
    let pending = PortSnapshot {
        config_pending: true, admin_base_time: at,
        admin_list: parse_cfg("sgs 96000 0x3F").unwrap(), admin_cycle_ns: CYCLE, ..base
    };
    let ev = t.apply_port_snapshot("sw01", &pending).unwrap();
    // sw01's clock is assumed synced, so the CNC switch time equals the base time
    assert!(matches!(ev.as_slice(), [TwinEvent::Staged { switch_at_ref: Some(x), .. }] if *x == at), "{ev:?}");
}
