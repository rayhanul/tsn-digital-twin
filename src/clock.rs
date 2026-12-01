//! Per-switch clock model: where the switch's TAI clock is relative to the CNC's.
//!
//! The gates of a switch fire on the switch's own clock, so a gate event the GCL places at
//! switch-local time `L` happens at CNC time `L - theta(t)`, where
//!
//! ```text
//! theta(t) = switch_clock(t) - cnc_clock(t) = theta0 + omega * (t - t0)
//! ```
//!
//! `theta` (ns) is the offset and `omega` (ns/s = ppb) the residual frequency error left by the
//! PTP servos. Both drift, so they are tracked with a two-state Kalman filter (constant-velocity
//! model with random-walk process noise), fed by offset observations from any number of sources,
//! each with its own uncertainty:
//!
//! * **PTP**: `deptp_tool` offset-from-master on the switch minus the CNC's own offset from the
//!   grandmaster — tens of ns precise, the primary drift signal.
//! * **Bracket**: CNC reads `CurrentTime` over a persistent SSH shell and brackets it with its own
//!   clock (NTP style). ~1 ms RTT on the testbed, so it only catches gross faults (a switch on the
//!   wrong timescale, a lost PTP lock), but it does so independently of PTP's own view.
//!
//! Observations far outside the predicted spread are rejected; a run of consecutive rejections
//! means the clock really jumped (PTP step, reboot), and the filter re-initializes on it.

use serde::{Deserialize, Serialize};

use crate::time::Ns;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ObsSource {
    Ptp,
    Bracket,
    /// Phase error measured from real traffic (egress timestamps vs. predicted window opening).
    Traffic,
}

/// One measurement of `theta` at CNC time `t_ref`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ClockObservation {
    pub t_ref: Ns,
    pub offset_ns: f64,
    pub sigma_ns: f64,
    pub source: ObsSource,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ClockModelParams {
    /// White frequency/phase noise, ns²/s added to the offset variance.
    pub q_offset: f64,
    /// Random-walk frequency noise, ppb²/s added to the drift variance.
    pub q_drift: f64,
    /// Prior 1σ on the drift before any data, ppb.
    pub drift_prior_ppb: f64,
    /// Reject observations whose innovation exceeds this many σ.
    pub gate_sigmas: f64,
    /// Re-initialize after this many consecutive rejections.
    pub max_rejects: u32,
    /// The drift term is applied over at most this many seconds from the last update. PTP keeps
    /// the offset bounded, so a drift estimate is only valid short term: extrapolating it for
    /// minutes (e.g. to a time long before or after the data) would invent microseconds.
    #[serde(default = "d_horizon")]
    pub max_extrapolation_s: f64,
}

fn d_horizon() -> f64 {
    10.0
}

impl Default for ClockModelParams {
    fn default() -> Self {
        ClockModelParams { q_offset: 100.0, q_drift: 1.0, drift_prior_ppb: 100.0, gate_sigmas: 6.0, max_rejects: 5, max_extrapolation_s: d_horizon() }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum UpdateOutcome {
    Initialized,
    Accepted,
    Rejected,
    Reinitialized,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClockModel {
    pub params: ClockModelParams,
    initialized: bool,
    /// CNC time at which `theta`/`omega`/`p` are valid.
    t0: Ns,
    theta: f64,
    omega: f64,
    p: [[f64; 2]; 2],
    consecutive_rejects: u32,
    pub n_accepted: u64,
    pub n_rejected: u64,
    pub n_reinit: u64,
    /// Last innovation (observation minus prediction) per source, ns.
    pub last_residual_ptp: Option<f64>,
    pub last_residual_bracket: Option<f64>,
    pub last_residual_traffic: Option<f64>,
    pub last_update: Option<Ns>,
    /// (CNC time, filtered offset ns) after every accepted observation, oldest first, so a
    /// past instant is evaluated with the offset learned at that time, not by extrapolation.
    #[serde(default)]
    history: Vec<(Ns, f64)>,
}

/// Keep at most this many history points per switch (about 28 h at one update per second).
pub const MAX_HISTORY: usize = 100_000;
/// Interpolate history only between points at most this far apart.
const MAX_HISTORY_GAP_NS: Ns = 30_000_000_000;

impl Default for ClockModel {
    fn default() -> Self {
        Self::new(ClockModelParams::default())
    }
}

impl ClockModel {
    pub fn new(params: ClockModelParams) -> Self {
        ClockModel {
            params,
            initialized: false,
            t0: 0,
            theta: 0.0,
            omega: 0.0,
            p: [[0.0; 2]; 2],
            consecutive_rejects: 0,
            n_accepted: 0,
            n_rejected: 0,
            n_reinit: 0,
            last_residual_ptp: None,
            last_residual_bracket: None,
            last_residual_traffic: None,
            last_update: None,
            history: Vec::new(),
        }
    }

    /// A model assumed perfectly synchronized (`theta = 0`) with the given 1σ, used before any
    /// live data (e.g. offline planning straight from a package).
    /// PTP keeps the offset bounded, so this prior does not grow with time; the first live
    /// observation replaces it with a real tracking model.
    pub fn assumed_synced(sigma_ns: f64) -> Self {
        let params = ClockModelParams { q_offset: 0.0, q_drift: 0.0, ..Default::default() };
        let mut m = Self::new(params);
        m.initialized = true;
        m.p = [[sigma_ns * sigma_ns, 0.0], [0.0, 0.0]];
        m
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    /// State and covariance propagated to `t` without modifying the model.
    fn drift_dt(&self, t: Ns) -> f64 {
        let h = self.params.max_extrapolation_s;
        ((t - self.t0) as f64 * 1e-9).clamp(-h, h)
    }

    fn propagated(&self, t: Ns) -> (f64, f64, [[f64; 2]; 2]) {
        let dt = (t - self.t0) as f64 * 1e-9;
        let theta = self.theta + self.omega * self.drift_dt(t);
        let p = &self.p;
        // F = [[1, dt], [0, 1]]
        let mut n = [
            [p[0][0] + dt * (p[1][0] + p[0][1]) + dt * dt * p[1][1], p[0][1] + dt * p[1][1]],
            [p[1][0] + dt * p[1][1], p[1][1]],
        ];
        let a = dt.abs();
        let (qo, qd) = (self.params.q_offset, self.params.q_drift);
        n[0][0] += qo * a + qd * a * a * a / 3.0;
        n[0][1] += qd * dt * a / 2.0;
        n[1][0] += qd * dt * a / 2.0;
        n[1][1] += qd * a;
        (theta, self.omega, n)
    }

    /// Offset `switch - cnc` at CNC time `t`, ns: interpolated from the learned history when
    /// `t` lies inside it, otherwise the model's prediction.
    pub fn offset_at(&self, t: Ns) -> f64 {
        if let Some(v) = self.history_at(t) {
            return v;
        }
        self.theta + self.omega * self.drift_dt(t)
    }

    fn history_at(&self, t: Ns) -> Option<f64> {
        let h = &self.history;
        let (first, last) = (h.first()?, h.last()?);
        if t < first.0 || t >= last.0 {
            return None; // at or after the last update the live model is the best estimate
        }
        let i = h.partition_point(|x| x.0 <= t); // h[i-1].0 <= t < h[i].0
        let (a, b) = (h[i - 1], h[i]);
        if b.0 - a.0 > MAX_HISTORY_GAP_NS {
            return None;
        }
        Some(a.1 + (b.1 - a.1) * (t - a.0) as f64 / (b.0 - a.0) as f64)
    }

    /// Learned (CNC time, offset) points.
    pub fn history(&self) -> &[(Ns, f64)] {
        &self.history
    }

    fn record(&mut self) {
        if self.history.last().is_some_and(|l| l.0 >= self.t0) {
            return; // observations must arrive in time order to be recorded
        }
        self.history.push((self.t0, self.theta));
        if self.history.len() > MAX_HISTORY {
            let extra = self.history.len() - MAX_HISTORY;
            self.history.drain(..extra);
        }
    }

    /// CNC time of the last accepted observation (the model is best near it).
    pub fn last_update(&self) -> Option<Ns> {
        self.last_update
    }

    /// 1σ uncertainty of [`offset_at`](Self::offset_at), ns.
    pub fn sigma_at(&self, t: Ns) -> f64 {
        self.propagated(t).2[0][0].max(0.0).sqrt()
    }

    /// Residual frequency error of the switch vs. the CNC, ppb.
    pub fn drift_ppb(&self) -> f64 {
        self.omega
    }

    pub fn drift_sigma_ppb(&self) -> f64 {
        self.p[1][1].max(0.0).sqrt()
    }

    /// Switch-local time at CNC time `t_ref`.
    pub fn local_from_ref(&self, t_ref: Ns) -> Ns {
        t_ref + self.offset_at(t_ref).round() as Ns
    }

    /// CNC time at which the switch clock reads `t_local` (fixed point; converges in 2 steps
    /// because |omega| is ppb-scale).
    pub fn ref_from_local(&self, t_local: Ns) -> Ns {
        let mut t = t_local - self.offset_at(t_local).round() as Ns;
        for _ in 0..2 {
            t = t_local - self.offset_at(t).round() as Ns;
        }
        t
    }

    fn init_from(&mut self, obs: &ClockObservation) {
        self.initialized = true;
        self.t0 = obs.t_ref;
        self.theta = obs.offset_ns;
        self.omega = 0.0;
        let r = obs.sigma_ns.max(1.0).powi(2);
        self.p = [[r, 0.0], [0.0, self.params.drift_prior_ppb.powi(2)]];
        self.consecutive_rejects = 0;
        self.last_update = Some(obs.t_ref);
    }

    /// Fold one observation into the model.
    pub fn update(&mut self, obs: &ClockObservation) -> UpdateOutcome {
        if !self.initialized {
            self.init_from(obs);
            self.n_accepted += 1;
            self.set_residual(obs.source, 0.0);
            self.record();
            return UpdateOutcome::Initialized;
        }
        let (theta, omega, p) = self.propagated(obs.t_ref);
        let r = obs.sigma_ns.max(1.0).powi(2);
        let y = obs.offset_ns - theta;
        let s = p[0][0] + r;
        self.set_residual(obs.source, y);

        if y * y > self.params.gate_sigmas.powi(2) * s {
            self.n_rejected += 1;
            self.consecutive_rejects += 1;
            if self.consecutive_rejects >= self.params.max_rejects {
                self.n_reinit += 1;
                self.init_from(obs);
                self.record();
                return UpdateOutcome::Reinitialized;
            }
            return UpdateOutcome::Rejected;
        }

        let k0 = p[0][0] / s;
        let k1 = p[1][0] / s;
        self.theta = theta + k0 * y;
        self.omega = omega + k1 * y;
        // Joseph-free (I - K H) P, symmetrized
        let n00 = (1.0 - k0) * p[0][0];
        let n01 = (1.0 - k0) * p[0][1];
        let n11 = p[1][1] - k1 * p[0][1];
        self.p = [[n00, n01], [n01, n11]];
        self.t0 = obs.t_ref;
        self.consecutive_rejects = 0;
        self.n_accepted += 1;
        self.last_update = Some(obs.t_ref);
        self.record();
        UpdateOutcome::Accepted
    }

    fn set_residual(&mut self, src: ObsSource, y: f64) {
        match src {
            ObsSource::Ptp => self.last_residual_ptp = Some(y),
            ObsSource::Bracket => self.last_residual_bracket = Some(y),
            ObsSource::Traffic => self.last_residual_traffic = Some(y),
        }
    }
}

/// Reduce a burst of bracket samples to one observation: the minimum-RTT sample has the least
/// queueing and therefore the tightest bound on the true offset (classic NTP clock filter).
/// `samples` are `(t_send_ref, t_switch, t_recv_ref)`; `asymmetry_ns` is a known one-way bias
/// to subtract (positive when the reply path is slower than the request path).
pub fn bracket_observation(samples: &[(Ns, Ns, Ns)], asymmetry_ns: f64) -> Option<ClockObservation> {
    let &(t1, t2, t3) = samples.iter().filter(|s| s.2 >= s.0).min_by_key(|s| s.2 - s.0)?;
    let rtt = (t3 - t1) as f64;
    let mid = t1 + (t3 - t1) / 2;
    Some(ClockObservation {
        t_ref: mid,
        offset_ns: (t2 - mid) as f64 - asymmetry_ns,
        // the true offset lies within ±rtt/2 of the midpoint estimate; treat as uniform
        sigma_ns: (rtt / 2.0) / 3f64.sqrt() + 1.0,
        source: ObsSource::Bracket,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn obs(t_s: f64, off: f64, sigma: f64) -> ClockObservation {
        ClockObservation { t_ref: (t_s * 1e9) as Ns, offset_ns: off, sigma_ns: sigma, source: ObsSource::Ptp }
    }

    #[test]
    fn past_times_use_learned_history() {
        let mut m = ClockModel::default();
        // offset sits at 0 for 100 s, then PTP pulls it to 2000 ns over the next 100 s
        for i in 0..200 {
            let off = if i < 100 { 0.0 } else { 20.0 * (i - 100) as f64 };
            m.update(&obs(i as f64, off, 5.0));
        }
        assert_eq!(m.history().len(), 200);
        // at t = 50 s the model's current drift would say ~-2000 ns; history knows it was ~0
        assert!(m.offset_at(50_000_000_000).abs() < 30.0, "{}", m.offset_at(50_000_000_000));
        assert!((m.offset_at(150_000_000_000) - 1000.0).abs() < 60.0);
    }

    #[test]
    fn drift_extrapolation_is_capped() {
        let mut m = ClockModel::default();
        for i in 0..100 {
            m.update(&obs(i as f64, 40.0 * i as f64, 10.0));
        }
        let t99 = 99_000_000_000;
        // 10 s ahead: drift applies; 15 min ahead: it stops at the 10 s horizon
        assert!((m.offset_at(t99 + 10_000_000_000) - m.offset_at(t99) - 400.0).abs() < 20.0);
        assert!((m.offset_at(t99 + 900_000_000_000) - m.offset_at(t99) - 400.0).abs() < 20.0);
        assert!((m.offset_at(t99 - 900_000_000_000) - m.offset_at(t99) + 400.0).abs() < 20.0);
    }

    #[test]
    fn tracks_linear_drift() {
        // true clock: theta = 500 ns + 40 ppb * t, observed every 1 s with 20 ns noise (deterministic pattern)
        let mut m = ClockModel::default();
        for i in 0..300 {
            let t = i as f64;
            let noise = [13.0, -17.0, 4.0, -9.0, 19.0, -11.0][i % 6];
            m.update(&obs(1000.0 + t, 500.0 + 40.0 * t + noise, 20.0));
        }
        let t_end = (1000.0 + 299.0) * 1e9;
        let truth = 500.0 + 40.0 * 299.0;
        assert!((m.offset_at(t_end as Ns) - truth).abs() < 15.0, "offset {}", m.offset_at(t_end as Ns));
        assert!((m.drift_ppb() - 40.0).abs() < 1.0, "drift {}", m.drift_ppb());
        // extrapolate 10 s ahead
        let t_fut = t_end as Ns + 10_000_000_000;
        assert!((m.offset_at(t_fut) - (truth + 400.0)).abs() < 25.0);
        assert!(m.sigma_at(t_fut) > m.sigma_at(t_end as Ns));
    }

    #[test]
    fn rejects_outlier_then_reinits_on_step() {
        let mut m = ClockModel::default();
        for i in 0..50 {
            m.update(&obs(i as f64, 100.0, 20.0));
        }
        assert_eq!(m.update(&obs(50.0, 100_000.0, 20.0)), UpdateOutcome::Rejected);
        assert!((m.offset_at(50_000_000_000) - 100.0).abs() < 10.0);
        let mut last = UpdateOutcome::Rejected;
        for i in 51..60 {
            last = m.update(&obs(i as f64, 100_000.0, 20.0));
            if last == UpdateOutcome::Reinitialized {
                break;
            }
        }
        assert_eq!(last, UpdateOutcome::Reinitialized);
        assert!((m.offset_at(60_000_000_000) - 100_000.0).abs() < 100.0);
    }

    #[test]
    fn time_conversion_roundtrip() {
        let mut m = ClockModel::default();
        m.update(&obs(0.0, 12_345.0, 10.0));
        let tl = m.local_from_ref(5_000_000_000);
        assert_eq!(tl, 5_000_012_345);
        assert_eq!(m.ref_from_local(tl), 5_000_000_000);
    }

    #[test]
    fn bracket_picks_min_rtt() {
        let s = [(0, 1_150_000, 2_000_000), (10_000_000, 10_620_000 + 150_000, 11_240_000)];
        let o = bracket_observation(&s, 0.0).unwrap();
        assert_eq!(o.t_ref, 10_620_000);
        assert!((o.offset_ns - 150_000.0).abs() < 1.0);
        assert!(o.sigma_ns < 400_000.0);
    }
}
