//! TAI nanosecond timestamps.
//!
//! All absolute times in the twin are `i64` nanoseconds since the TAI epoch (1970-01-01 TAI),
//! the same clock the switches report in `ieee8021ST/CurrentTime` and `ConfigChangeTime`.
//! `i64` covers ±292 years, plenty for TAI-since-1970.

use anyhow::{bail, Context, Result};

pub type Ns = i64;

pub const NS_PER_SEC: i64 = 1_000_000_000;

/// The CNC's own TAI clock (`CLOCK_TAI`), which phc2sys keeps locked to its PTP hardware clock.
/// This is the twin's reference timescale: every predicted gate event is reported on it.
pub fn now_tai() -> Ns {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: valid pointer to a timespec, CLOCK_TAI is supported on Linux >= 3.10.
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_TAI, &mut ts) };
    assert_eq!(rc, 0, "clock_gettime(CLOCK_TAI) failed");
    ts.tv_sec as i64 * NS_PER_SEC + ts.tv_nsec as i64
}

/// Parse `"<sec>.<frac>"` (as printed by the switch sysfs, e.g. `1796143345.171140923`) into ns.
/// Fractions shorter than 9 digits are right-padded; longer ones are truncated.
pub fn parse_sec_nsec(s: &str) -> Result<Ns> {
    let s = s.trim();
    let (neg, s) = match s.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, s),
    };
    let (sec, frac) = s.split_once('.').unwrap_or((s, ""));
    let sec: i64 = sec.parse().with_context(|| format!("bad seconds in timestamp {s:?}"))?;
    if !frac.chars().all(|c| c.is_ascii_digit()) {
        bail!("bad fraction in timestamp {s:?}");
    }
    let mut digits: String = frac.chars().take(9).collect();
    while digits.len() < 9 {
        digits.push('0');
    }
    let nsec: i64 = digits.parse().unwrap_or(0);
    let v = sec * NS_PER_SEC + nsec;
    Ok(if neg { -v } else { v })
}

/// Format ns as `<sec>.<nsec>` (inverse of [`parse_sec_nsec`]).
pub fn fmt_sec_nsec(t: Ns) -> String {
    let sign = if t < 0 { "-" } else { "" };
    let a = t.unsigned_abs();
    format!("{sign}{}.{:09}", a / NS_PER_SEC as u64, a % NS_PER_SEC as u64)
}

/// Parse a cycle time in the `tsntool`/sysfs fraction form `"1/1250"` (seconds) into ns.
/// Also accepts a plain integer (taken as ns).
pub fn parse_cycle_fraction(s: &str) -> Result<Ns> {
    let s = s.trim().trim_end_matches("sec").trim();
    if let Some((n, d)) = s.split_once('/') {
        let n: i128 = n.trim().parse().context("bad cycle numerator")?;
        let d: i128 = d.trim().parse().context("bad cycle denominator")?;
        if d == 0 {
            bail!("cycle denominator is 0");
        }
        let ns = n * NS_PER_SEC as i128;
        if ns % d != 0 {
            bail!("cycle {s} s is not a whole number of ns");
        }
        Ok((ns / d) as Ns)
    } else {
        Ok(s.parse().context("bad cycle value")?)
    }
}

/// Parse a user-supplied time: `now`, `now+<dur>`, or absolute TAI `<sec>.<nsec>`.
/// Durations accept the suffixes ns, us, ms, s (default ns).
pub fn parse_user_time(s: &str) -> Result<Ns> {
    let s = s.trim();
    if s == "now" {
        return Ok(now_tai());
    }
    if let Some(rest) = s.strip_prefix("now+") {
        return Ok(now_tai() + parse_duration(rest)?);
    }
    parse_sec_nsec(s)
}

pub fn parse_duration(s: &str) -> Result<Ns> {
    let s = s.trim();
    let (num, mult) = if let Some(v) = s.strip_suffix("ns") {
        (v, 1.0)
    } else if let Some(v) = s.strip_suffix("us") {
        (v, 1e3)
    } else if let Some(v) = s.strip_suffix("ms") {
        (v, 1e6)
    } else if let Some(v) = s.strip_suffix('s') {
        (v, 1e9)
    } else {
        (s, 1.0)
    };
    let x: f64 = num.trim().parse().with_context(|| format!("bad duration {s:?}"))?;
    Ok((x * mult).round() as Ns)
}

/// Euclidean modulo for ns (always in `0..m`).
pub fn rem(t: Ns, m: Ns) -> Ns {
    t.rem_euclid(m)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sec_nsec_roundtrip() {
        let t = parse_sec_nsec("1796143345.171140923").unwrap();
        assert_eq!(t, 1_796_143_345_171_140_923);
        assert_eq!(fmt_sec_nsec(t), "1796143345.171140923");
        assert_eq!(parse_sec_nsec("12.5").unwrap(), 12_500_000_000);
        assert_eq!(parse_sec_nsec("-0.000000062").unwrap(), -62);
    }

    #[test]
    fn cycle_fraction() {
        assert_eq!(parse_cycle_fraction("1/1250").unwrap(), 800_000);
        assert_eq!(parse_cycle_fraction("1/1000 sec").unwrap(), 1_000_000);
        assert_eq!(parse_cycle_fraction("800000").unwrap(), 800_000);
        assert!(parse_cycle_fraction("1/3").is_err());
    }

    #[test]
    fn durations() {
        assert_eq!(parse_duration("5ms").unwrap(), 5_000_000);
        assert_eq!(parse_duration("2.5us").unwrap(), 2_500);
        assert_eq!(parse_duration("1s").unwrap(), NS_PER_SEC);
        assert_eq!(parse_duration("42").unwrap(), 42);
    }
}
