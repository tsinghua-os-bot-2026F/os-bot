//! Differential-drive 2D odometry, filtered chassis velocity estimation,
//! bucket pose memory, stall detection, world-space grab failure cooldown,
//! and 12-slot `ArenaMap` multi-ball spatial memory.
//!
//! All types stay `Copy` (zero heap allocation) so `RobotState` remains `Copy`.

use crate::config::ChassisConfig;
use std::f32::consts::{PI, TAU};
use std::time::{Duration, Instant};

const MAX_COOLDOWNS: usize = 6;
const MAX_ARENA_BALLS: usize = 12;
/// Reject absurd single-step tick jumps (e.g. ESP32 reboot/wrap glitch).
const MAX_STEP_TICKS: i32 = 20_000;
/// Minimum absolute encoder delta (sum of both wheels) considered "moving".
const STALL_TICK_THRESHOLD: i32 = 8;
/// Distance radius (mm) around a failed grab point that counts as the same ball.
const COOLDOWN_RADIUS_MM: f32 = 160.0;
/// Merge radius (mm) for world-space `ArenaMap` ball sightings.
const ARENA_MERGE_RADIUS_MM: f32 = 200.0;
/// Time-to-live for remembered arena ball coordinates.
const ARENA_BALL_TTL: Duration = Duration::from_secs(15);
/// Nominal distance ahead of the chassis center to the bucket rim at deposit.
const BUCKET_FORWARD_OFFSET_MM: f32 = 160.0;

#[derive(Clone, Copy, Debug)]
struct CooldownSlot {
    x_mm: f32,
    y_mm: f32,
    until: Instant,
}

#[derive(Clone, Copy, Debug)]
struct ArenaBallSlot {
    x_mm: f32,
    y_mm: f32,
    seen_at: Instant,
}

/// Fixed-capacity `Copy` spatial map of recently observed balls in world coordinates.
#[derive(Clone, Copy, Debug)]
pub struct ArenaMap {
    slots: [Option<ArenaBallSlot>; MAX_ARENA_BALLS],
}

impl Default for ArenaMap {
    fn default() -> Self {
        Self {
            slots: [None; MAX_ARENA_BALLS],
        }
    }
}

impl ArenaMap {
    /// Record or refresh a ball observation at world `(x_mm, y_mm)`.
    pub fn observe_ball(&mut self, x_mm: f32, y_mm: f32, now: Instant) {
        if !x_mm.is_finite() || !y_mm.is_finite() {
            return;
        }
        let merge_r2 = ARENA_MERGE_RADIUS_MM * ARENA_MERGE_RADIUS_MM;
        let mut target_idx = 0usize;
        let mut oldest = now;
        for (i, slot) in self.slots.iter().enumerate() {
            match slot {
                Some(entry)
                    if now.saturating_duration_since(entry.seen_at) < ARENA_BALL_TTL
                        && dist_sq(entry.x_mm, entry.y_mm, x_mm, y_mm) <= merge_r2 =>
                {
                    self.slots[i] = Some(ArenaBallSlot {
                        x_mm: 0.6 * entry.x_mm + 0.4 * x_mm,
                        y_mm: 0.6 * entry.y_mm + 0.4 * y_mm,
                        seen_at: now,
                    });
                    return;
                }
                None => {
                    target_idx = i;
                    break;
                }
                Some(entry) if now.saturating_duration_since(entry.seen_at) >= ARENA_BALL_TTL => {
                    target_idx = i;
                    break;
                }
                Some(entry) if entry.seen_at < oldest => {
                    oldest = entry.seen_at;
                    target_idx = i;
                }
                _ => {}
            }
        }
        self.slots[target_idx] = Some(ArenaBallSlot {
            x_mm,
            y_mm,
            seen_at: now,
        });
    }

    /// Remove remembered balls near `(x_mm, y_mm)` (e.g. after successfully grabbing one).
    pub fn remove_near(&mut self, x_mm: f32, y_mm: f32) {
        let r2 = ARENA_MERGE_RADIUS_MM * ARENA_MERGE_RADIUS_MM;
        for slot in &mut self.slots {
            if let Some(entry) = *slot {
                if dist_sq(entry.x_mm, entry.y_mm, x_mm, y_mm) <= r2 {
                    *slot = None;
                }
            }
        }
    }

    /// Shortest turn direction (`+1` = right/CW, `-1` = left/CCW) toward the nearest live,
    /// non-cooled-down ball in memory.
    pub fn nearest_ball_turn_hint(&self, odom: &Odometry, now: Instant) -> Option<i32> {
        let mut best: Option<(f32, f32, f32)> = None;
        for entry in self.slots.iter().flatten() {
            if now.saturating_duration_since(entry.seen_at) >= ARENA_BALL_TTL {
                continue;
            }
            if odom.is_cooled_down(entry.x_mm, entry.y_mm, now) {
                continue;
            }
            let d2 = dist_sq(odom.x_mm, odom.y_mm, entry.x_mm, entry.y_mm);
            if d2 < 80.0 * 80.0 {
                continue;
            }
            if best.is_none_or(|(best_d2, _, _)| d2 < best_d2) {
                best = Some((d2, entry.x_mm, entry.y_mm));
            }
        }
        let (_, bx, by) = best?;
        let target_theta = (by - odom.y_mm).atan2(bx - odom.x_mm);
        let delta = wrap_angle(target_theta - odom.theta_rad);
        if delta.abs() < 0.08 {
            None
        } else if delta > 0.0 {
            Some(-1)
        } else {
            Some(1)
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Odometry {
    pub x_mm: f32,
    pub y_mm: f32,
    /// Heading in radians (0 = +X forward, positive = turning left/CCW, negative = turning right/CW).
    pub theta_rad: f32,
    /// Filtered linear forward speed (mm/s).
    pub v_mm_s: f32,
    /// Filtered yaw rate (rad/s, positive = CCW).
    pub omega_rad_s: f32,
    last_enc: Option<(i32, i32)>,
    last_time: Option<Instant>,
    vel_time: Option<Instant>,
    bucket_xy: Option<(f32, f32)>,
    stall_since: Option<Instant>,
    sweep_accum_rad: f32,
    cooldowns: [Option<CooldownSlot>; MAX_COOLDOWNS],
}

impl Default for Odometry {
    fn default() -> Self {
        Self {
            x_mm: 0.0,
            y_mm: 0.0,
            theta_rad: 0.0,
            v_mm_s: 0.0,
            omega_rad_s: 0.0,
            last_enc: None,
            last_time: None,
            vel_time: None,
            bucket_xy: None,
            stall_since: None,
            sweep_accum_rad: 0.0,
            cooldowns: [None; MAX_COOLDOWNS],
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct VelocityPi {
    integral: f32,
    last_time: Option<Instant>,
}
impl VelocityPi {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn update(
        &mut self,
        target_v_mm_s: f32,
        actual_v_mm_s: f32,
        now: Instant,
        kp: f32,
        ki: f32,
        max_trim: f32,
    ) -> f32 {
        let error = target_v_mm_s - actual_v_mm_s;
        let proportional = kp * error;
        if !proportional.is_finite()
            || kp <= 0.0
            || !ki.is_finite()
            || !(max_trim.is_finite() && max_trim > 0.0)
        {
            self.reset();
            return 0.0;
        }
        match self.last_time {
            None => self.last_time = Some(now),
            Some(previous) => {
                let elapsed = now.saturating_duration_since(previous);
                if elapsed > Duration::from_millis(200) {
                    self.integral = 0.0;
                    self.last_time = Some(now);
                } else if elapsed >= Duration::from_millis(10) {
                    if ki > 0.0
                        && ((proportional + self.integral).abs() < max_trim
                            || self.integral * error < 0.0)
                    {
                        self.integral =
                            (self.integral + ki * error * elapsed.as_secs_f32()).clamp(-15.0, 15.0);
                    }
                    self.last_time = Some(now);
                }
            }
        }
        (proportional + self.integral).clamp(-max_trim, max_trim)
    }
}

impl Odometry {
    /// Integrate raw encoder counts `(left_ticks, right_ticks)` at `Instant::now()`.
    pub fn update(
        &mut self,
        left_ticks: i32,
        right_ticks: i32,
        chassis: &ChassisConfig,
        ppr: u16,
    ) -> (f32, f32, i32) {
        self.update_timed(left_ticks, right_ticks, chassis, ppr, Instant::now())
    }

    /// Integrate raw encoder counts `(left_ticks, right_ticks)` with explicit timestamp `now`.
    /// Returns `(ds_mm, dtheta_rad, abs_tick_sum)`.
    pub fn update_timed(
        &mut self,
        left_ticks: i32,
        right_ticks: i32,
        chassis: &ChassisConfig,
        ppr: u16,
        now: Instant,
    ) -> (f32, f32, i32) {
        let prev_time = self.last_time.replace(now);
        let Some((prev_l, prev_r)) = self.last_enc.replace((left_ticks, right_ticks)) else {
            return (0.0, 0.0, 0);
        };
        let dl_raw = left_ticks.wrapping_sub(prev_l);
        let dr_raw = right_ticks.wrapping_sub(prev_r);
        if dl_raw.unsigned_abs() > MAX_STEP_TICKS as u32
            || dr_raw.unsigned_abs() > MAX_STEP_TICKS as u32
        {
            self.vel_time = None;
            self.v_mm_s = 0.0;
            self.omega_rad_s = 0.0;
            return (0.0, 0.0, 0);
        }

        let sl = if chassis.encoder_left_sign < 0 { -1 } else { 1 };
        let sr = if chassis.encoder_right_sign < 0 {
            -1
        } else {
            1
        };
        let dl = dl_raw * sl;
        let dr = dr_raw * sr;
        let tick_sum = dl.abs().saturating_add(dr.abs());

        let ppr_f = (ppr.max(1)) as f32;
        let mm_per_tick = PI * chassis.wheel_diameter_mm.max(1.0) / ppr_f;
        let dist_l = dl as f32 * mm_per_tick;
        let dist_r = dr as f32 * mm_per_tick;

        let ds = 0.5 * (dist_l + dist_r);
        let wheel_base = chassis.wheel_base_mm.max(10.0);
        // Right wheel faster than left wheel -> CCW/left turn (+dtheta).
        let dtheta = (dist_r - dist_l) / wheel_base;

        let mid_theta = self.theta_rad + 0.5 * dtheta;
        self.x_mm += ds * mid_theta.cos();
        self.y_mm += ds * mid_theta.sin();
        self.theta_rad = wrap_angle(self.theta_rad + dtheta);

        if let Some(pt) = prev_time {
            let dt = now.saturating_duration_since(pt).as_secs_f32();
            if (0.008..=0.30).contains(&dt) {
                let inst_v = ds / dt;
                let inst_w = dtheta / dt;
                // High-resolution encoders (4680 PPR -> ~0.04 mm/tick) detect physical
                // standstill reliably in a single frame. Snap directly when stationary over
                // >= 15 ms and decay faster (0.75) while braking so `is_physically_stopped`
                // does not lag 4-5 frames (~150 ms) behind real wheel arrest.
                if dt >= 0.015 && inst_v.abs() <= 20.0 && inst_w.abs() <= 0.15 {
                    self.v_mm_s = inst_v;
                    self.omega_rad_s = inst_w;
                } else {
                    let av = if inst_v.abs() < self.v_mm_s.abs() {
                        0.75
                    } else {
                        0.5
                    };
                    let aw = if inst_w.abs() < self.omega_rad_s.abs() {
                        0.75
                    } else {
                        0.5
                    };
                    self.v_mm_s = (1.0 - av) * self.v_mm_s + av * inst_v;
                    self.omega_rad_s = (1.0 - aw) * self.omega_rad_s + aw * inst_w;
                }
                self.vel_time = Some(now);
            } else if dt > 0.30 {
                self.v_mm_s = 0.0;
                self.omega_rad_s = 0.0;
                self.vel_time = None;
            }
        }
        (ds, dtheta, tick_sum)
    }

    /// True once at least one encoder sample has been integrated. Pose `(x, y, theta)`
    /// stays valid while the chassis is stationary even if velocity samples go stale
    /// (e.g. during the non-vision arm phases), because the next poll integrates the
    /// absolute tick delta.
    pub fn has_pose(&self) -> bool {
        self.last_enc.is_some()
    }

    /// True if a valid encoder velocity sample arrived within `max_age`.
    pub fn has_fresh_velocity(&self, now: Instant, max_age: Duration) -> bool {
        self.vel_time
            .is_some_and(|t| now.saturating_duration_since(t) <= max_age)
    }

    /// True if a valid encoder velocity sample was recorded strictly after `since`.
    pub fn velocity_updated_after(&self, since: Instant) -> bool {
        self.vel_time.is_some_and(|t| t > since)
    }

    /// Kinematic stopping distance (mm) from current forward speed: `v^2/(2a) + v*tau`.
    pub fn braking_distance_mm(&self, decel_mm_s2: f32, latency_ms: u64) -> f32 {
        if decel_mm_s2 <= 1.0 || self.v_mm_s <= 0.0 {
            return 0.0;
        }
        let v = self.v_mm_s;
        let tau = latency_ms as f32 / 1000.0;
        (v * v) / (2.0 * decel_mm_s2) + v * tau
    }

    /// True when the chassis is physically stationary according to live encoders.
    pub fn is_physically_stopped(&self, stop_v_mm_s: f32, now: Instant) -> bool {
        self.has_fresh_velocity(now, Duration::from_millis(160))
            && self.v_mm_s.abs() <= stop_v_mm_s.max(5.0)
            && self.omega_rad_s.abs() <= 0.25
    }

    /// Euclidean travel distance (mm) from a reference pose `(x0, y0)`.
    pub fn distance_from(&self, x0: f32, y0: f32) -> f32 {
        dist_sq(self.x_mm, self.y_mm, x0, y0).sqrt()
    }

    /// Remember the bucket position directly ahead of the current robot pose (at deposit).
    pub fn record_bucket_here(&mut self) {
        let bx = self.x_mm + BUCKET_FORWARD_OFFSET_MM * self.theta_rad.cos();
        let by = self.y_mm + BUCKET_FORWARD_OFFSET_MM * self.theta_rad.sin();
        self.bucket_xy = Some(match self.bucket_xy {
            Some((ox, oy)) => (0.5 * ox + 0.5 * bx, 0.5 * oy + 0.5 * by),
            None => (bx, by),
        });
    }

    /// Bonus in `[0.0, 0.15]` favoring balls located closer to the remembered bucket.
    pub fn bucket_proximity_bonus(&self, ball_x_mm: f32, ball_y_mm: f32) -> f32 {
        let Some((bx, by)) = self.bucket_xy else {
            return 0.0;
        };
        let d = dist_sq(bx, by, ball_x_mm, ball_y_mm).sqrt();
        // 0..2400mm arena -> balls within ~400mm of bucket get ~0.12-0.15 bonus.
        0.15 * (1.0 - (d / 2400.0).clamp(0.0, 1.0))
    }

    /// Shortest turn direction toward the remembered bucket: `+1` = right (CW), `-1` = left (CCW).
    pub fn bucket_turn_hint(&self) -> Option<i32> {
        let (bx, by) = self.bucket_xy?;
        let dx = bx - self.x_mm;
        let dy = by - self.y_mm;
        if dx * dx + dy * dy < 25.0 * 25.0 {
            return None;
        }
        let target_theta = dy.atan2(dx);
        let delta = wrap_angle(target_theta - self.theta_rad);
        if delta.abs() < 0.08 {
            None
        } else if delta > 0.0 {
            Some(-1)
        } else {
            Some(1)
        }
    }

    /// Track stall when chassis is commanded to move but encoders barely tick.
    pub fn check_stall(
        &mut self,
        commanding_motion: bool,
        abs_tick_sum: i32,
        now: Instant,
        timeout_ms: u64,
    ) -> bool {
        if timeout_ms == 0 || !commanding_motion || abs_tick_sum >= STALL_TICK_THRESHOLD {
            self.stall_since = None;
            return false;
        }
        let since = *self.stall_since.get_or_insert(now);
        if now.saturating_duration_since(since) >= Duration::from_millis(timeout_ms) {
            self.stall_since = None;
            true
        } else {
            false
        }
    }

    pub fn reset_stall(&mut self) {
        self.stall_since = None;
    }

    pub fn reset_sweep(&mut self) {
        self.sweep_accum_rad = 0.0;
    }

    /// Accumulate absolute rotation during a ball search sweep; returns total swept radians.
    pub fn accumulate_sweep(&mut self, dtheta_rad: f32) -> f32 {
        self.sweep_accum_rad += dtheta_rad.abs();
        self.sweep_accum_rad
    }

    pub fn swept_full_circle(&self) -> bool {
        self.sweep_accum_rad >= TAU * 0.95
    }

    /// Project a visual observation `(distance_mm, bearing_rad)` into world coordinates.
    /// `bearing_rad`: positive = ball is to the left of image center (CCW), negative = right (CW).
    pub fn project_ball(&self, dist_mm: f32, bearing_rad: f32) -> (f32, f32) {
        let ang = self.theta_rad + bearing_rad;
        (
            self.x_mm + dist_mm * ang.cos(),
            self.y_mm + dist_mm * ang.sin(),
        )
    }

    /// Record a failed grab location in world coordinates for `cooldown` duration.
    pub fn add_cooldown(&mut self, x_mm: f32, y_mm: f32, now: Instant, cooldown: Duration) {
        if cooldown.is_zero() {
            return;
        }
        let until = now + cooldown;
        let mut target_idx = 0usize;
        let mut earliest = until;
        for (i, slot) in self.cooldowns.iter().enumerate() {
            match slot {
                None => {
                    target_idx = i;
                    break;
                }
                Some(entry) if now >= entry.until => {
                    target_idx = i;
                    break;
                }
                Some(entry)
                    if dist_sq(entry.x_mm, entry.y_mm, x_mm, y_mm)
                        <= COOLDOWN_RADIUS_MM * COOLDOWN_RADIUS_MM =>
                {
                    target_idx = i;
                    break;
                }
                Some(entry) if entry.until < earliest => {
                    earliest = entry.until;
                    target_idx = i;
                }
                _ => {}
            }
        }
        self.cooldowns[target_idx] = Some(CooldownSlot { x_mm, y_mm, until });
    }

    pub fn is_cooled_down(&self, x_mm: f32, y_mm: f32, now: Instant) -> bool {
        let r2 = COOLDOWN_RADIUS_MM * COOLDOWN_RADIUS_MM;
        self.cooldowns
            .iter()
            .flatten()
            .any(|entry| now < entry.until && dist_sq(entry.x_mm, entry.y_mm, x_mm, y_mm) <= r2)
    }
}

fn dist_sq(ax: f32, ay: f32, bx: f32, by: f32) -> f32 {
    let dx = ax - bx;
    let dy = ay - by;
    dx * dx + dy * dy
}

pub(crate) fn wrap_angle(mut angle: f32) -> f32 {
    while angle > PI {
        angle -= TAU;
    }
    while angle < -PI {
        angle += TAU;
    }
    angle
}

#[cfg(test)]
mod tests {
    #[test]
    fn velocity_pi_rejects_disabled_gain_and_nonfinite_input() {
        let now = Instant::now();
        for (target, actual, kp, ki) in [
            (500., 100., 0., 1.),
            (500., 100., -1., 1.),
            (f32::INFINITY, 1., 1., 1.),
            (1., f32::NAN, 1., 1.),
            (1., 1., 1., f32::INFINITY),
        ] {
            let mut pi = VelocityPi {
                integral: 10.,
                last_time: Some(now),
            };
            assert_eq!(
                pi.update(target, actual, now + Duration::from_millis(30), kp, ki, 25.),
                0.0
            );
            assert_eq!(pi.integral, 0.0);
            assert!(pi.last_time.is_none());
        }
    }

    #[test]
    fn encoder_discontinuity_invalidates_velocity_until_next_valid_pair() {
        let cfg = crate::config::Config::default();
        let now = Instant::now();
        let mut odom = Odometry::default();
        for (tick, count) in [(0, 0), (1, 0), (2, i32::MIN), (3, i32::MIN + 10)] {
            let time = now + Duration::from_millis(tick * 30);
            odom.update_timed(count, count, &cfg.chassis, cfg.motor.ppr, time);
            assert_eq!(
                odom.has_fresh_velocity(time, Duration::from_millis(160)),
                matches!(tick, 1 | 3)
            );
        }
    }

    #[test]
    fn velocity_pi_boosts_on_low_battery_and_clamps_anti_windup() {
        let mut pi = VelocityPi::default();
        let start = Instant::now();
        for tick in 0..150 {
            let trim = pi.update(
                400.,
                300.,
                start + Duration::from_millis(tick * 20),
                0.1,
                1.,
                25.,
            );
            assert!((10.0..=25.0).contains(&trim));
        }
        assert_eq!(pi.integral, 15.);
        assert_eq!(
            pi.update(400., 400., start + Duration::from_secs(4), 0.1, 1., 25.),
            0.
        );
        assert_eq!(pi.integral, 0.);
    }
    #[test]
    fn velocity_pi_unwinds_and_skips_sub_ten_ms_updates() {
        let now = Instant::now();
        let mut pi = VelocityPi {
            integral: 9.,
            last_time: Some(now),
        };
        assert_eq!(
            pi.update(0., 1000., now + Duration::from_millis(5), 0.1, 1., 25.),
            -25.
        );
        assert_eq!(pi.integral, 9.);
        pi.update(0., 1000., now + Duration::from_millis(25), 0.1, 1., 25.);
        assert!(pi.integral < 0.);
        pi.reset();
        assert_eq!(pi.last_time, None);
    }
    use super::*;

    #[test]
    fn integrates_straight_and_turn_and_remembers_bucket_direction() {
        let chassis = ChassisConfig::default();
        let mut odom = Odometry::default();
        odom.update(0, 0, &chassis, 4680);
        let (ds, dth, sum) = odom.update(4680, 4680, &chassis, 4680);
        assert!((ds - PI * 62.0).abs() < 0.2);
        assert!(dth.abs() < 1e-4);
        assert_eq!(sum, 9360);
        odom.record_bucket_here();

        let quarter_ticks = ((PI * chassis.wheel_base_mm / 4.0) / (PI * chassis.wheel_diameter_mm)
            * 4680.0)
            .round() as i32;
        odom.update(4680 - quarter_ticks, 4680 + quarter_ticks, &chassis, 4680);
        assert!((odom.theta_rad - PI / 2.0).abs() < 0.05);
        assert_eq!(odom.bucket_turn_hint(), Some(1));
    }

    #[test]
    fn stall_and_cooldown_behave_deterministically() {
        let mut odom = Odometry::default();
        let t0 = Instant::now();
        assert!(!odom.check_stall(true, 0, t0, 400));
        assert!(!odom.check_stall(true, 2, t0 + Duration::from_millis(200), 400));
        assert!(odom.check_stall(true, 0, t0 + Duration::from_millis(450), 400));

        odom.add_cooldown(500.0, 100.0, t0, Duration::from_secs(15));
        assert!(odom.is_cooled_down(540.0, 130.0, t0 + Duration::from_secs(1)));
        assert!(!odom.is_cooled_down(900.0, 100.0, t0 + Duration::from_secs(1)));
        assert!(!odom.is_cooled_down(540.0, 130.0, t0 + Duration::from_secs(16)));
    }

    #[test]
    fn velocity_braking_distance_and_arena_map_guide_turns() {
        let chassis = ChassisConfig::default();
        let mut odom = Odometry::default();
        let t0 = Instant::now();
        odom.update_timed(0, 0, &chassis, 4680, t0);
        // Move ~194.8 mm in 200ms -> ~974 mm/s -> EMA from 0 -> ~487 mm/s; repeat -> ~730 mm/s.
        odom.update_timed(4680, 4680, &chassis, 4680, t0 + Duration::from_millis(200));
        odom.update_timed(9360, 9360, &chassis, 4680, t0 + Duration::from_millis(400));
        assert!(odom.v_mm_s > 600.0, "v={}", odom.v_mm_s);
        assert!(!odom.is_physically_stopped(35.0, t0 + Duration::from_millis(410)));
        let brake_d = odom.braking_distance_mm(1200.0, 50);
        assert!(brake_d > 150.0, "brake_d={brake_d}");

        // Come to a stop -> physically stopped on the VERY FIRST stationary frame (no 5-frame EMA lag),
        // while pure in-place rotation (inst_v=0, inst_w!=0) must NOT falsely report stopped!
        odom.update_timed(9360, 9360, &chassis, 4680, t0 + Duration::from_millis(450));
        assert!(
            odom.is_physically_stopped(35.0, t0 + Duration::from_millis(460)),
            "fast-stop filter must confirm physical arrest immediately on first zero-tick frame, got v={} w={}",
            odom.v_mm_s,
            odom.omega_rad_s
        );
        // Spinning in place with zero linear speed must NOT trigger physically_stopped.
        let mut spin = Odometry::default();
        spin.update_timed(0, 0, &chassis, 4680, t0);
        spin.update_timed(-200, 200, &chassis, 4680, t0 + Duration::from_millis(40));
        assert!(!spin.is_physically_stopped(35.0, t0 + Duration::from_millis(45)));

        // ArenaMap picks nearest non-cooled-down ball and respects removal.
        let mut map = ArenaMap::default();
        let t1 = t0 + Duration::from_secs(1);
        // Robot is around (390, 0) facing +X. Put one ball to the left (+Y) and a farther one to the right (-Y).
        map.observe_ball(390.0, 400.0, t1);
        map.observe_ball(390.0, -900.0, t1);
        assert_eq!(map.nearest_ball_turn_hint(&odom, t1), Some(-1));
        map.remove_near(390.0, 400.0);
        assert_eq!(map.nearest_ball_turn_hint(&odom, t1), Some(1));
    }
}
