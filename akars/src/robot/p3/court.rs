//! The diagram has a central start and two buckets next to the start rail.
//! Dimensions are a veto/observation prior, never injected as measurements.
//! Origin is the starting axle, with the positive axis into the 2.4 m court.
use super::*;
use crate::{bucket::BucketResult, frame_feed::Stamp};

const HALF: f32 = 1200.;
const START_INSET: f32 = 165.;
const CORNER: f32 = 1035.;
const WALLS: [f32; 4] = [-START_INSET, -HALF, 2400. - START_INSET, HALF];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) enum Court {
    #[default]
    Off,
    Active,
    Lost,
}

impl Court {
    pub fn fits(self, p: Point, padding: f32) -> bool {
        match self {
            Self::Off => true,
            Self::Lost => false,
            Self::Active => clearance(p, WALLS).is_some_and(|d| d >= padding),
        }
    }

    pub fn corner(self, p: Point) -> bool {
        self == Self::Off
            || (self == Self::Active
                && p.forward.abs() < 430.
                && (670.0..=1190.).contains(&p.left.abs()))
    }

    fn projected_corner(
        at: Pose,
        b: BucketResult,
        w: i32,
        h: i32,
        cfg: &Config,
    ) -> Option<(i8, f32)> {
        let bearing = memory::bearing(b, w, cfg);
        let measured = cfg
            .camera
            .map_measurement(Kind::Bucket, b.bounds(), w, h, 0.95);
        let full = b.x > 2 && b.x + b.w < w - 2;
        let lens = at.project(Point {
            forward: cfg.camera.forward_mm,
            left: cfg.camera.left_mm,
        });
        let px = b.w as f32 * cfg.camera.image_width / w.max(1) as f32;
        let rough = cfg.camera.fx * cfg.camera.bucket_diameter_mm
            / (px.max(1.)
                * (bearing - cfg.camera.yaw_deg.to_radians())
                    .cos()
                    .max(0.5)
                    .powi(2));
        let estimate = measured.map(|m| at.project(m.local)).or_else(|| {
            full.then(|| {
                Pose {
                    position: lens,
                    heading: at.heading + bearing,
                }
                .project(Point::polar(rough, 0.))
            })
        });
        [-1i8, 1]
            .into_iter()
            .filter_map(|side| {
                let center = Point {
                    forward: 0.,
                    left: CORNER * side as f32,
                };
                let range = lens.distance(center);
                let delta = wrap_angle(lens.bearing(center) - at.heading - bearing).abs();
                let near = range < 610. && b.area_ratio >= 0.10;
                let tolerance = (260. / range.max(300.)).atan() + if full { 0.085 } else { 0.30 };
                if delta > tolerance && !near {
                    return None;
                }
                if near && delta > 1.15 {
                    return None;
                }
                let residual = if let Some(p) = estimate {
                    // The bucket beyond the divider can be almost exactly
                    // collinear. Reject a resolved out-of-court range even then.
                    if !near && (p.left * side as f32 > 1190. || p.distance(center) > 445.) {
                        return None;
                    }
                    p.distance(center)
                } else {
                    300.
                };
                Some((side, delta * range + residual))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }
}

impl Mission {
    pub(in crate::robot) fn configure_court(&mut self, cfg: &Config, limit: Option<u8>) {
        if cfg.planner.carry_guard && limit == Some(10) {
            self.memory.court = Court::Active;
            eprintln!("[p3-court] 2400x2400 start_inset_mm={START_INSET} corner_offset_mm={CORNER} observations_required=true");
        }
    }

    // Run before both map insertion and HSV tracking. Keep frame indices
    // consistent and allow at most one red component for each real corner.
    pub(in crate::robot) fn screen_reds(
        &self,
        s: &Spatial,
        stamp: Stamp,
        w: i32,
        h: i32,
        boxes: &mut Vec<BucketResult>,
        cfg: &Config,
    ) {
        if self.memory.court != Court::Active || boxes.is_empty() {
            return;
        }
        let mid = stamp.requested + stamp.delivered.saturating_duration_since(stamp.requested) / 2;
        let Some(pose) = mid
            .checked_sub(Duration::from_millis(cfg.localization.frame_delay_ms))
            .and_then(|at| s.local.pose_at(at, cfg))
        else {
            boxes.clear();
            return;
        };
        let mut best = [None::<(usize, f32)>; 2];
        for (i, &b) in boxes.iter().enumerate() {
            if let Some((side, cost)) = Court::projected_corner(pose, b, w, h, cfg) {
                let slot = &mut best[usize::from(side > 0)];
                if slot.is_none_or(|(_, old)| cost < old) {
                    *slot = Some((i, cost));
                }
            }
        }
        let mut i = 0;
        boxes.retain(|b| {
            let keep = best.iter().flatten().any(|&(j, _)| j == i);
            if !keep {
                eprintln!(
                    "[p3-court] seq={} reject=outside_or_duplicate_red cx={} width={}",
                    stamp.sequence, b.cx, b.w
                );
            }
            i += 1;
            keep
        });
    }
}
