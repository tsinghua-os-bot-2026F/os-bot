//! Second look at distant balls in the original 640x360 coordinate system.
//! P2-race also accepts weak native crops after three matching camera frames.
use super::{GrabPhase, InferTiming, InferenceConfig, Instant, Motor, RobotState, YoloModel};
use crate::{
    camera::CameraFrame,
    config::Config,
    detector::{Box2d, Detection},
    frame_feed::Stamp,
    tpu::TpuError,
};

const W: usize = 384;
const H: usize = 224;
const TOP: usize = 80;
const RIGHT: usize = 640 - W;
const SURVEY_TRACKS: usize = 24;
const P2_FOLLOW_WIDTH: f32 = 96.;

#[derive(Clone, Copy)]
pub(super) enum Window {
    Off,
    Observe,
    Search,
    Survey(bool),
    Follow(Box2d),
}

impl Window {
    fn needs_crop(self, detections: &[Detection], conf: f32, p2: bool) -> bool {
        match self {
            Self::Off => false,
            Self::Survey(_) => true,
            _ => !detections.iter().any(|d| {
                d.cls == 0
                    && d.score.is_finite()
                    && d.score >= conf
                    && !matches!(self, Self::Follow(last) if p2 && !similar(last, d.bbox))
            }),
        }
    }

    pub(super) fn for_hunt(robot: &RobotState, motor: &Motor, cfg: &Config, now: Instant) -> Self {
        if !matches!(robot.grab_phase, GrabPhase::Idle)
            || robot.bucket.is_active()
            || robot.arm_pre_lowered_at.is_some()
            || robot.pickup.waiting(now)
            || !motor.encoder_healthy()
            || robot.field_abort.is_some()
        {
            return Self::Off;
        }
        if !robot.scan.active() {
            if let Some(last) = robot.track.last {
                let limit = if cfg.p2_race() { P2_FOLLOW_WIDTH } else { 56. };
                if last.w <= limit && robot.track.missed < cfg.grab.lost_grace_frames {
                    return Self::Follow(last);
                }
            }
        }
        if !motor.is_commanding_motion()
            && cfg.planner.carry_guard
            && robot.mission.surveying()
            && robot
                .spatial
                .local
                .odom
                .is_physically_stopped(cfg.chassis.stop_v_mm_s, now)
            && robot
                .spatial
                .local
                .odom
                .wheels_stopped(cfg.chassis.stop_v_mm_s)
        {
            Self::Survey(robot.mission.survey_right())
        } else if !motor.is_commanding_motion()
            && robot.scan.stationary(now, &robot.spatial.local.odom)
        {
            Self::Search
        } else {
            Self::Off
        }
    }
}

// Give a short dropout to the visual track before the planner starts a memory
// turn. The ordinary miss path brakes and counts each frame, including frames
// where a different ball is the only full-frame detection.
pub(super) fn waiting_for_ball(robot: &RobotState, detections: &[Detection], cfg: &Config) -> bool {
    if !cfg.p2_race()
        || !cfg.chassis.far_ball_review
        || robot.scan.active()
        || robot.track.missed >= cfg.grab.lost_grace_frames
        || robot.spatial.alignment != crate::odometry::Alignment::Ok
        || robot.spatial.quality == crate::odometry::Quality::Lost
    {
        return false;
    }
    let Some(last) = robot.track.last.filter(|b| b.w <= P2_FOLLOW_WIDTH) else {
        return false;
    };
    // A turn can move a ball farther than the pixel gate in a single frame.
    // An odometry-aligned observation of the same ID still counts.
    let mapped = robot
        .spatial
        .plan
        .locked
        .and_then(|id| robot.spatial.world.get(id))
        .is_some_and(|item| item.visible());
    !mapped && Window::Follow(last).needs_crop(detections, robot.ball_conf, true)
}

#[derive(Default)]
pub(super) struct Review {
    p2_race: bool,
    streak: u8,
    crop: CameraFrame,
    boxes: Vec<Detection>,
    pending: Option<(Stamp, Box2d, usize)>,
    right: bool,
    survey_tracks: Vec<SurveyTrack>,
    attempts: u32,
    accepted: u32,
    #[cfg(feature = "imaging")]
    scenes: Vec<(u64, Vec<u8>)>,
}

#[derive(Clone, Copy, Debug)]
struct SurveyTrack {
    bounds: Box2d,
    streak: u8,
    sequence: u64,
}

fn center_left(cx: f32) -> usize {
    ((cx - W as f32 * 0.5).clamp(0., RIGHT as f32) as usize) & !1
}

// The camera delivers planar I422. A pair of adjacent pixels shares U and V.
fn extract(src: &[u8], left: usize, out: &mut CameraFrame) {
    out.width = W as u16;
    out.height = H as u16;
    out.pixels.clear();
    out.pixels.reserve(W * H * 2);
    for (plane, sub) in [(0, 1), (640 * 360, 2), (640 * 540, 2)] {
        let first = plane + (TOP * 640 + left) / sub;
        for row in 0..H {
            let start = first + row * (640 / sub);
            out.pixels.extend_from_slice(&src[start..start + W / sub]);
        }
    }
}

fn similar(a: Box2d, b: Box2d) -> bool {
    let tolerance = a.w.max(b.w).clamp(12., 36.);
    (a.x - b.x).abs() <= tolerance
        && (a.y - b.y).abs() <= tolerance * 0.65
        && (0.60..=1.65).contains(&(a.w / b.w))
}

fn remap(mut d: Detection, left: usize, conf: f32, max_side: f32) -> Option<Detection> {
    let b = &mut d.bbox;
    if d.cls != 0
        || !d.score.is_finite()
        || d.score < conf
        || !(8.0..=max_side).contains(&b.w)
        || !(8.0..=max_side).contains(&b.h)
        || !(0.65..=1.5).contains(&(b.w / b.h))
        || !(b.x > b.w * 0.5 + 1. && b.x < W as f32 - b.w * 0.5 - 1.)
        || !(b.y > b.h * 0.5 + 1. && b.y < H as f32 - b.h * 0.5 - 1.)
    {
        return None;
    }
    b.x += left as f32;
    b.y += TOP as f32;
    // The first 2.4 m run put weak candidates near y=194.
    (145.0..=250.).contains(&b.y).then_some(d)
}

// The overview and a native crop see the same exposure. A second box on the
// same pixels is neither another obstacle nor an independent confirmation.
fn merge_crop(detections: &mut Vec<Detection>, crop: Detection) {
    if let Some(existing) = detections
        .iter_mut()
        .find(|d| d.cls == 0 && crate::detector::cal_iou(d.bbox, crop.bbox) > 0.40)
    {
        if crop.score > existing.score {
            *existing = crop;
        }
    } else {
        detections.push(crop);
    }
}

impl Review {
    fn survey_observations(&mut self, boxes: &mut [Detection], sequence: u64, conf: f32) {
        self.survey_tracks
            .retain(|track| sequence.saturating_sub(track.sequence) <= 3);
        let mut used = vec![false; self.survey_tracks.len()];
        for detection in boxes {
            let matched = self
                .survey_tracks
                .iter()
                .enumerate()
                .position(|(i, track)| {
                    if used[i] || sequence <= track.sequence || sequence - track.sequence > 3 {
                        return false;
                    }
                    let old = track.bounds;
                    let new = detection.bbox;
                    crate::detector::cal_iou(old, new) > 0.25
                        && (0.60..=1.65).contains(&(new.w / old.w.max(1.)))
                        && (old.x - new.x).abs() < old.w.max(new.w).max(18.)
                });
            let streak = if let Some(index) = matched {
                used[index] = true;
                let track = &mut self.survey_tracks[index];
                track.bounds.x += (detection.bbox.x - track.bounds.x) * 0.35;
                track.bounds.y += (detection.bbox.y - track.bounds.y) * 0.35;
                track.bounds.w += (detection.bbox.w - track.bounds.w) * 0.35;
                track.bounds.h += (detection.bbox.h - track.bounds.h) * 0.35;
                track.streak = track.streak.saturating_add(1);
                track.sequence = sequence;
                track.streak
            } else {
                if self.survey_tracks.len() == SURVEY_TRACKS {
                    self.survey_tracks.remove(0);
                    used.remove(0);
                }
                self.survey_tracks.push(SurveyTrack {
                    bounds: detection.bbox,
                    streak: 1,
                    sequence,
                });
                used.push(true);
                1
            };
            if streak >= 3 && detection.score < conf {
                eprintln!(
                    "[p3-survey] seq={sequence} promoted cx={:.1} cy={:.1} streak={streak} score={:.3}->{conf:.3}",
                    detection.bbox.x, detection.bbox.y, detection.score
                );
                detection.score = conf;
            }
        }
    }

    pub(super) fn new(cfg: &Config, model: &YoloModel) -> Option<Self> {
        let enabled = cfg.assist()
            && cfg.navigation.scan_speed > 0
            && model.input_dimensions() == (W as i32, H as i32)
            && model.model_classes() == Some(1)
            && (cfg.chassis.far_ball_review
                || std::env::var("AKARS_P0_REVIEW").as_deref() == Ok("1"));
        if enabled {
            eprintln!(
                "[far-ball] native=384x224 top={TOP} confirm=2 p2_race={} short_turn=true",
                cfg.p2_race()
            );
        }
        enabled.then(|| Self {
            p2_race: cfg.p2_race(),
            ..Self::default()
        })
    }

    fn previous(&self, stamp: Stamp) -> Option<(Box2d, usize)> {
        self.pending.and_then(|(old, b, left)| {
            (old.sequence.checked_add(1) == Some(stamp.sequence)
                && stamp.delivered > old.delivered
                && stamp.delivered.duration_since(old.delivered).as_millis() <= 160)
                .then_some((b, left))
        })
    }

    pub(super) fn verifying(&self) -> bool {
        self.pending.is_some()
    }

    fn confirm_crop(
        &mut self,
        stamp: Stamp,
        left: usize,
        previous: Option<(Box2d, usize)>,
        window: Window,
        candidate: &mut Detection,
        conf: f32,
    ) -> bool {
        let bounds = candidate.bbox;
        let matched = previous.is_some_and(|(old, _)| similar(old, bounds));
        self.streak = if matched
            && previous.is_some_and(|(old, _)| crate::detector::cal_iou(old, bounds) > 0.25)
        {
            self.streak.saturating_add(1)
        } else {
            1
        };
        self.pending = Some((stamp, bounds, left));
        if candidate.score < conf {
            if !self.p2_race || self.streak < 3 {
                return false;
            }
            candidate.score = conf;
        }
        match window {
            Window::Follow(last) => similar(last, bounds),
            _ => matched,
        }
    }

    pub(super) fn finish(self) {
        eprintln!(
            "[far-ball-summary] attempts={} accepted={}",
            self.attempts, self.accepted
        );
        #[cfg(feature = "imaging")]
        if let Some(dir) = std::env::var_os("AKARS_P0_REVIEW_DIR") {
            for (seq, pixels) in self.scenes {
                let path = std::path::Path::new(&dir).join(format!("far_{seq}.jpg"));
                if let Err(err) = crate::image_bridge::save_yuv422p(&pixels, 640, 360, &path) {
                    eprintln!("[far-ball] seq={seq} snapshot failed: {err}");
                }
            }
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Same camera frame, TPU and timing as the full-frame pass"
    )]
    pub(super) fn check(
        &mut self,
        model: &mut YoloModel,
        frame: &CameraFrame<&[u8]>,
        stamp: Stamp,
        inference: InferenceConfig,
        timing: &mut InferTiming,
        detections: &mut Vec<Detection>,
        conf: f32,
        window: Window,
    ) -> Result<(), TpuError> {
        let previous = self.previous(stamp);
        self.pending = None;
        if !matches!(window, Window::Survey(_)) {
            self.survey_tracks.clear();
        }
        if (frame.width, frame.height) != (640, 360)
            || frame.pixels.len() < 640 * 360 * 2
            || stamp.delivered.elapsed().as_millis() > 70
            || !window.needs_crop(detections, conf, self.p2_race)
        {
            return Ok(());
        }
        // At most one extra pass per frame. Alternate overlapping windows when
        // the full-frame detector is completely silent, even below HINT_CONF.
        let weak = detections
            .iter()
            .filter(|d| {
                d.cls == 0
                    && d.score >= super::field::HINT_CONF
                    && (8.0..=56.).contains(&d.bbox.w)
                    && (145.0..=250.).contains(&d.bbox.y)
            })
            .max_by(|a, b| a.score.total_cmp(&b.score));
        let left = match (window, previous, weak) {
            (Window::Survey(right), _, _) => {
                if right {
                    RIGHT
                } else {
                    0
                }
            }
            (Window::Follow(last), _, _) => center_left(last.x),
            (_, Some((_, left)), _) => left, // Keep the grid fixed for confirmation.
            (_, _, Some(d)) => center_left(d.bbox.x),
            _ => {
                self.right = !self.right;
                if self.right {
                    0
                } else {
                    RIGHT
                }
            }
        };
        if let Window::Survey(right) = window {
            eprintln!(
                "[p3-survey] seq={} side={} crop_left={left}",
                stamp.sequence,
                if right { "right" } else { "left" }
            );
        }
        let start = Instant::now();
        extract(frame.pixels, left, &mut self.crop);
        let copy_us = start.elapsed().as_micros() as i64;
        let mut extra = InferTiming::default();
        self.boxes.clear();
        let local = InferenceConfig {
            confidence_threshold: inference.confidence_threshold.min(super::field::HINT_CONF),
            ..inference
        };
        model.infer_timed_into(&self.crop, local, Some(&mut extra), &mut self.boxes)?;
        timing.forward_us += extra.forward_us;
        timing.preprocess_us += copy_us + extra.preprocess_us;
        timing.resize_us += copy_us + extra.resize_us;
        timing.postprocess_us += extra.postprocess_us;
        self.attempts += 1;
        if matches!(window, Window::Survey(_)) {
            // Retain all neighbours, even if the full frame already saw the
            // middle ball. WorldMap requires repeated views before selection.
            let mut survey = self
                .boxes
                .iter()
                .filter_map(|&d| remap(d, left, super::field::HINT_CONF, 64.))
                .collect::<Vec<_>>();
            self.survey_observations(&mut survey, stamp.sequence, conf);
            for d in survey {
                merge_crop(detections, d);
                self.accepted += 1;
            }
            return Ok(());
        }
        // Retain a few stopped frames. JPEG encoding and disk writes wait for shutdown.
        #[cfg(feature = "imaging")]
        if matches!(window, Window::Search | Window::Observe)
            && matches!(self.attempts, 1 | 7 | 15 | 23)
        {
            self.scenes
                .push((stamp.sequence, frame.pixels[..640 * 360 * 2].to_vec()));
        }
        // Allow growth as the robot passes from far to mid range. A new
        // acquisition still has the original 64 px and two-frame gates.
        let max_side = match window {
            Window::Follow(last) if self.p2_race => (last.w * 1.3).clamp(64., 112.),
            _ => 64.,
        };
        let floor = if self.p2_race && matches!(window, Window::Search | Window::Follow(_)) {
            conf.min(0.35)
        } else {
            conf
        };
        let best = self
            .boxes
            .iter()
            .filter_map(|&d| remap(d, left, floor, max_side))
            .filter(|d| !matches!(window, Window::Follow(last) if !similar(last,d.bbox)))
            .max_by(|a, b| a.score.total_cmp(&b.score));
        if let Some(mut d) = best {
            let raw = d.score;
            let accepted = self.confirm_crop(stamp, left, previous, window, &mut d, conf);
            if accepted {
                self.accepted += 1;
                merge_crop(detections, d);
            }
            eprintln!("[far-ball] seq={} left={left} score={:.3} cx={:.1} cy={:.1} w={:.1} accepted={accepted} extra_us={}",
                stamp.sequence, raw, d.bbox.x, d.bbox.y, d.bbox.w, start.elapsed().as_micros());
        } else if self.attempts <= 2 || self.attempts.is_multiple_of(10) {
            let peak = self
                .boxes
                .iter()
                .filter(|d| d.cls == 0)
                .map(|d| d.score)
                .fold(0., f32::max);
            eprintln!(
                "[far-ball] seq={} left={left} held=false peak={peak:.3} extra_us={}",
                stamp.sequence,
                start.elapsed().as_micros()
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn p2_follows_the_original_ball_past_56px_despite_another_strong_box() {
        let mut cfg: Config = toml::from_str(include_str!("../../profiles/08-p2.toml")).unwrap();
        cfg.race_recovery = true;
        let mut robot = RobotState::default();
        let last = Box2d {
            x: 310.,
            y: 205.,
            w: 74.,
            h: 72.,
        };
        robot.track.last = Some(last);
        let window = Window::for_hunt(&robot, &Motor::mock(), &cfg, Instant::now());
        assert!(matches!(window, Window::Follow(_)));
        let other = Detection {
            bbox: Box2d { x: 540., ..last },
            score: 0.95,
            ..Default::default()
        };
        let mut frame = vec![other];
        assert!(window.needs_crop(&frame, 0.5, true));
        let crop = Detection {
            bbox: Box2d {
                x: 194.,
                y: 128.,
                w: 80.,
                h: 78.,
            },
            score: 0.72,
            ..Default::default()
        };
        let left = center_left(last.x);
        assert!(remap(crop, left, 0.5, 64.).is_none());
        merge_crop(&mut frame, remap(crop, left, 0.5, 96.).unwrap());
        assert!(!window.needs_crop(&frame, 0.5, true));
        assert_eq!(
            robot
                .track
                .select(&frame, 640, 360, 8, None)
                .unwrap()
                .bbox
                .x,
            312.
        );
    }

    #[test]
    fn weak_p2_crops_need_three_fresh_overlapping_views() {
        let mut review = Review {
            p2_race: true,
            ..Default::default()
        };
        let start = Instant::now();
        let mut check = |sequence, x| {
            let delivered = start + Duration::from_millis(sequence * 50);
            let stamp = Stamp {
                sequence,
                requested: delivered,
                delivered,
            };
            let mut d = Detection {
                bbox: Box2d {
                    x,
                    y: 195.,
                    w: 16.,
                    h: 16.,
                },
                score: 0.38,
                ..Default::default()
            };
            let previous = review.previous(stamp);
            let ok = review.confirm_crop(stamp, 0, previous, Window::Search, &mut d, 0.5);
            assert_eq!(d.score >= 0.5, ok);
            ok
        };
        assert!(!check(1, 160.));
        assert!(!check(2, 161.));
        assert!(!check(4, 160.));
        assert!(!check(5, 221.));
        assert!(!check(6, 220.));
        assert!(check(7, 222.));
    }

    #[test]
    fn survey_merges_repeat_pixels_but_keeps_both_neighbours() {
        let obs = |x, w, score| Detection {
            bbox: Box2d {
                x,
                y: 192.,
                w,
                h: 18.,
            },
            score,
            ..Default::default()
        };
        let mut frame = vec![obs(325.3, 13.4, 0.373), obs(193., 14., 0.261)];
        merge_crop(&mut frame, obs(324.7, 16.4, 0.627));
        merge_crop(&mut frame, obs(455., 14., 0.739));
        assert_eq!(frame.len(), 3);
        assert_eq!(frame[0].score, 0.627);
        assert_eq!(frame[1].score, 0.261);
    }

    #[test]
    fn survey_promotes_only_three_independent_matching_views() {
        let mut review = Review::default();
        let box_at = || Detection {
            bbox: Box2d {
                x: 193.,
                y: 192.,
                w: 14.,
                h: 18.,
            },
            score: 0.373,
            ..Default::default()
        };
        for sequence in 10..=12 {
            let mut boxes = [box_at()];
            review.survey_observations(&mut boxes, sequence, 0.5);
            assert_eq!(boxes[0].score >= 0.5, sequence == 12);
        }
    }

    #[test]
    fn native_tiles_keep_i422_planes_and_even_chroma_alignment() {
        let src: Vec<u8> = (0..640 * 360 * 2).map(|i| (i % 251) as u8).collect();
        let mut crop = CameraFrame::default();
        for (cx, left) in [(21., 0), (343., 150), (576., 256)] {
            assert_eq!(center_left(cx), left);
            extract(&src, left, &mut crop);
            assert_eq!(crop.pixels.len(), W * H * 2);
            for (plane, dst, sub) in [
                (0, 0, 1),
                (640 * 360, W * H, 2),
                (640 * 540, W * H * 3 / 2, 2),
            ] {
                for y in 0..H {
                    let a = plane + ((y + TOP) * 640 + left) / sub;
                    let b = dst + y * W / sub;
                    assert_eq!(&crop.pixels[b..b + W / sub], &src[a..a + W / sub]);
                }
            }
        }
    }

    #[test]
    fn right_tile_keeps_global_coordinates_and_rejects_weak_or_cut_boxes() {
        let mut d = Detection {
            bbox: Box2d {
                x: 320.,
                y: 115.,
                w: 22.,
                h: 21.,
            },
            score: 0.261,
            ..Default::default()
        };
        assert!(remap(d, RIGHT, 0.5, 64.).is_none());
        d.score = 0.627;
        let b = remap(d, RIGHT, 0.5, 64.).unwrap().bbox;
        assert_eq!((b.x, b.y, b.w, b.h), (576., 195., 22., 21.));
        assert!(similar(b, Box2d { x: 578., ..b }));
        assert!(!similar(b, Box2d { x: 226., ..b }));
        d.bbox.x = 378.;
        assert!(remap(d, RIGHT, 0.5, 64.).is_none());
    }

    #[test]
    fn confirmation_needs_a_fresh_consecutive_image() {
        let t = Instant::now();
        let stamp = |sequence, ms| Stamp {
            sequence,
            requested: t,
            delivered: t + Duration::from_millis(ms),
        };
        let review = Review {
            pending: Some((stamp(20, 0), Box2d::default(), RIGHT)),
            ..Default::default()
        };
        assert!(review.previous(stamp(20, 10)).is_none());
        assert!(review.previous(stamp(21, 0)).is_none());
        assert_eq!(review.previous(stamp(21, 67)).unwrap().1, RIGHT);
        assert!(review.previous(stamp(22, 70)).is_none());
        assert!(review.previous(stamp(21, 170)).is_none());
    }
}
