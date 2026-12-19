use super::*;

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Pair {
    pub ball: Id,
    pub bucket: Option<Id>,
    pub key: Option<u32>,
    pub class: u8,
    pub inner: bool,
    pub cost: f32,
}

impl Pair {
    fn better(self, b: Self) -> bool {
        (self.class, self.inner) < (b.class, b.inner)
            || ((self.class, self.inner) == (b.class, b.inner) && self.cost < b.cost)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Group {
    // Preserve the original centre when one end of a row has been removed.
    middle: Option<Id>,
    ends: [Id; 2],
}

impl Group {
    pub(super) fn classify(&mut self, balls: &[&Object]) -> Vec<Id> {
        if balls.len() < 3 {
            if balls.len() == 2 && self.ends.iter().any(|id| balls.iter().any(|b| b.id == *id)) {
                return self
                    .middle
                    .into_iter()
                    .filter(|id| balls.iter().any(|b| b.id == *id))
                    .collect();
            }
            return vec![];
        }
        *self = Self::default();
        // An interior ball has neighbours in opposite directions in the world
        // frame. This also works for diagonal rows and does not depend on yaw.
        let mut inner = Vec::new();
        for &b in balls {
            let mut neighbours = balls
                .iter()
                .copied()
                .filter(|x| x.id != b.id)
                .collect::<Vec<_>>();
            neighbours.sort_by(|a, c| {
                b.position
                    .distance(a.position)
                    .total_cmp(&b.position.distance(c.position))
            });
            // Do not pin the row direction to the nearest neighbour: in a
            // dense two-row layout that is often the ball in the adjacent
            // row, so true left/right neighbours otherwise look only ~90°
            // apart and interior balls are misclassified as edges.
            let mut opposing = None;
            for (index, first) in neighbours.iter().enumerate() {
                let first_distance = b.position.distance(first.position);
                for other in neighbours.iter().skip(index + 1) {
                    let angle = wrap_angle(
                        b.position.bearing(other.position) - b.position.bearing(first.position),
                    )
                    .abs();
                    let other_distance = b.position.distance(other.position);
                    if angle > 138f32.to_radians()
                        && other_distance < 3.0 * first_distance.max(150.)
                    {
                        let score = first_distance + other_distance;
                        if opposing.is_none_or(|(best, _, _)| score < best) {
                            opposing = Some((score, first.id, other.id));
                        }
                    }
                }
            }
            if let Some((_, first, other)) = opposing {
                inner.push(b.id);
                if balls.len() == 3 {
                    self.middle = Some(b.id);
                    self.ends = [first, other];
                }
            }
        }
        inner
    }

    pub fn choose(
        &mut self,
        s: &Spatial,
        mem: &Memory,
        scene: &Scene,
        now: Instant,
        cfg: &Config,
        seq: u64,
    ) -> Option<Pair> {
        let pose = scene.pose;
        let balls = s
            .world
            .objects()
            .filter(|o| o.kind == Kind::Ball && o.eligible(now, cfg))
            .filter(|o| {
                scene
                    .court
                    .fits(o.position, cfg.camera.ball_diameter_mm * 0.5)
            })
            .collect::<Vec<_>>();
        let inner = self.classify(&balls);
        let mut goals: Vec<(Option<&Object>, Option<&memory::Red>)> = s
            .world
            .objects()
            .filter(|o| o.kind == Kind::Bucket && o.eligible(now, cfg))
            .filter(|o| scene.court.corner(o.position))
            .map(|o| (Some(o), mem.mapped(o.id)))
            .collect();
        // A remembered direction cannot prove an obstacle-free trip.
        let mut bearings = mem
            .reds()
            .filter(|r| r.confirmed && r.coordinate(s, now, cfg).is_none())
            .collect::<Vec<_>>();
        bearings.sort_by_key(|r| std::cmp::Reverse((r.seen, r.streak)));
        for r in bearings {
            if goals.len() >= cfg.world_map.max_buckets {
                break;
            }
            if !goals.iter().any(|(b, red)| {
                b.is_some_and(|o| wrap_angle(r.origin.bearing(o.position) - r.yaw).abs() < 0.18)
                    || red.is_some_and(|other| {
                        other.sequence != r.sequence
                            && wrap_angle(
                                r.direction(pose, s, now, cfg) - other.direction(pose, s, now, cfg),
                            )
                            .abs()
                                < 0.12
                    })
            }) {
                goals.push((None, Some(r)));
            }
        }
        if goals.is_empty() {
            goals.push((None, None));
        }
        let dp = crate::route::joint_costs(&s.world, pose, now, cfg);
        let mut best: Option<Pair> = None;
        let mut selected_reason = "no_safe_pair";
        let speed = cfg.planner.travel_mm_s.max(1.);
        let spin = cfg.planner.turn_deg_s.max(1.).to_radians();
        for b in balls {
            let (range, angle) = pose.relative(b.position);
            // Field calibration: ball centre 115 mm ahead of the lens.
            let axle = pose.project(Point::polar(
                (range - cfg.camera.forward_mm - 115.).max(0.),
                angle,
            ));
            let mut loaded = scene.clone();
            loaded.discs.retain(|d| d.id != Some(b.id));
            loaded.pose = Pose {
                position: axle,
                heading: pose.heading + angle,
            };
            let approach = loaded.blocker(pose.position, b.position, None);
            let pivot = loaded.turn_clear(cfg) && scene.court.fits(axle, scene.margin);
            let inbound = range / speed + angle.abs() / spin;
            for &(bucket, red) in &goals {
                let mut pair = Pair {
                    ball: b.id,
                    bucket: bucket.map(|o| o.id),
                    key: red.map(|r| r.key),
                    class: 0,
                    inner: inner.contains(&b.id),
                    cost: inbound + b.uncertainty(now) / speed,
                };
                let mut reason = "direct";
                let mut extra = 0.;
                let mut obstruction = approach;
                let mut feasible = true;
                if scene.unknown {
                    reason = "uncertain_view";
                    feasible = false;
                } else if approach.is_some() {
                    reason = "pickup_blocked";
                    feasible = false;
                } else if !pivot {
                    reason = "pivot_blocked";
                    feasible = false;
                } else if let Some(goal) = bucket {
                    let (distance, angle) = loaded.pose.relative(goal.position);
                    if let Some(d) = loaded.delivery_blocker(axle, goal, cfg) {
                        obstruction = Some(d);
                        if let Some(m) = cfg
                            .planner
                            .carry_detour
                            .then(|| loaded.bypass(goal, now, cfg))
                            .flatten()
                        {
                            reason = "detour";
                            pair.class = 1;
                            extra = (m.length() - distance).max(0.) / speed + 2.;
                        } else {
                            reason = "carry_blocked";
                            feasible = false;
                        }
                    } else if !loaded.exit_clear(axle, goal, cfg) {
                        reason = "exit_pivot_blocked";
                        feasible = false;
                    }
                    // P2 discounted dynamic program includes future balls, bucket
                    // exit heading and travel. Account for the actual bypass too.
                    let total = dp
                        .iter()
                        .find(|v| v.ball == Some(b.id) && v.bucket == goal.id)
                        .map_or(inbound + distance / speed + angle.abs() / spin, |v| v.cost);
                    pair.cost =
                        total + extra + (b.uncertainty(now) + goal.uncertainty(now)) / speed;
                } else if let Some(r) = red {
                    reason = "direction_only";
                    pair.class = 2;
                    let yaw = r.direction(loaded.pose, s, now, cfg);
                    pair.cost += yaw.abs() / spin + r.origin.distance(axle) / speed * 0.25;
                    // A bearing does not define a safe straight line. Prefer the
                    // open side, then require a new visual check after pickup.
                    if let Some(d) =
                        loaded.blocker(axle, loaded.pose.project(Point::polar(1100., yaw)), r.id)
                    {
                        obstruction = Some(d);
                        pair.cost += 4.;
                        pair.class = 3;
                        reason = "direction_needs_recheck";
                    }
                } else {
                    reason = "bucket_unknown";
                    pair.class = 4;
                }
                feasible &= pair.cost.is_finite();
                eprintln!("[p3-pair] seq={seq} ball={} bucket={} red={} inner={} class={} feasible={feasible} reason={reason} obstacle={:?} approach_mm={range:.0} pivot={pivot} cost_s={:.3} detour_s={extra:.2} ball_error_mm={:.1} bucket_error_mm={:.1}",
                    b.id,pair.bucket.unwrap_or(0),pair.key.unwrap_or(0),pair.inner,pair.class,obstruction.map(|d|(d.id,d.center)),pair.cost,b.uncertainty(now),bucket.map_or(-1.,|o|o.uncertainty(now)));
                if feasible && best.is_none_or(|old| pair.better(old)) {
                    selected_reason = reason;
                    best = Some(pair);
                }
            }
        }
        eprintln!(
            "[p3-select] seq={seq} priority=feasible,direct,edge,discounted_time reason={selected_reason} chosen={best:?}"
        );
        best
    }
}
