use crate::{config::CameraGeometry, detector::Box2d, odometry::wrap_angle};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub forward: f32,
    pub left: f32,
}

impl Point {
    pub fn polar(distance: f32, bearing: f32) -> Self {
        Self {
            forward: distance * bearing.cos(),
            left: distance * bearing.sin(),
        }
    }
    pub fn distance(self, other: Self) -> f32 {
        (self.forward - other.forward).hypot(self.left - other.left)
    }
    pub fn bearing(self, other: Self) -> f32 {
        (other.left - self.left).atan2(other.forward - self.forward)
    }
    pub fn blend(self, other: Self, gain: f32) -> Self {
        Self {
            forward: self.forward + gain * (other.forward - self.forward),
            left: self.left + gain * (other.left - self.left),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub position: Point,
    pub heading: f32,
}

impl Pose {
    pub fn backed_mm(self, current: Point) -> f32 {
        let (sin, cos) = self.heading.sin_cos();
        (self.position.forward - current.forward) * cos + (self.position.left - current.left) * sin
    }

    pub fn project(self, local: Point) -> Point {
        let (sin, cos) = self.heading.sin_cos();
        Point {
            forward: self.position.forward + local.forward * cos - local.left * sin,
            left: self.position.left + local.forward * sin + local.left * cos,
        }
    }
    pub fn relative(self, target: Point) -> (f32, f32) {
        (
            self.position.distance(target),
            wrap_angle(self.position.bearing(target) - self.heading),
        )
    }
    pub fn interpolate(self, other: Self, fraction: f32) -> Self {
        Self {
            position: self.position.blend(other.position, fraction),
            heading: wrap_angle(self.heading + wrap_angle(other.heading - self.heading) * fraction),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Kind {
    #[default]
    Ball,
    Bucket,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Measurement {
    pub local: Point,
    pub error_mm: f32,
    pub confidence: f32,
}

impl CameraGeometry {
    pub fn valid(&self) -> bool {
        [
            self.image_width,
            self.image_height,
            self.fx,
            self.fy,
            self.height_mm,
            self.ball_diameter_mm,
            self.bucket_diameter_mm,
            self.bucket_height_mm,
            self.deposit_rim_mm,
        ]
        .iter()
        .all(|value| (1.0..=10_000.).contains(value))
            && (0.0..=self.image_width).contains(&self.cx)
            && (0.0..=self.image_height).contains(&self.cy)
            && self.pitch_deg.abs() < 85.
            && self.yaw_deg.abs() <= 90.
            && self.forward_mm.abs() < 1000.
            && self.left_mm.abs() < 1000.
            && self
                .distortion
                .iter()
                .chain(self.ground_h.iter())
                .all(|value| value.is_finite())
            && self
                .claw_mask
                .iter()
                .all(|value| (0.0..=1.).contains(value))
            && self.claw_mask[0] < self.claw_mask[2]
            && self.claw_mask[1] < self.claw_mask[3]
            && (0.001..=0.25).contains(&self.ground_min_down)
    }

    pub fn in_claw(&self, bounds: Box2d, width: i32, height: i32) -> bool {
        let [left, top, right, bottom] = self.claw_mask;
        let horizontal = bounds.x / width as f32;
        let vertical = bounds.y / height as f32;
        (left..=right).contains(&horizontal) && (top..=bottom).contains(&vertical)
    }

    fn normalized(&self, pixel_x: f32, pixel_y: f32) -> (f32, f32) {
        let raw_x = (pixel_x - self.cx) / self.fx;
        let raw_y = (pixel_y - self.cy) / self.fy;
        let [first, second, tangent_x, tangent_y, third] = self.distortion;
        let (mut horizontal, mut vertical) = (raw_x, raw_y);
        for _ in 0..5 {
            let radius = horizontal * horizontal + vertical * vertical;
            let radial = 1. + radius * (first + radius * (second + radius * third));
            let cross = 2. * horizontal * vertical;
            let dx = tangent_x * cross + tangent_y * (radius + 2. * horizontal * horizontal);
            let dy = tangent_y * cross + tangent_x * (radius + 2. * vertical * vertical);
            horizontal = (raw_x - dx) / radial;
            vertical = (raw_y - dy) / radial;
        }
        (horizontal, vertical)
    }

    fn ground(&self, pixel_x: f32, pixel_y: f32) -> Option<Point> {
        let (horizontal, vertical) = self.normalized(pixel_x, pixel_y);
        if self.ground_h != [0.; 9] {
            let column = horizontal * self.fx + self.cx;
            let row = vertical * self.fy + self.cy;
            let component = |index: usize| {
                self.ground_h[index] * column
                    + self.ground_h[index + 1] * row
                    + self.ground_h[index + 2]
            };
            let divisor = component(6);
            if divisor.abs() < 1e-6 {
                return None;
            }
            return Some(Point {
                forward: component(0) / divisor,
                left: component(3) / divisor,
            });
        }
        let (sin, cos) = self.pitch_deg.to_radians().sin_cos();
        let down = sin + vertical * cos;
        if down <= self.ground_min_down {
            return None;
        }
        let depth = self.height_mm / down;
        Some(Point {
            forward: depth * (cos - vertical * sin),
            left: -horizontal * depth,
        })
    }

    /// Size-only cue when one pixel near the horizon moves the
    /// ground intersection by hundreds of mm. Never range a truncated ball.
    pub(crate) fn ball_with_size_fallback(&self,b:Box2d,w:i32,h:i32,score:f32)->Option<Measurement>{
        match self.map_measurement_reason(Kind::Ball,b,w,h,score) {
            Ok(m)=>Some(m),
            Err("horizon"|"ground_width_disagreement")=>{
                let px=b.w*self.image_width/w as f32;
                let bottom=(b.y+b.h*0.5)*self.image_height/h as f32;
                let depth=self.fx*self.ball_diameter_mm/px;
                if !(80.0..=4200.).contains(&depth) || bottom<self.cy-3.
                    || bottom>self.cy+self.fy*self.height_mm/depth*1.9+15.
                    || !(0.62..=1.55).contains(&(b.w/b.h)) {return None;}
                let lens=Pose{position:Point{forward:self.forward_mm,left:self.left_mm},heading:self.yaw_deg.to_radians()};
                Some(Measurement{local:lens.project(Point{forward:depth,
                    left:(self.cx-b.x*self.image_width/w as f32)*depth/self.fx}),
                    error_mm:38.+depth*0.12,confidence:score})
            }
            Err(_)=>None,
        }
    }

    /// The P2 camera is just 40 mm above the floor. At 4 m, a bucket's
    /// foot is only five pixels below the horizon. Use the known diameter
    /// when that intersection is unstable, with a larger range uncertainty.
    pub(crate) fn p2_bucket(
        &self,
        bounds: Box2d,
        width: i32,
        height: i32,
        score: f32,
    ) -> Option<Measurement> {
        match self.map_measurement_reason(Kind::Bucket, bounds, width, height, score) {
            Ok(measurement) => return Some(measurement),
            Err("horizon" | "ground_width_disagreement" | "out_of_range") => {}
            Err(_) => return None,
        }
        if bounds.y - bounds.h * 0.5 <= 1. || self.calibrated {
            return None;
        }
        let sx = self.image_width / width as f32;
        let sy = self.image_height / height as f32;
        let depth = self.fx * self.bucket_diameter_mm / (bounds.w * sx);
        let expected_height = self.fy * self.bucket_height_mm / depth;
        let bottom = (bounds.y + bounds.h * 0.5) * sy;
        let ground_y = self.cy + self.fy * self.height_mm / depth;
        let local = Point {
            forward: depth,
            left: (self.cx - bounds.x * sx) * depth / self.fx,
        };
        let range = local.distance(Point::default());
        if !(1600.0..=4200.).contains(&range)
            || !(0.65..=1.4).contains(&(bounds.h * sy / expected_height))
            || (bottom - ground_y).abs() > 10.
        {
            return None;
        }
        let camera = Pose {
            position: Point { forward: self.forward_mm, left: self.left_mm },
            heading: self.yaw_deg.to_radians(),
        };
        Some(Measurement {
            local: camera.project(local),
            error_mm: 40. + 0.10 * range,
            confidence: score.min(0.75),
        })
    }

    pub fn map_measurement(
        &self,
        kind: Kind,
        bounds: Box2d,
        width: i32,
        height: i32,
        score: f32,
    ) -> Option<Measurement> {
        self.map_measurement_reason(kind, bounds, width, height, score).ok()
    }

    pub(crate) fn map_measurement_reason(
        &self,
        kind: Kind,
        bounds: Box2d,
        width: i32,
        height: i32,
        score: f32,
    ) -> Result<Measurement, &'static str> {
        if bounds.y + bounds.h * 0.5 >= height as f32 - 2. {
            return Err("bottom_cut");
        }
        if kind == Kind::Ball && bounds.y - bounds.h * 0.5 <= 1. {
            return Err("top_cut");
        }
        if bounds.x - bounds.w * 0.5 <= 1. || bounds.x + bounds.w * 0.5 >= width as f32 - 1. {
            return Err("side_cut");
        }
        self.measure_checked(kind, bounds, width, height, score)
    }

    pub fn measure(
        &self,
        kind: Kind,
        bounds: Box2d,
        width: i32,
        height: i32,
        score: f32,
    ) -> Option<Measurement> {
        self.measure_checked(kind, bounds, width, height, score).ok()
    }

    fn measure_checked(
        &self,
        kind: Kind,
        bounds: Box2d,
        width: i32,
        height: i32,
        score: f32,
    ) -> Result<Measurement, &'static str> {
        if width <= 0
            || height <= 0
            || !self.valid()
            || !(0.01..=1.).contains(&score)
            || (width as f32 * self.image_height / (height as f32 * self.image_width) - 1.).abs()
                > 0.02
            || !(3.0..width as f32).contains(&bounds.w)
            || !(3.0..=height as f32).contains(&bounds.h)
            || !(0.0..width as f32).contains(&bounds.x)
            || !(0.0..height as f32).contains(&bounds.y)
            || bounds.x - bounds.w * 0.5 <= 1.
            || bounds.x + bounds.w * 0.5 >= width as f32 - 1.
        {
            return Err("invalid_geometry");
        }
        let clipped = bounds.y + bounds.h * 0.5 >= height as f32 - 2.;
        let cut_top = bounds.y - bounds.h * 0.5 <= 1.;
        if cut_top && clipped {
            return Err("both_vertical_edges");
        }
        let scale_x = self.image_width / width as f32;
        let scale_y = self.image_height / height as f32;
        let pixel_x = bounds.x * scale_x;
        let pixel_y = bounds.y * scale_y;
        let span = bounds.w * scale_x;
        let tall = bounds.h * scale_y;
        let ball = kind == Kind::Ball;
        let diameter = if ball {
            self.ball_diameter_mm
        } else {
            self.bucket_diameter_mm
        };
        if !clipped && !cut_top && ball && !(0.55..=1.65).contains(&(span / tall)) {
            return Err("ball_aspect");
        }
        let side_a = self.normalized(pixel_x - span * 0.5, pixel_y).0;
        let side_b = self.normalized(pixel_x + span * 0.5, pixel_y).0;
        if !side_a.is_finite() || !side_b.is_finite() || side_b <= side_a + 1e-6 {
            return Err("lens_distortion");
        }
        let angle_a = side_a.atan();
        let angle_b = side_b.atan();
        let half_angle = 0.5 * (angle_b - angle_a);
        if !half_angle.is_finite()
            || half_angle <= 1e-4
            || half_angle >= std::f32::consts::FRAC_PI_2 - 0.05
        {
            return Err("invalid_span");
        }
        let mid_angle = 0.5 * (angle_a + angle_b);
        let depth = (diameter * 0.5 / half_angle.tan()) * mid_angle.cos();
        if !depth.is_finite() || depth <= 1. {
            return Err("invalid_depth");
        }
        let (horizontal, vertical) = self.normalized(pixel_x, pixel_y);
        let (sin, cos) = self.pitch_deg.to_radians().sin_cos();
        if !ball && cut_top {
            let expected_height = self.fy * self.bucket_height_mm * cos / depth;
            if !(0.75..=1.25).contains(&(tall / expected_height)) {
                return Err("top_cut_height");
            }
        }
        let mut size = Point {
            forward: depth * (cos - vertical * sin),
            left: -horizontal * depth,
        };
        if !ball && !clipped && !cut_top {
            let height_depth = self.fy * self.bucket_height_mm * cos / tall;
            if !(0.45..=1.8).contains(&(height_depth / depth)) {
                return Err("height_width_disagreement");
            }
            size = size.blend(
                Point {
                    forward: height_depth * (cos - vertical * sin),
                    left: -horizontal * height_depth,
                },
                0.12,
            );
        }
        let mut residual = 0.;
        let mut estimate = size;
        if !clipped {
            let mut ground = self.ground(pixel_x, pixel_y + tall * 0.5)
                .ok_or(if self.ground_h == [0.; 9] { "horizon" } else { "singular_homography" })?;
            if !ball {
                let radius = diameter * 0.5;
                let range = ground.distance(Point::default());
                ground = Point::polar(range + radius, Point::default().bearing(ground));
            }
            residual = ground.distance(size);
            if !residual.is_finite() || ground.forward <= 0. || residual > 55. + 0.28 * depth {
                return Err("ground_width_disagreement");
            }
            estimate = size.blend(ground, if ball { 0.54 } else { 0.70 });
        }
        let range = estimate.distance(Point::default());
        if !(45.0..=4200.).contains(&range) || estimate.forward <= 0. {
            return Err("out_of_range");
        }
        let extrinsics = Pose {
            position: Point {
                forward: self.forward_mm,
                left: self.left_mm,
            },
            heading: self.yaw_deg.to_radians(),
        };
        let error_mm =
            12. + range * 0.035 + residual * 0.27 + if clipped || cut_top { 55. } else { 0. };
        Ok(Measurement {
            local: extrinsics.project(estimate),
            error_mm,
            confidence: score * if clipped || cut_top { 0.75 } else { 1. },
        })
    }
}
