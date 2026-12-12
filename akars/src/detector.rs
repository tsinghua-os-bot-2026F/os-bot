#[derive(Clone, Copy, Debug, Default)]
pub struct Box2d {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Detection {
    pub bbox: Box2d,
    pub cls: i32,
    pub score: f32,
    pub batch_idx: i32,
}

pub fn cal_iou(a: Box2d, b: Box2d) -> f32 {
    let area1 = a.w * a.h;
    let area2 = b.w * b.h;
    let wi = (a.x + a.w / 2.0).min(b.x + b.w / 2.0) - (a.x - a.w / 2.0).max(b.x - b.w / 2.0);
    let hi = (a.y + a.h / 2.0).min(b.y + b.h / 2.0) - (a.y - a.h / 2.0).max(b.y - b.h / 2.0);
    let intersection = wi.max(0.0) * hi.max(0.0);
    let denom = area1 + area2 - intersection;
    if denom <= 0.0 {
        0.0
    } else {
        intersection / denom
    }
}

pub fn nms(detections: &mut Vec<Detection>, threshold: f32) {
    detections.sort_by(|a, b| b.score.total_cmp(&a.score));

    for i in 0..detections.len() {
        if detections[i].score == 0.0 {
            continue;
        }
        for j in (i + 1)..detections.len() {
            if detections[j].score != 0.0
                && detections[i].batch_idx == detections[j].batch_idx
                && detections[i].cls == detections[j].cls
                && cal_iou(detections[i].bbox, detections[j].bbox) > threshold
            {
                detections[j].score = 0.0;
            }
        }
    }

    detections.retain(|detection| detection.score != 0.0);
}

pub fn correct_yolo_boxes(
    detections: &mut [Detection],
    image_h: i32,
    image_w: i32,
    input_h: i32,
    input_w: i32,
) {
    if [image_w, image_h, input_w, input_h]
        .iter()
        .any(|dim| *dim <= 0)
    {
        return;
    }
    let (width, height, pad_left, pad_top) = crate::image_bridge::window(
        image_w as usize,
        image_h as usize,
        input_w as usize,
        input_h as usize,
    );
    let scale_x = width as f32 / image_w as f32;
    let scale_y = height as f32 / image_h as f32;

    for detection in detections {
        let cx = detection.bbox.x;
        let cy = detection.bbox.y;
        let w = detection.bbox.w;
        let h = detection.bbox.h;

        let mut x1 = cx - 0.5 * w;
        let mut y1 = cy - 0.5 * h;
        let mut x2 = cx + 0.5 * w;
        let mut y2 = cy + 0.5 * h;

        x1 = ((x1 - pad_left as f32) / scale_x).clamp(0.0, image_w as f32);
        y1 = ((y1 - pad_top as f32) / scale_y).clamp(0.0, image_h as f32);
        x2 = ((x2 - pad_left as f32) / scale_x).clamp(0.0, image_w as f32);
        y2 = ((y2 - pad_top as f32) / scale_y).clamp(0.0, image_h as f32);

        detection.bbox.x = (x1 + x2) / 2.0;
        detection.bbox.y = (y1 + y2) / 2.0;
        detection.bbox.w = x2 - x1;
        detection.bbox.h = y2 - y1;
    }
}

/// Borrowed raw TPU output tensor view supporting zero-allocation sparse decoding.
#[derive(Clone, Copy)]
pub enum RawData<'a> {
    Fp32(&'a [f32]),
    Bf16(&'a [u16]),
    Int8(&'a [i8], f32),
    Uint8(&'a [u8], f32, i32),
    Int16(&'a [i16], f32),
}

impl<'a> RawData<'a> {
    #[inline]
    pub fn len(&self) -> usize {
        match self {
            Self::Fp32(s) => s.len(),
            Self::Bf16(s) => s.len(),
            Self::Int8(s, _) => s.len(),
            Self::Uint8(s, _, _) => s.len(),
            Self::Int16(s, _) => s.len(),
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    #[inline]
    pub fn get_f32(&self, idx: usize) -> f32 {
        match *self {
            Self::Fp32(s) => s[idx],
            Self::Bf16(s) => f32::from_bits((s[idx] as u32) << 16),
            Self::Int8(s, q) => s[idx] as f32 * q,
            Self::Uint8(s, q, zp) => (s[idx] as i32 - zp) as f32 * q,
            Self::Int16(s, q) => s[idx] as f32 * q,
        }
    }
}

#[derive(Clone, Copy)]
pub struct RawTensor<'a> {
    pub data: RawData<'a>,
    pub shape: [i32; 4],
}

pub fn parse_yolov8_output(
    data: &[f32],
    shape: [i32; 4],
    classes_num: i32,
    confidence_threshold: f32,
) -> Vec<Detection> {
    let mut out = Vec::new();
    parse_yolov8_output_into(data, shape, classes_num, confidence_threshold, &mut out);
    out
}

pub fn parse_yolov8_output_into(
    data: &[f32],
    shape: [i32; 4],
    classes_num: i32,
    confidence_threshold: f32,
    detections: &mut Vec<Detection>,
) {
    detections.clear();
    if classes_num < 1 || shape[0] <= 0 || shape[2] <= 0 || shape[1].saturating_sub(4) < classes_num
    {
        return;
    }
    if (shape[0] as usize)
        .checked_mul(shape[1] as usize)
        .and_then(|n| n.checked_mul(shape[2] as usize))
        .is_none_or(|n| n > data.len())
    {
        return;
    }

    let batch = shape[0] as usize;
    let channels = shape[1] as usize;
    let num_boxes = shape[2] as usize;
    let classes_num = classes_num as usize;

    for b in 0..batch {
        let batch_base = b * channels * num_boxes;
        let cx_row = batch_base;
        let cy_row = batch_base + num_boxes;
        let w_row = batch_base + 2 * num_boxes;
        let h_row = batch_base + 3 * num_boxes;

        for class in 0..classes_num {
            let start = batch_base + (4 + class) * num_boxes;
            let scores = &data[start..start + num_boxes];
            for (index, &score) in scores.iter().enumerate() {
                if score > confidence_threshold {
                    detections.push(Detection {
                        bbox: Box2d {
                            x: data[cx_row + index],
                            y: data[cy_row + index],
                            w: data[w_row + index],
                            h: data[h_row + index],
                        },
                        cls: class as i32,
                        score,
                        batch_idx: b as i32,
                    });
                }
            }
        }
    }
}

/// Zero-allocation sparse decoder for a single post-DFL YOLOv8 output tensor of ANY numeric type.
pub fn parse_yolov8_single_raw_into(
    tensor: RawTensor<'_>,
    classes_num: i32,
    confidence_threshold: f32,
    detections: &mut Vec<Detection>,
) {
    if let RawData::Fp32(slice) = tensor.data {
        parse_yolov8_output_into(
            slice,
            tensor.shape,
            classes_num,
            confidence_threshold,
            detections,
        );
        return;
    }
    detections.clear();
    let shape = tensor.shape;
    if classes_num < 1 || shape[0] <= 0 || shape[2] <= 0 || shape[1].saturating_sub(4) < classes_num
    {
        return;
    }
    let Some(total) = (shape[0] as usize)
        .checked_mul(shape[1] as usize)
        .and_then(|n| n.checked_mul(shape[2] as usize))
    else {
        return;
    };
    if total > tensor.data.len() {
        return;
    }

    let batch = shape[0] as usize;
    let channels = shape[1] as usize;
    let num_boxes = shape[2] as usize;
    let classes_num = classes_num as usize;

    for b in 0..batch {
        let base = b * channels * num_boxes;
        for class in 0..classes_num {
            let score_base = base + (4 + class) * num_boxes;
            scan_raw_threshold(
                tensor.data,
                score_base,
                num_boxes,
                confidence_threshold,
                |j, score| {
                    detections.push(Detection {
                        bbox: Box2d {
                            x: tensor.data.get_f32(base + j),
                            y: tensor.data.get_f32(base + num_boxes + j),
                            w: tensor.data.get_f32(base + 2 * num_boxes + j),
                            h: tensor.data.get_f32(base + 3 * num_boxes + j),
                        },
                        cls: class as i32,
                        score,
                        batch_idx: b as i32,
                    });
                },
            );
        }
    }
}

/// Zero-allocation sparse decoder for raw-head YOLOv8 graphs (e.g. `tennis-raw.onnx` -> 6 outputs:
/// 3 FPN levels × `(reg [1, 64, gh, gw], cls [1, classes_num, gh, gw])`).
///
/// Scans ONLY the raw `cls` logits in quantized/native format and computes the 16-bin DFL
/// softmax ONLY for the few anchors passing `logit > logit(conf_threshold)`.
pub fn parse_yolov8_raw_heads_into(
    tensors: &[RawTensor<'_>],
    input_w: i32,
    input_h: i32,
    classes_num: i32,
    confidence_threshold: f32,
    detections: &mut Vec<Detection>,
) {
    detections.clear();
    if classes_num < 1 || input_w <= 0 || input_h <= 0 || tensors.len() < 2 {
        return;
    }
    let conf = confidence_threshold.clamp(1e-6, 1.0 - 1e-6);
    let logit_thresh = (conf / (1.0 - conf)).ln();

    for (ci, cls_t) in tensors.iter().enumerate() {
        let [cb, cc, gh, gw] = cls_t.shape;
        if cb != 1 || cc != classes_num || gh <= 0 || gw <= 0 {
            continue;
        }
        // Find matching regression head with identical spatial grid (gh, gw) and 64 DFL channels (4 * 16).
        let Some(reg_t) = tensors.iter().enumerate().find_map(|(ri, t)| {
            (ri != ci
                && t.shape[0] == 1
                && t.shape[1] == 64
                && t.shape[2] == gh
                && t.shape[3] == gw)
                .then_some(*t)
        }) else {
            continue;
        };
        let rows = gh as usize;
        let cols = gw as usize;
        let grid = rows * cols;
        if cls_t.data.len() < (classes_num as usize) * grid || reg_t.data.len() < 64 * grid {
            continue;
        }
        let stride_x = input_w as f32 / cols as f32;
        let stride_y = input_h as f32 / rows as f32;

        for class in 0..classes_num {
            scan_raw_threshold(
                cls_t.data,
                class as usize * grid,
                grid,
                logit_thresh,
                |idx, logit| {
                    let score = 1.0 / (1.0 + (-logit.clamp(-80.0, 80.0)).exp());
                    if score <= confidence_threshold {
                        return;
                    }
                    let bbox = decode_dfl_box(reg_t.data, idx, grid, cols, stride_x, stride_y);
                    detections.push(Detection {
                        bbox,
                        cls: class,
                        score,
                        batch_idx: 0,
                    });
                },
            );
        }
    }
}

#[inline]
fn decode_dfl_box(
    reg: RawData<'_>,
    idx: usize,
    grid: usize,
    cols: usize,
    stride_x: f32,
    stride_y: f32,
) -> Box2d {
    let mut dist = [0.0f32; 4];
    for (side, distance) in dist.iter_mut().enumerate() {
        let mut bins = [0.0f32; 16];
        let mut max_v = f32::NEG_INFINITY;
        for (b, bin) in bins.iter_mut().enumerate() {
            let v = reg.get_f32((side * 16 + b) * grid + idx);
            *bin = v;
            if v > max_v {
                max_v = v;
            }
        }
        let mut sum_w = 0.0f32;
        let mut acc = 0.0f32;
        for (b, &v) in bins.iter().enumerate() {
            let w = (v - max_v).exp();
            sum_w += w;
            acc += w * (b as f32);
        }
        *distance = if sum_w > 0.0 { acc / sum_w } else { 0.0 };
    }
    let col = (idx % cols) as f32;
    let row = (idx / cols) as f32;
    let (left, top, right, bottom) = (dist[0], dist[1], dist[2], dist[3]);
    Box2d {
        x: (col + 0.5 + 0.5 * (right - left)) * stride_x,
        y: (row + 0.5 + 0.5 * (bottom - top)) * stride_y,
        w: (left + right) * stride_x,
        h: (top + bottom) * stride_y,
    }
}

#[inline]
fn scan_raw_threshold(
    data: RawData<'_>,
    offset: usize,
    len: usize,
    thresh: f32,
    mut on_hit: impl FnMut(usize, f32),
) {
    match data {
        RawData::Fp32(slice) => {
            for (i, &v) in slice[offset..offset + len].iter().enumerate() {
                if v > thresh {
                    on_hit(i, v);
                }
            }
        }
        RawData::Bf16(slice) => {
            for (i, &bits) in slice[offset..offset + len].iter().enumerate() {
                let v = f32::from_bits((bits as u32) << 16);
                if v > thresh {
                    on_hit(i, v);
                }
            }
        }
        RawData::Int8(slice, qscale) => {
            if qscale > 0.0 {
                let q_min = (thresh / qscale).floor();
                if q_min >= i8::MAX as f32 {
                    return;
                }
                let qi_thresh = if q_min < i8::MIN as f32 {
                    i8::MIN as i32 - 1
                } else {
                    q_min as i32
                };
                let (blocks, tail) = slice[offset..offset + len].as_chunks::<16>();
                let mut emit = |index, sample: i8| {
                    let value = sample as f32 * qscale;
                    if value > thresh {
                        on_hit(index, value);
                    }
                };
                for (block_index, block) in blocks.iter().enumerate() {
                    if i32::from(*block.iter().max().unwrap()) <= qi_thresh {
                        continue;
                    }
                    for (lane, &sample) in block.iter().enumerate() {
                        if i32::from(sample) > qi_thresh {
                            emit(block_index * 16 + lane, sample);
                        }
                    }
                }
                for (lane, &sample) in tail.iter().enumerate() {
                    if i32::from(sample) > qi_thresh {
                        emit(blocks.len() * 16 + lane, sample);
                    }
                }
            } else {
                for (i, &q) in slice[offset..offset + len].iter().enumerate() {
                    let v = q as f32 * qscale;
                    if v > thresh {
                        on_hit(i, v);
                    }
                }
            }
        }
        RawData::Uint8(slice, qscale, zp) => {
            if qscale > 0.0 {
                let q_min = (thresh / qscale + zp as f32).floor();
                if q_min >= u8::MAX as f32 {
                    return;
                }
                let qi_thresh = if q_min < 0.0 { -1 } else { q_min as i32 };
                for (i, &q) in slice[offset..offset + len].iter().enumerate() {
                    if q as i32 > qi_thresh {
                        let v = (q as i32 - zp) as f32 * qscale;
                        if v > thresh {
                            on_hit(i, v);
                        }
                    }
                }
            } else {
                for (i, &q) in slice[offset..offset + len].iter().enumerate() {
                    let v = (q as i32 - zp) as f32 * qscale;
                    if v > thresh {
                        on_hit(i, v);
                    }
                }
            }
        }
        RawData::Int16(slice, qscale) => {
            if qscale > 0.0 {
                let q_min = (thresh / qscale).floor();
                if q_min >= i16::MAX as f32 {
                    return;
                }
                let qi_thresh = if q_min < i16::MIN as f32 {
                    i16::MIN as i32 - 1
                } else {
                    q_min as i32
                };
                for (i, &q) in slice[offset..offset + len].iter().enumerate() {
                    if q as i32 > qi_thresh {
                        let v = q as f32 * qscale;
                        if v > thresh {
                            on_hit(i, v);
                        }
                    }
                }
            } else {
                for (i, &q) in slice[offset..offset + len].iter().enumerate() {
                    let v = q as f32 * qscale;
                    if v > thresh {
                        on_hit(i, v);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn single_output_preserves_both_classes_in_float_and_int8() {
        use super::{parse_yolov8_single_raw_into, RawData, RawTensor};
        for data in [
            RawData::Int8(&[10, 10, 4, 4, 8, 9], 0.1),
            RawData::Fp32(&[10., 10., 4., 4., 0.8, 0.9]),
        ] {
            let mut dets = Vec::new();
            parse_yolov8_single_raw_into(
                RawTensor {
                    shape: [1, 6, 1, 1],
                    data,
                },
                2,
                0.5,
                &mut dets,
            );
            assert_eq!(dets.len(), 2);
            assert_eq!((dets[0].cls, dets[1].cls), (0, 1));
        }
    }

    #[test]
    fn raw_six_head_p345_dual_class_int8_decodes_both_classes_on_same_anchor() {
        use super::{parse_yolov8_raw_heads_into, RawData, RawTensor};
        let mut arrays = Vec::new();
        let mut shapes = Vec::new();
        for stride in [8, 16, 32] {
            let (width, height) = (384 / stride, 224 / stride);
            let size = width * height;
            let mut cls = vec![-80i8; size * 2];
            cls[1] = 40;
            cls[size + 1] = 50;
            arrays.push(vec![0i8; 64 * size]);
            shapes.push([1, 64, height as i32, width as i32]);
            arrays.push(cls);
            shapes.push([1, 2, height as i32, width as i32]);
        }
        let floats: Vec<Vec<_>> = arrays
            .iter()
            .map(|v| v.iter().map(|&x| x as f32 * 0.1).collect())
            .collect();
        let quant: Vec<_> = arrays
            .iter()
            .zip(&shapes)
            .map(|(v, &shape)| RawTensor {
                shape,
                data: RawData::Int8(v, 0.1),
            })
            .collect();
        let fp: Vec<_> = floats
            .iter()
            .zip(&shapes)
            .map(|(v, &shape)| RawTensor {
                shape,
                data: RawData::Fp32(v),
            })
            .collect();
        let mut actual = Vec::new();
        let mut reference = Vec::new();
        parse_yolov8_raw_heads_into(&quant, 384, 224, 2, 0.5, &mut actual);
        parse_yolov8_raw_heads_into(&fp, 384, 224, 2, 0.5, &mut reference);
        assert_eq!(actual.len(), 6);
        for (idx, (a, b)) in actual.iter().zip(reference).enumerate() {
            let stride = (8 << (idx / 2)) as f32;
            assert_eq!(a.cls, (idx % 2) as i32);
            assert_eq!(
                (a.bbox.x, a.bbox.y, a.bbox.w, a.bbox.h, a.score),
                (b.bbox.x, b.bbox.y, b.bbox.w, b.bbox.h, b.score)
            );
            assert!(
                (a.bbox.x - 1.5 * stride).abs() < 0.01 && (a.bbox.w - 15. * stride).abs() < 0.01
            );
        }
    }
    #[test]
    fn nms_suppresses_within_class_but_keeps_overlapping_ball_and_bucket() {
        let ball = Detection {
            bbox: Box2d {
                x: 50.,
                y: 50.,
                w: 20.,
                h: 20.,
            },
            score: 0.9,
            ..Default::default()
        };
        let mut all = vec![
            ball,
            Detection { score: 0.7, ..ball },
            Detection { cls: 1, ..ball },
        ];
        nms(&mut all, 0.5);
        assert_eq!(all.len(), 2);
        assert_ne!(all[0].cls, all[1].cls);
    }

    use super::{cal_iou, correct_yolo_boxes, nms, parse_yolov8_output, Box2d, Detection};

    #[test]
    fn sparse_path_matches_multi_class_reference() {
        let mut raw = vec![0.0; 5 * 6300];
        for (index, sample) in raw.iter_mut().enumerate() {
            *sample = (index % 127) as f32 / 127.0;
        }
        let sparse = parse_yolov8_output(&raw, [1, 5, 6300, 1], 1, 0.95);
        raw.extend([0.0; 6300]);
        let reference = parse_yolov8_output(&raw, [1, 6, 6300, 1], 2, 0.95);
        assert_eq!(sparse.len(), reference.len());
        for (left, right) in sparse.iter().zip(reference) {
            assert_eq!(
                (
                    left.score,
                    left.bbox.x,
                    left.bbox.y,
                    left.bbox.w,
                    left.bbox.h
                ),
                (
                    right.score,
                    right.bbox.x,
                    right.bbox.y,
                    right.bbox.w,
                    right.bbox.h
                )
            );
        }
    }

    #[test]
    fn iou_identical_boxes_is_one() {
        let b = Box2d {
            x: 10.0,
            y: 10.0,
            w: 4.0,
            h: 4.0,
        };
        assert!((cal_iou(b, b) - 1.0).abs() < 0.0001);
    }

    #[test]
    fn nms_removes_lower_duplicate() {
        let mut detections = vec![
            Detection {
                bbox: Box2d {
                    x: 10.0,
                    y: 10.0,
                    w: 4.0,
                    h: 4.0,
                },
                cls: 0,
                score: 0.9,
                batch_idx: 0,
            },
            Detection {
                bbox: Box2d {
                    x: 10.2,
                    y: 10.2,
                    w: 4.0,
                    h: 4.0,
                },
                cls: 0,
                score: 0.8,
                batch_idx: 0,
            },
        ];
        nms(&mut detections, 0.5);
        assert_eq!(detections.len(), 1);
        assert_eq!(detections[0].score, 0.9);
    }

    #[test]
    fn parses_yolov8_channel_first_output() {
        let data = [
            10.0, 20.0, // cx
            11.0, 21.0, // cy
            4.0, 5.0, // w
            6.0, 7.0, // h
            0.4, 0.9, // class 0
        ];
        let detections = parse_yolov8_output(&data, [1, 5, 2, 1], 1, 0.5);
        assert_eq!(detections.len(), 1);
        assert_eq!(detections[0].bbox.x, 20.0);
        assert_eq!(detections[0].score, 0.9);
    }

    #[test]
    fn corrects_letterbox_coordinates() {
        let mut detections = vec![Detection {
            bbox: Box2d {
                x: 320.0,
                y: 320.0,
                w: 100.0,
                h: 100.0,
            },
            cls: 0,
            score: 1.0,
            batch_idx: 0,
        }];
        correct_yolo_boxes(&mut detections, 480, 640, 640, 640);
        assert!((detections[0].bbox.x - 320.0).abs() < 0.01);
        assert!((detections[0].bbox.y - 240.0).abs() < 0.01);
    }

    #[test]
    fn quantized_single_tensor_matches_fp32_reference() {
        use super::{parse_yolov8_single_raw_into, RawData, RawTensor};
        let qscale = 0.01f32;
        let q_data: Vec<i8> = vec![
            10, 20, 30, // cx
            11, 21, 31, // cy
            4, 5, 6, // w
            6, 7, 8, // h
            20, 85, 95, // cls0: 0.20, 0.85, 0.95
        ];
        let fp32: Vec<f32> = q_data.iter().map(|&q| q as f32 * qscale).collect();
        let bf16: Vec<u16> = fp32.iter().map(|&v| (v.to_bits() >> 16) as u16).collect();
        let mut out_fp32 = Vec::new();
        let mut out_int8 = Vec::new();
        let mut out_bf16 = Vec::new();
        parse_yolov8_single_raw_into(
            RawTensor {
                data: RawData::Fp32(&fp32),
                shape: [1, 5, 3, 1],
            },
            1,
            0.5,
            &mut out_fp32,
        );
        parse_yolov8_single_raw_into(
            RawTensor {
                data: RawData::Int8(&q_data, qscale),
                shape: [1, 5, 3, 1],
            },
            1,
            0.5,
            &mut out_int8,
        );
        parse_yolov8_single_raw_into(
            RawTensor {
                data: RawData::Bf16(&bf16),
                shape: [1, 5, 3, 1],
            },
            1,
            0.5,
            &mut out_bf16,
        );
        assert_eq!(out_fp32.len(), 2);
        assert_eq!(out_int8.len(), 2);
        assert_eq!(out_bf16.len(), 2);
        for (a, b) in out_fp32.iter().zip(&out_int8) {
            assert!((a.score - b.score).abs() < 1e-6);
            assert!((a.bbox.x - b.bbox.x).abs() < 1e-6);
            assert!((a.bbox.w - b.bbox.w).abs() < 1e-6);
        }
        for (a, b) in out_fp32.iter().zip(&out_bf16) {
            assert!((a.score - b.score).abs() < 0.01);
            assert!((a.bbox.x - b.bbox.x).abs() < 0.01);
        }
    }

    #[test]
    fn raw_six_head_dfl_decodes_exact_box_and_score() {
        use super::{parse_yolov8_raw_heads_into, RawData, RawTensor};
        // Stride-16 head on 512x288 => grid 32x18 (576 cells).
        let (gw, gh) = (32usize, 18usize);
        let spatial = gw * gh;
        let mut cls = vec![-10.0f32; spatial];
        let mut reg = vec![-20.0f32; 64 * spatial];
        // Place one strong hit at cell (gx=10, gy=5), logit = 2.0 => sigmoid ~= 0.8808.
        let gx = 10usize;
        let gy = 5usize;
        let cell = gy * gw + gx;
        cls[cell] = 2.0;
        // Put sharp peaks in DFL bins: left=2, top=3, right=4, bottom=1 (in stride units).
        reg[2 * spatial + cell] = 20.0;
        reg[(16 + 3) * spatial + cell] = 20.0;
        reg[(2 * 16 + 4) * spatial + cell] = 20.0;
        reg[(3 * 16 + 1) * spatial + cell] = 20.0;

        // Also test INT8 quantized cls head on a second scale (stride 32 => 16x9).
        let (gw2, gh2) = (16usize, 9usize);
        let sp2 = gw2 * gh2;
        let mut cls2_q = vec![-100i8; sp2];
        let mut reg2_q = vec![-100i8; 64 * sp2];
        let cell2 = 4 * gw2 + 8;
        cls2_q[cell2] = 60; // 60 * 0.05 = 3.0 -> sigmoid ~= 0.9526
        reg2_q[sp2 + cell2] = 100;
        reg2_q[(16 + 1) * sp2 + cell2] = 100;
        reg2_q[(2 * 16 + 1) * sp2 + cell2] = 100;
        reg2_q[(3 * 16 + 1) * sp2 + cell2] = 100;

        let heads = [
            RawTensor {
                data: RawData::Fp32(&reg),
                shape: [1, 64, gh as i32, gw as i32],
            },
            RawTensor {
                data: RawData::Fp32(&cls),
                shape: [1, 1, gh as i32, gw as i32],
            },
            RawTensor {
                data: RawData::Int8(&reg2_q, 0.2),
                shape: [1, 64, gh2 as i32, gw2 as i32],
            },
            RawTensor {
                data: RawData::Int8(&cls2_q, 0.05),
                shape: [1, 1, gh2 as i32, gw2 as i32],
            },
        ];
        let mut out = Vec::new();
        parse_yolov8_raw_heads_into(&heads, 512, 288, 1, 0.5, &mut out);
        assert_eq!(out.len(), 2);

        let d16 = out
            .iter()
            .find(|d| (d.score - 0.8808).abs() < 0.01)
            .unwrap();
        // x1 = (10.5 - 2) * 16 = 136, x2 = (10.5 + 4) * 16 = 232 => cx = 184, w = 96
        // y1 = (5.5 - 3) * 16 = 40,  y2 = (5.5 + 1) * 16 = 104 => cy = 72,  h = 64
        assert!((d16.bbox.x - 184.0).abs() < 0.05, "cx={}", d16.bbox.x);
        assert!((d16.bbox.y - 72.0).abs() < 0.05, "cy={}", d16.bbox.y);
        assert!((d16.bbox.w - 96.0).abs() < 0.05, "w={}", d16.bbox.w);
        assert!((d16.bbox.h - 64.0).abs() < 0.05, "h={}", d16.bbox.h);

        let d32 = out
            .iter()
            .find(|d| (d.score - 0.9526).abs() < 0.01)
            .unwrap();
        // cx = 8.5 * 32 = 272, cy = 4.5 * 32 = 144, w = 2 * 32 = 64, h = 64
        assert!((d32.bbox.x - 272.0).abs() < 0.05, "cx={}", d32.bbox.x);
        assert!((d32.bbox.y - 144.0).abs() < 0.05, "cy={}", d32.bbox.y);
        assert!((d32.bbox.w - 64.0).abs() < 0.05, "w={}", d32.bbox.w);
        assert!((d32.bbox.h - 64.0).abs() < 0.05, "h={}", d32.bbox.h);
    }
}
