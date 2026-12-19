use crate::camera::CameraFrame;
use crate::detector::Detection;
use std::error::Error;
use std::fmt;
use std::path::Path;

#[cfg(any(test, target_arch = "riscv64"))]
fn check_forward_wait(status: i32) -> Result<(), TpuError> {
    // The bundled CVI runtime returns Program::forward's bool here, not CVI_RC_SUCCESS.
    match status {
        1 => Ok(()),
        _ => Err(TpuError::new(format!(
            "CVI_NN_ForwardWait failed: {status} (expected 1)"
        ))),
    }
}

#[cfg(any(test, target_arch = "riscv64"))]
fn infer_classes(shapes: &[[i32; 4]]) -> Option<i32> {
    if shapes.len() == 1 {
        let [_, channels, _, _] = shapes[0];
        return (channels > 4).then_some(channels - 4);
    }
    if shapes.len() < 2 {
        return None;
    }
    let mut classes = shapes.iter().enumerate().filter_map(|(ci, &[b, c, gh, gw])| {
        if b != 1 || c <= 0 || c == 64 || gh <= 0 || gw <= 0 {
            return None;
        }
        let has_reg = shapes.iter().enumerate().any(|(ri, &[rb, rc, rgh, rgw])| {
            ri != ci && rb == 1 && rc == 64 && rgh == gh && rgw == gw
        });
        has_reg.then_some(c)
    });
    let first = classes.next()?;
    classes.all(|count| count == first).then_some(first)
}

#[derive(Clone, Copy, Debug)]
pub struct InferenceConfig {
    pub classes_num: i32,
    pub confidence_threshold: f32,
    pub iou_threshold: f32,
}

impl Default for InferenceConfig {
    fn default() -> Self {
        Self {
            classes_num: 1,
            confidence_threshold: 0.5,
            iou_threshold: 0.5,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct InferTiming {
    /// JPEG decode microseconds.
    pub decode_us: i64,
    /// Resize, letterbox clear, and planar pack microseconds.
    pub resize_us: i64,
    /// total preprocess microseconds.
    pub preprocess_us: i64,
    /// CVI_NN_Forward microseconds.
    pub forward_us: i64,
    /// detection parse + dequant + NMS + box correction microseconds.
    pub postprocess_us: i64,
}

#[derive(Debug)]
pub struct TpuError(String);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ModelInputFormat {
    RgbPlanar,
    Yuv420Planar,
    YuvNv12,
    YuvNv21,
}

impl ModelInputFormat {
    pub fn buffer_len(self, width: i32, height: i32) -> Result<usize, TpuError> {
        if width <= 0 || height <= 0 {
            return Err(TpuError::new("input tensor dimensions must be positive"));
        }
        let pixels = (width as usize)
            .checked_mul(height as usize)
            .ok_or_else(|| TpuError::new("input tensor dimensions overflow"))?;
        match self {
            Self::RgbPlanar => pixels
                .checked_mul(3)
                .ok_or_else(|| TpuError::new("RGB input tensor dimensions overflow")),
            Self::Yuv420Planar | Self::YuvNv12 | Self::YuvNv21 => pixels
                .checked_mul(3)
                .and_then(|value| value.checked_div(2))
                .ok_or_else(|| TpuError::new("YUV420 input tensor dimensions overflow")),
        }
    }
}

impl TpuError {
    fn new(message: impl Into<String>) -> Self {
        Self(message.into())
    }
}

impl fmt::Display for TpuError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl Error for TpuError {}

#[cfg(target_arch = "riscv64")]
mod imp {
    use super::{CameraFrame, Detection, InferTiming, InferenceConfig, ModelInputFormat, TpuError};
    use crate::detector::{
        correct_yolo_boxes, nms, parse_yolov8_raw_heads_into, parse_yolov8_single_raw_into,
        RawData, RawTensor,
    };
    use crate::image_bridge;
    use std::ffi::{c_char, c_int, c_void, CString};
    use std::os::unix::ffi::OsStrExt;
    use std::path::Path;
    use std::ptr;
    use std::slice;
    use std::time::Instant;

    const CVI_FMT_FP32: i32 = 0;
    const CVI_FMT_BF16: i32 = 3;
    const CVI_FMT_INT16: i32 = 4;
    const CVI_FMT_INT8: i32 = 6;
    const CVI_FMT_UINT8: i32 = 7;
    const CVI_RC_SUCCESS: i32 = 0;
    const CVI_DIM_MAX: usize = 6;
    const CVI_NN_PIXEL_RGB_PLANAR: i32 = 2;
    const CVI_NN_PIXEL_YUV_NV12: i32 = 11;
    const CVI_NN_PIXEL_YUV_NV21: i32 = 12;
    const CVI_NN_PIXEL_YUV_420_PLANAR: i32 = 13;

    #[repr(C)]
    #[derive(Clone, Copy, Debug)]
    struct CviShape {
        dim: [i32; CVI_DIM_MAX],
        dim_size: usize,
    }

    #[repr(C)]
    #[derive(Debug)]
    struct CviTensor {
        name: *mut c_char,
        shape: CviShape,
        fmt: i32,
        count: usize,
        mem_size: usize,
        sys_mem: *mut u8,
        paddr: u64,
        mem_type: i32,
        qscale: f32,
        zero_point: c_int,
        pixel_format: i32,
        aligned: bool,
        mean: [f32; 3],
        scale: [f32; 3],
        owner: *mut c_void,
        reserved: [c_char; 32],
    }

    type CviModelHandle = *mut c_void;

    unsafe extern "C" {
        fn CVI_NN_RegisterModel(model_file: *const c_char, model: *mut CviModelHandle) -> i32;
        fn CVI_NN_GetInputOutputTensors(
            model: CviModelHandle,
            inputs: *mut *mut CviTensor,
            input_num: *mut i32,
            outputs: *mut *mut CviTensor,
            output_num: *mut i32,
        ) -> i32;
        fn CVI_NN_GetTensorByName(
            name: *const c_char,
            tensors: *mut CviTensor,
            num: i32,
        ) -> *mut CviTensor;
        fn CVI_NN_TensorPtr(tensor: *mut CviTensor) -> *mut c_void;
        fn CVI_NN_TensorShape(tensor: *mut CviTensor) -> CviShape;
        fn CVI_NN_Forward(
            model: CviModelHandle,
            inputs: *mut CviTensor,
            input_num: i32,
            outputs: *mut CviTensor,
            output_num: i32,
        ) -> i32;
        fn CVI_NN_ForwardAsync(
            model: CviModelHandle,
            inputs: *mut CviTensor,
            input_num: i32,
            outputs: *mut CviTensor,
            output_num: i32,
            task_no: *mut *mut c_void,
        ) -> i32;
        fn CVI_NN_ForwardWait(model: CviModelHandle, task_no: *mut c_void) -> i32;
        fn CVI_NN_CleanupModel(model: CviModelHandle) -> i32;
    }

    pub struct AsyncForward {
        model: CviModelHandle,
        task: *mut c_void,
        started: Instant,
        preprocess_us: i64,
        image_w: i32,
        image_h: i32,
    }

    impl Drop for AsyncForward {
        fn drop(&mut self) {
            if !self.task.is_null() {
                unsafe {
                    let _ = CVI_NN_ForwardWait(self.model, self.task);
                }
                self.task = ptr::null_mut();
            }
        }
    }

    pub struct YoloModel {
        model: CviModelHandle,
        inputs: *mut CviTensor,
        input_num: i32,
        outputs: *mut CviTensor,
        output_num: i32,
        input: *mut CviTensor,
        input_h: i32,
        input_w: i32,
        input_format: ModelInputFormat,
        input_aligned: bool,
        model_classes: Option<i32>,
        output_shapes: Vec<CviShape>,
        preprocessor: image_bridge::ImagePreprocessor,
    }

    // The model handle is owned by a single TPU worker thread. We do not share
    // it across threads; we only move ownership into the worker.
    unsafe impl Send for YoloModel {}

    impl YoloModel {
        pub fn open(path: &Path) -> Result<Self, TpuError> {
            let c_path = CString::new(path.as_os_str().as_bytes())
                .map_err(|_| TpuError::new("model path contains NUL byte"))?;
            let mut model: CviModelHandle = ptr::null_mut();
            let rc = unsafe { CVI_NN_RegisterModel(c_path.as_ptr(), &mut model) };
            if rc != CVI_RC_SUCCESS {
                return Err(TpuError::new(format!("CVI_NN_RegisterModel failed: {rc}")));
            }

            let mut inputs = ptr::null_mut();
            let mut outputs = ptr::null_mut();
            let mut input_num = 0;
            let mut output_num = 0;
            let rc = unsafe {
                CVI_NN_GetInputOutputTensors(
                    model,
                    &mut inputs,
                    &mut input_num,
                    &mut outputs,
                    &mut output_num,
                )
            };
            if rc != CVI_RC_SUCCESS {
                unsafe {
                    CVI_NN_CleanupModel(model);
                }
                return Err(TpuError::new(format!(
                    "CVI_NN_GetInputOutputTensors failed: {rc}"
                )));
            }

            let input = unsafe { CVI_NN_GetTensorByName(ptr::null(), inputs, input_num) };
            if input.is_null() {
                unsafe {
                    CVI_NN_CleanupModel(model);
                }
                return Err(TpuError::new("default input tensor not found"));
            }

            let input_shape = unsafe { CVI_NN_TensorShape(input) };
            let input_h = input_shape.dim[2];
            let input_w = input_shape.dim[3];
            let input_tensor = unsafe { &*input };
            let input_format = match input_tensor.pixel_format {
                CVI_NN_PIXEL_YUV_420_PLANAR => ModelInputFormat::Yuv420Planar,
                CVI_NN_PIXEL_YUV_NV12 => ModelInputFormat::YuvNv12,
                CVI_NN_PIXEL_YUV_NV21 => ModelInputFormat::YuvNv21,
                CVI_NN_PIXEL_RGB_PLANAR => ModelInputFormat::RgbPlanar,
                _ => ModelInputFormat::RgbPlanar,
            };
            let packed_len = input_format.buffer_len(input_w, input_h).unwrap_or(0);
            let aligned_len =
                if input_format == ModelInputFormat::Yuv420Planar && input_w > 0 && input_h > 0 {
                    image_bridge::Yuv420Layout::cv181x_aligned(input_w as usize, input_h as usize)
                        .total_bytes
                } else {
                    packed_len
                };
            let input_aligned = input_tensor.aligned
                || (input_format == ModelInputFormat::Yuv420Planar
                    && aligned_len > packed_len
                    && input_tensor.mem_size == aligned_len);
            if output_num <= 0 || outputs.is_null() {
                unsafe {
                    CVI_NN_CleanupModel(model);
                }
                return Err(TpuError::new("model has no output tensors"));
            }
            let outputs_slice = unsafe { slice::from_raw_parts_mut(outputs, output_num as usize) };
            let mut output_shapes = Vec::with_capacity(output_num as usize);
            for tensor in outputs_slice.iter_mut() {
                let shape = unsafe { CVI_NN_TensorShape(tensor as *mut CviTensor) };
                if let Err(err) = validate_output_layout(tensor, shape) {
                    unsafe {
                        CVI_NN_CleanupModel(model);
                    }
                    return Err(err);
                }
                output_shapes.push(shape);
            }

            let raw_shapes: Vec<[i32; 4]> = output_shapes
                .iter()
                .map(|shape| [shape.dim[0], shape.dim[1], shape.dim[2], shape.dim[3]])
                .collect();
            let model_classes = super::infer_classes(&raw_shapes);

            Ok(Self {
                model,
                inputs,
                input_num,
                outputs,
                output_num,
                input,
                input_h,
                input_w,
                input_format,
                input_aligned,
                model_classes,
                output_shapes,
                preprocessor: image_bridge::ImagePreprocessor::new(),
            })
        }

        pub fn model_classes(&self) -> Option<i32> {
            self.model_classes
        }

        pub fn summary(&self) -> String {
            let out_count = self.output_num.max(0) as usize;
            let outputs_slice = unsafe { slice::from_raw_parts(self.outputs, out_count) };
            let mut s = format!(
                "in={}x{} fmt={:?} aligned={} outputs={} classes={:?}",
                self.input_w,
                self.input_h,
                self.input_format,
                self.input_aligned,
                out_count,
                self.model_classes
            );
            for (i, (t, sh)) in outputs_slice.iter().zip(&self.output_shapes).enumerate() {
                s.push_str(&format!(
                    " out[{i}]=[{},{},{},{}]:fmt={}:q={:.4}",
                    sh.dim[0], sh.dim[1], sh.dim[2], sh.dim[3], t.fmt, t.qscale
                ));
            }
            s
        }

        pub fn infer(
            &mut self,
            frame: &CameraFrame,
            config: InferenceConfig,
        ) -> Result<Vec<Detection>, TpuError> {
            self.infer_timed(frame, config, None)
        }

        pub fn input_dimensions(&self) -> (i32, i32) {
            (self.input_w, self.input_h)
        }

        pub fn input_format(&self) -> ModelInputFormat {
            self.input_format
        }

        /// Run one zero-filled forward pass to pay cold TPU runtime startup cost
        /// while the camera is still opening.
        pub fn warmup(&mut self) -> Result<i64, TpuError> {
            let (input_ptr, input_len) = self.input_buffer()?;
            let input = unsafe { slice::from_raw_parts_mut(input_ptr, input_len) };
            input.fill(0);
            let (_, forward_us, _) =
                self.forward_and_detections(InferenceConfig::default(), self.input_w, self.input_h)?;
            Ok(forward_us)
        }

        pub fn infer_timed(
            &mut self,
            frame: &CameraFrame,
            config: InferenceConfig,
            timing: Option<&mut InferTiming>,
        ) -> Result<Vec<Detection>, TpuError> {
            let mut out = Vec::with_capacity(32);
            self.infer_timed_into(frame, config, timing, &mut out)?;
            Ok(out)
        }

        /// Zero-allocation inference writing detections into caller-owned `out`.
        pub fn infer_timed_into(
            &mut self,
            frame: &CameraFrame<impl AsRef<[u8]>>,
            config: InferenceConfig,
            mut timing: Option<&mut InferTiming>,
            out: &mut Vec<Detection>,
        ) -> Result<(), TpuError> {
            let (input_ptr, input_len) = self.input_buffer()?;
            let input = unsafe { slice::from_raw_parts_mut(input_ptr, input_len) };

            let pre_start = Instant::now();
            self.preprocessor
                .prepare_i422_cached_aligned(
                    frame.pixels.as_ref(),
                    input,
                    (frame.width as i32, frame.height as i32),
                    (self.input_w, self.input_h),
                    self.input_format,
                    self.input_aligned,
                )
                .map_err(|err| TpuError::new(format!("YUV preprocess failed: {err}")))?;
            let preprocess_us = pre_start.elapsed().as_micros() as i64;

            let (forward_us, postprocess_us) = self.forward_and_detections_into(
                config,
                frame.width as i32,
                frame.height as i32,
                out,
            )?;

            if let Some(t) = timing.as_deref_mut() {
                *t = InferTiming {
                    decode_us: 0,
                    resize_us: preprocess_us,
                    preprocess_us,
                    forward_us,
                    postprocess_us,
                };
            }
            Ok(())
        }

        /// Preprocess `frame` into the input tensor and launch `CVI_NN_ForwardAsync` so the CPU
        /// can overlap auxiliary work (e.g. odometry poll / bucket hint / next capture) with TPU DMA.
        pub fn start_forward_async(
            &mut self,
            frame: &CameraFrame<impl AsRef<[u8]>>,
        ) -> Result<AsyncForward, TpuError> {
            let (input_ptr, input_len) = self.input_buffer()?;
            let input = unsafe { slice::from_raw_parts_mut(input_ptr, input_len) };

            let pre_start = Instant::now();
            self.preprocessor
                .prepare_i422_cached_aligned(
                    frame.pixels.as_ref(),
                    input,
                    (frame.width as i32, frame.height as i32),
                    (self.input_w, self.input_h),
                    self.input_format,
                    self.input_aligned,
                )
                .map_err(|err| TpuError::new(format!("YUV preprocess failed: {err}")))?;
            let preprocess_us = pre_start.elapsed().as_micros() as i64;

            let started = Instant::now();
            let mut task: *mut c_void = ptr::null_mut();
            let rc = unsafe {
                CVI_NN_ForwardAsync(
                    self.model,
                    self.inputs,
                    self.input_num,
                    self.outputs,
                    self.output_num,
                    &mut task,
                )
            };
            if rc != CVI_RC_SUCCESS {
                return Err(TpuError::new(format!("CVI_NN_ForwardAsync failed: {rc}")));
            }
            if task.is_null() {
                return Err(TpuError::new("CVI_NN_ForwardAsync returned a null task"));
            }
            Ok(AsyncForward {
                model: self.model,
                task,
                started,
                preprocess_us,
                image_w: frame.width as i32,
                image_h: frame.height as i32,
            })
        }

        pub fn wait_forward_async(
            &mut self,
            job: AsyncForward,
            config: InferenceConfig,
            timing: Option<&mut InferTiming>,
        ) -> Result<Vec<Detection>, TpuError> {
            let mut out = Vec::with_capacity(32);
            self.wait_forward_async_into(job, config, timing, &mut out)?;
            Ok(out)
        }

        pub fn wait_forward_async_into(
            &mut self,
            mut job: AsyncForward,
            config: InferenceConfig,
            mut timing: Option<&mut InferTiming>,
            out: &mut Vec<Detection>,
        ) -> Result<(), TpuError> {
            out.clear();
            if job.model != self.model {
                return Err(TpuError::new("async task belongs to another model"));
            }
            let task = std::mem::replace(&mut job.task, ptr::null_mut());
            let rc = unsafe { CVI_NN_ForwardWait(self.model, task) };
            let forward_us = job.started.elapsed().as_micros() as i64;
            super::check_forward_wait(rc)?;
            let post_start = Instant::now();
            self.get_detections_into(config, out)?;
            nms(out, config.iou_threshold);
            correct_yolo_boxes(out, job.image_h, job.image_w, self.input_h, self.input_w);
            let postprocess_us = post_start.elapsed().as_micros() as i64;
            if let Some(t) = timing.as_deref_mut() {
                *t = InferTiming {
                    decode_us: 0,
                    resize_us: job.preprocess_us,
                    preprocess_us: job.preprocess_us,
                    forward_us,
                    postprocess_us,
                };
            }
            Ok(())
        }

        pub fn infer_rgb_planar_timed(
            &mut self,
            rgb_planar: &[u8],
            image_w: i32,
            image_h: i32,
            config: InferenceConfig,
            mut timing: Option<&mut InferTiming>,
        ) -> Result<Vec<Detection>, TpuError> {
            let copy_start = Instant::now();
            let (input_ptr, input_len) = self.input_buffer()?;
            if rgb_planar.len() < input_len {
                return Err(TpuError::new("RGB planar input buffer is too small"));
            }
            let input = unsafe { slice::from_raw_parts_mut(input_ptr, input_len) };
            input.copy_from_slice(&rgb_planar[..input_len]);
            let copy_us = copy_start.elapsed().as_micros() as i64;

            let (detections, forward_us, postprocess_us) =
                self.forward_and_detections(config, image_w, image_h)?;

            if let Some(t) = timing.as_deref_mut() {
                *t = InferTiming {
                    decode_us: 0,
                    resize_us: copy_us,
                    preprocess_us: copy_us,
                    forward_us,
                    postprocess_us,
                };
            }
            Ok(detections)
        }

        pub fn infer_yuv420_timed(
            &mut self,
            yuv420: &[u8],
            image_w: i32,
            image_h: i32,
            config: InferenceConfig,
            mut timing: Option<&mut InferTiming>,
        ) -> Result<Vec<Detection>, TpuError> {
            if !matches!(
                self.input_format,
                ModelInputFormat::Yuv420Planar
                    | ModelInputFormat::YuvNv12
                    | ModelInputFormat::YuvNv21
            ) {
                return Err(TpuError::new("model input is not YUV420"));
            }

            let copy_start = Instant::now();
            let (input_ptr, input_len) = self.input_buffer()?;
            if yuv420.len() < input_len {
                return Err(TpuError::new("YUV420 input buffer is too small"));
            }
            let input = unsafe { slice::from_raw_parts_mut(input_ptr, input_len) };
            input.copy_from_slice(&yuv420[..input_len]);
            let copy_us = copy_start.elapsed().as_micros() as i64;

            let (detections, forward_us, postprocess_us) =
                self.forward_and_detections(config, image_w, image_h)?;

            if let Some(t) = timing.as_deref_mut() {
                *t = InferTiming {
                    decode_us: 0,
                    resize_us: copy_us,
                    preprocess_us: copy_us,
                    forward_us,
                    postprocess_us,
                };
            }
            Ok(detections)
        }

        /// Resolve the input tensor's backing buffer as a raw pointer and its
        /// required input length. Returned as a raw pointer (not a slice)
        /// so callers can also borrow `self` afterwards.
        fn input_buffer(&self) -> Result<(*mut u8, usize), TpuError> {
            let input_ptr = unsafe { CVI_NN_TensorPtr(self.input) as *mut u8 };
            if input_ptr.is_null() {
                return Err(TpuError::new("input tensor pointer is null"));
            }
            let input_len = if self.input_format == ModelInputFormat::Yuv420Planar
                && self.input_aligned
                && self.input_w > 0
                && self.input_h > 0
            {
                image_bridge::Yuv420Layout::cv181x_aligned(
                    self.input_w as usize,
                    self.input_h as usize,
                )
                .total_bytes
            } else {
                self.input_format.buffer_len(self.input_w, self.input_h)?
            };
            let input_tensor = unsafe { &*self.input };
            if input_tensor.mem_size < input_len {
                return Err(TpuError::new(format!(
                    "input tensor buffer is too small: mem_size={} required={input_len}",
                    input_tensor.mem_size
                )));
            }
            Ok((input_ptr, input_len))
        }

        fn forward_and_detections(
            &mut self,
            config: InferenceConfig,
            image_w: i32,
            image_h: i32,
        ) -> Result<(Vec<Detection>, i64, i64), TpuError> {
            let mut detections = Vec::with_capacity(32);
            let (fwd, post) =
                self.forward_and_detections_into(config, image_w, image_h, &mut detections)?;
            Ok((detections, fwd, post))
        }

        fn forward_and_detections_into(
            &mut self,
            config: InferenceConfig,
            image_w: i32,
            image_h: i32,
            detections: &mut Vec<Detection>,
        ) -> Result<(i64, i64), TpuError> {
            let fwd_start = Instant::now();
            let rc = unsafe {
                CVI_NN_Forward(
                    self.model,
                    self.inputs,
                    self.input_num,
                    self.outputs,
                    self.output_num,
                )
            };
            let forward_us = fwd_start.elapsed().as_micros() as i64;
            if rc != CVI_RC_SUCCESS {
                return Err(TpuError::new(format!("CVI_NN_Forward failed: {rc}")));
            }

            let post_start = Instant::now();
            self.get_detections_into(config, detections)?;
            nms(detections, config.iou_threshold);
            correct_yolo_boxes(detections, image_h, image_w, self.input_h, self.input_w);
            let postprocess_us = post_start.elapsed().as_micros() as i64;

            Ok((forward_us, postprocess_us))
        }

        #[cfg(feature = "imaging")]
        pub fn detect_image(
            &mut self,
            image: &[u8],
            out_path: &Path,
            config: InferenceConfig,
        ) -> Result<Vec<Detection>, TpuError> {
            let (dets, _) = self.detect_image_timed(image, out_path, config)?;
            Ok(dets)
        }

        #[cfg(feature = "imaging")]
        pub fn detect_image_timed(
            &mut self,
            image: &[u8],
            out_path: &Path,
            config: InferenceConfig,
        ) -> Result<(Vec<Detection>, InferTiming), TpuError> {
            self.preprocessor.reset_pad_cache();
            let (input_ptr, input_len) = self.input_buffer()?;
            let input = unsafe { slice::from_raw_parts_mut(input_ptr, input_len) };

            let pre_start = Instant::now();
            let (image_w, image_h) = self
                .preprocessor
                .image_to_tensor_aligned(
                    image,
                    input,
                    (self.input_w, self.input_h),
                    self.input_format,
                    self.input_aligned,
                )
                .map_err(|err| TpuError::new(format!("image preprocessing failed: {err}")))?;
            let preprocess_us = pre_start.elapsed().as_micros() as i64;
            let (detections, forward_us, postprocess_us) =
                self.forward_and_detections(config, image_w, image_h)?;

            image_bridge::draw_detections(image, &detections, out_path)
                .map_err(|err| TpuError::new(format!("failed to write annotated image: {err}")))?;
            Ok((
                detections,
                InferTiming {
                    decode_us: 0,
                    resize_us: preprocess_us,
                    preprocess_us,
                    forward_us,
                    postprocess_us,
                },
            ))
        }

        fn get_detections_into(
            &mut self,
            config: InferenceConfig,
            detections: &mut Vec<Detection>,
        ) -> Result<(), TpuError> {
            if self.output_num < 1 || self.output_shapes.is_empty() {
                return Err(TpuError::new("model has no output tensor"));
            }
            let out_count = self.output_num as usize;
            let outputs_slice = unsafe { slice::from_raw_parts_mut(self.outputs, out_count) };
            if out_count == 1 {
                let raw = tensor_as_raw(&mut outputs_slice[0], self.output_shapes[0])?;
                parse_yolov8_single_raw_into(
                    raw,
                    self.model_classes.unwrap_or(config.classes_num),
                    config.confidence_threshold,
                    detections,
                );
                return Ok(());
            }
            // Stack-backed array for up to 8 raw heads -> zero heap allocation per frame.
            const EMPTY: RawTensor<'static> = RawTensor {
                data: RawData::Fp32(&[]),
                shape: [0; 4],
            };
            if out_count <= 8 {
                let mut stack_heads = [EMPTY; 8];
                for (i, (tensor, &shape)) in outputs_slice
                    .iter_mut()
                    .zip(&self.output_shapes)
                    .enumerate()
                {
                    stack_heads[i] = tensor_as_raw(tensor, shape)?;
                }
                parse_yolov8_raw_heads_into(
                    &stack_heads[..out_count],
                    self.input_w,
                    self.input_h,
                    self.model_classes.unwrap_or(config.classes_num),
                    config.confidence_threshold,
                    detections,
                );
                return Ok(());
            }
            let mut raw_heads = Vec::with_capacity(out_count);
            for (tensor, &shape) in outputs_slice.iter_mut().zip(&self.output_shapes) {
                raw_heads.push(tensor_as_raw(tensor, shape)?);
            }
            parse_yolov8_raw_heads_into(
                &raw_heads,
                self.input_w,
                self.input_h,
                self.model_classes.unwrap_or(config.classes_num),
                config.confidence_threshold,
                detections,
            );
            Ok(())
        }
    }

    fn validate_output_layout(tensor: &CviTensor, shape: CviShape) -> Result<(), TpuError> {
        let mut expected = 1usize;
        for &d in shape.dim.iter().take(shape.dim_size.min(4)) {
            if d <= 0 {
                return Err(TpuError::new(format!("invalid output tensor dim {d}")));
            }
            expected = expected
                .checked_mul(d as usize)
                .ok_or_else(|| TpuError::new("output tensor element count overflow"))?;
        }
        if tensor.count < expected {
            return Err(TpuError::new(format!(
                "output tensor count {} smaller than shape elements {}",
                tensor.count, expected
            )));
        }
        let elem_bytes = match tensor.fmt {
            CVI_FMT_FP32 => 4usize,
            CVI_FMT_BF16 | CVI_FMT_INT16 => 2usize,
            CVI_FMT_INT8 | CVI_FMT_UINT8 => 1usize,
            other => {
                return Err(TpuError::new(format!(
                    "unsupported output tensor format: {other}"
                )));
            }
        };
        if tensor.aligned && tensor.mem_size != expected * elem_bytes {
            return Err(TpuError::new(format!(
                "padded aligned output tensor unsupported (mem_size={} expected={})",
                tensor.mem_size,
                expected * elem_bytes
            )));
        }
        Ok(())
    }

    impl Drop for YoloModel {
        fn drop(&mut self) {
            if !self.model.is_null() {
                unsafe {
                    CVI_NN_CleanupModel(self.model);
                }
            }
        }
    }

    fn tensor_as_raw<'a>(
        tensor: &'a mut CviTensor,
        shape: CviShape,
    ) -> Result<RawTensor<'a>, TpuError> {
        let count = tensor.count;
        let ptr = unsafe { CVI_NN_TensorPtr(tensor as *mut CviTensor) };
        if ptr.is_null() {
            return Err(TpuError::new("output tensor pointer is null"));
        }
        let dims = [shape.dim[0], shape.dim[1], shape.dim[2], shape.dim[3]];
        let data = match tensor.fmt {
            CVI_FMT_FP32 => {
                if count > tensor.mem_size / std::mem::size_of::<f32>()
                    || !(ptr as *const f32).is_aligned()
                {
                    return Err(TpuError::new("invalid FP32 output storage"));
                }
                RawData::Fp32(unsafe { slice::from_raw_parts(ptr.cast::<f32>(), count) })
            }
            CVI_FMT_BF16 => {
                if count > tensor.mem_size / std::mem::size_of::<u16>()
                    || !(ptr as *const u16).is_aligned()
                {
                    return Err(TpuError::new("invalid BF16 output storage"));
                }
                RawData::Bf16(unsafe { slice::from_raw_parts(ptr.cast::<u16>(), count) })
            }
            CVI_FMT_INT8 => {
                if count > tensor.mem_size {
                    return Err(TpuError::new("invalid INT8 output storage"));
                }
                RawData::Int8(
                    unsafe { slice::from_raw_parts(ptr.cast::<i8>(), count) },
                    tensor.qscale,
                )
            }
            CVI_FMT_UINT8 => {
                if count > tensor.mem_size {
                    return Err(TpuError::new("invalid UINT8 output storage"));
                }
                RawData::Uint8(
                    unsafe { slice::from_raw_parts(ptr.cast::<u8>(), count) },
                    tensor.qscale,
                    tensor.zero_point,
                )
            }
            CVI_FMT_INT16 => {
                if count > tensor.mem_size / std::mem::size_of::<i16>()
                    || !(ptr as *const i16).is_aligned()
                {
                    return Err(TpuError::new("invalid INT16 output storage"));
                }
                RawData::Int16(
                    unsafe { slice::from_raw_parts(ptr.cast::<i16>(), count) },
                    tensor.qscale,
                )
            }
            other => {
                return Err(TpuError::new(format!(
                    "unsupported output tensor format: {other}"
                )));
            }
        };
        Ok(RawTensor { data, shape: dims })
    }
}

#[cfg(not(target_arch = "riscv64"))]
mod imp {
    use super::{CameraFrame, Detection, InferTiming, InferenceConfig, ModelInputFormat, TpuError};
    use std::path::Path;

    pub struct YoloModel {
        model_classes: Option<i32>,
    }
    pub struct AsyncForward;

    impl YoloModel {
        pub fn open(_path: &Path) -> Result<Self, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn infer(
            &mut self,
            _frame: &CameraFrame,
            _config: InferenceConfig,
        ) -> Result<Vec<Detection>, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn input_dimensions(&self) -> (i32, i32) {
            (0, 0)
        }

        pub fn input_format(&self) -> ModelInputFormat {
            ModelInputFormat::RgbPlanar
        }

        pub fn warmup(&mut self) -> Result<i64, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn model_classes(&self) -> Option<i32> {
            self.model_classes
        }

        pub fn summary(&self) -> String {
            "tpu-stub".to_string()
        }

        pub fn infer_timed(
            &mut self,
            _frame: &CameraFrame,
            _config: InferenceConfig,
            _timing: Option<&mut InferTiming>,
        ) -> Result<Vec<Detection>, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn infer_timed_into(
            &mut self,
            _frame: &CameraFrame<impl AsRef<[u8]>>,
            _config: InferenceConfig,
            _timing: Option<&mut InferTiming>,
            _out: &mut Vec<Detection>,
        ) -> Result<(), TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn start_forward_async(
            &mut self,
            _frame: &CameraFrame<impl AsRef<[u8]>>,
        ) -> Result<AsyncForward, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn wait_forward_async(
            &mut self,
            _job: AsyncForward,
            _config: InferenceConfig,
            _timing: Option<&mut InferTiming>,
        ) -> Result<Vec<Detection>, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn wait_forward_async_into(
            &mut self,
            _job: AsyncForward,
            _config: InferenceConfig,
            _timing: Option<&mut InferTiming>,
            _out: &mut Vec<Detection>,
        ) -> Result<(), TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn infer_rgb_planar_timed(
            &mut self,
            _rgb_planar: &[u8],
            _image_w: i32,
            _image_h: i32,
            _config: InferenceConfig,
            _timing: Option<&mut InferTiming>,
        ) -> Result<Vec<Detection>, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        pub fn infer_yuv420_timed(
            &mut self,
            _yuv420: &[u8],
            _image_w: i32,
            _image_h: i32,
            _config: InferenceConfig,
            _timing: Option<&mut InferTiming>,
        ) -> Result<Vec<Detection>, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        #[cfg(feature = "imaging")]
        pub fn detect_image(
            &mut self,
            _image: &[u8],
            _out_path: &Path,
            _config: InferenceConfig,
        ) -> Result<Vec<Detection>, TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }

        #[cfg(feature = "imaging")]
        pub fn detect_image_timed(
            &mut self,
            _image: &[u8],
            _out_path: &Path,
            _config: InferenceConfig,
        ) -> Result<(Vec<Detection>, InferTiming), TpuError> {
            Err(TpuError::new(
                "akars was built without SG2002 TPU runtime support",
            ))
        }
    }
}

pub use imp::{AsyncForward, YoloModel};

pub fn open_model(path: impl AsRef<Path>) -> Result<YoloModel, TpuError> {
    YoloModel::open(path.as_ref())
}

#[cfg(test)]
mod class_tests {
    #[test]
    fn bundled_async_wait_uses_boolean_success_not_submit_status() {
        assert!(super::check_forward_wait(1).is_ok());
        for status in [0, -1, 2, i32::MIN] {
            assert!(super::check_forward_wait(status).is_err());
        }
    }

    #[test]
    fn shapes_override_cli_and_reject_ambiguous_heads() {
        for (shapes, expected) in [
            (vec![[1, 5, 1764, 1]], Some(1)),
            (vec![[1, 6, 1764, 1]], Some(2)),
            (
                vec![
                    [1, 64, 28, 48],
                    [1, 2, 28, 48],
                    [1, 64, 14, 24],
                    [1, 2, 14, 24],
                    [1, 64, 7, 12],
                    [1, 2, 7, 12],
                ],
                Some(2),
            ),
            (vec![[1, 64, 28, 48], [1, 1, 28, 48]], Some(1)),
            (
                vec![
                    [1, 64, 28, 48],
                    [1, 1, 28, 48],
                    [1, 64, 14, 24],
                    [1, 2, 14, 24],
                ],
                None,
            ),
            (vec![[1, 64, 28, 48], [1, 64, 14, 24]], None),
            // Non-raw-head multi-output without matching 64-ch DFL reg heads must return None.
            (vec![[1, 32, 28, 48], [1, 32, 14, 24]], None),
        ] {
            assert_eq!(super::infer_classes(&shapes), expected);
        }
    }
}
