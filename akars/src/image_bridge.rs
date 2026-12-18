#[cfg(feature = "imaging")]
use image::codecs::jpeg::JpegEncoder;
#[cfg(feature = "imaging")]
use image::{DynamicImage, ExtendedColorType, ImageFormat, Rgb, RgbImage};
use std::error::Error;
use std::fmt;
#[cfg(feature = "imaging")]
use std::fs::File;
#[cfg(feature = "imaging")]
use std::path::Path;
use std::time::Instant;
use zune_core::bytestream::ZCursor;
use zune_core::colorspace::ColorSpace;
use zune_core::options::DecoderOptions;
use zune_jpeg::JpegDecoder;

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct ImagePreprocessTiming {
    pub src_w: i32,
    pub src_h: i32,
    /// JPEG decode microseconds.
    pub decode_us: i64,
    /// Resize, letterbox clear, and planar pack microseconds.
    pub resize_us: i64,
}

#[derive(Debug)]
pub enum ImageBridgeError {
    InvalidInput(&'static str),
    JpegDecode(zune_jpeg::errors::DecodeErrors),
    #[cfg(feature = "imaging")]
    ImageDecode(image::ImageError),
    #[cfg(feature = "imaging")]
    Save(image::ImageError),
    Io(std::io::Error),
}

impl fmt::Display for ImageBridgeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(message) => f.write_str(message),
            Self::JpegDecode(err) => write!(f, "JPEG decode failed: {err}"),
            #[cfg(feature = "imaging")]
            Self::ImageDecode(err) => write!(f, "image decode failed: {err}"),
            #[cfg(feature = "imaging")]
            Self::Save(err) => write!(f, "image save failed: {err}"),
            Self::Io(err) => write!(f, "image I/O failed: {err}"),
        }
    }
}

impl Error for ImageBridgeError {}

#[inline]
const fn align_up(value: usize, align: usize) -> usize {
    (value + align - 1) & !(align - 1)
}

/// Memory layout of a YUV420 planar (`I420`) tensor buffer, supporting both tightly packed
/// buffers and CV181x VPSS-aligned buffers (`y_align=128, uv_align=64, ch_align=64`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Yuv420Layout {
    pub y_stride: usize,
    pub uv_stride: usize,
    pub u_offset: usize,
    pub v_offset: usize,
    pub total_bytes: usize,
}

impl Yuv420Layout {
    pub const fn packed(width: usize, height: usize) -> Self {
        let y_stride = width;
        let uv_stride = width / 2;
        let u_offset = width * height;
        let uv_size = uv_stride * (height / 2);
        let v_offset = u_offset + uv_size;
        Self {
            y_stride,
            uv_stride,
            u_offset,
            v_offset,
            total_bytes: v_offset + uv_size,
        }
    }

    /// Exact CV181x TPU-MLIR `YUV420_PLANAR` aligned tensor layout (`preprocess.py` VPSS rules).
    pub const fn cv181x_aligned(width: usize, height: usize) -> Self {
        let y_stride = align_up(width, 128);
        let uv_stride = align_up(width / 2, 64);
        let u_offset = align_up(height * y_stride, 64);
        let v_offset = align_up(u_offset + (height / 2) * uv_stride, 64);
        let total_bytes = align_up(v_offset + (height / 2) * uv_stride, 64);
        Self {
            y_stride,
            uv_stride,
            u_offset,
            v_offset,
            total_bytes,
        }
    }

    pub const fn for_tensor(width: usize, height: usize, aligned: bool) -> Self {
        if aligned {
            Self::cv181x_aligned(width, height)
        } else {
            Self::packed(width, height)
        }
    }
}

/// Reusable MJPEG preprocessor for the TPU hot path.
///
/// The buffers and interpolation tables are kept across frames to avoid
/// per-frame allocation. Keep one instance per model/input stream.
#[derive(Default)]
pub struct ImagePreprocessor {
    decode_buffer: Vec<u8>,
    tmp_u: Vec<u8>,
    tmp_v: Vec<u8>,
    x_cache: InterpolationCache,
    y_cache: InterpolationCache,
    cx_cache: InterpolationCache,
    cy_cache: InterpolationCache,
    padded_key: Option<PaddingCacheKey>,
}

type PaddingCacheKey = ((i32, i32), (i32, i32), crate::tpu::ModelInputFormat, bool);

impl ImagePreprocessor {
    pub fn new() -> Self {
        Self::default()
    }

    /// Clear cached static letterbox pad state (call before reusing dst with a different geometry/caller).
    pub fn reset_pad_cache(&mut self) {
        self.padded_key = None;
    }

    /// Hot-path I422 -> tightly packed model input tensor preparation reusing internal scratch buffers.
    pub fn prepare_i422_cached(
        &mut self,
        src: &[u8],
        dst: &mut [u8],
        source: (i32, i32),
        target: (i32, i32),
        format: crate::tpu::ModelInputFormat,
    ) -> Result<(), ImageBridgeError> {
        self.prepare_i422_cached_aligned(src, dst, source, target, format, false)
    }

    /// Hot-path I422 -> model input tensor preparation supporting CV181x hardware-aligned YUV420 strides.
    pub fn prepare_i422_cached_aligned(
        &mut self,
        src: &[u8],
        dst: &mut [u8],
        source: (i32, i32),
        target: (i32, i32),
        format: crate::tpu::ModelInputFormat,
        aligned: bool,
    ) -> Result<(), ImageBridgeError> {
        let key = (source, target, format, aligned);
        let skip_pad = self.padded_key == Some(key);
        prepare_i422_inner(
            src,
            dst,
            source,
            target,
            format,
            aligned,
            skip_pad,
            &mut self.tmp_u,
            &mut self.tmp_v,
            &mut self.x_cache,
            &mut self.y_cache,
            &mut self.cx_cache,
            &mut self.cy_cache,
        )?;
        self.padded_key = Some(key);
        Ok(())
    }

    #[cfg(feature = "imaging")]
    pub fn image_to_tensor(
        &mut self,
        image: &[u8],
        dst: &mut [u8],
        dims: (i32, i32),
        format: crate::tpu::ModelInputFormat,
    ) -> Result<(i32, i32), ImageBridgeError> {
        self.image_to_tensor_aligned(image, dst, dims, format, false)
    }

    #[cfg(feature = "imaging")]
    pub fn image_to_tensor_aligned(
        &mut self,
        image: &[u8],
        dst: &mut [u8],
        dims: (i32, i32),
        format: crate::tpu::ModelInputFormat,
        aligned: bool,
    ) -> Result<(i32, i32), ImageBridgeError> {
        let rgb = image::load_from_memory(image)
            .map_err(ImageBridgeError::ImageDecode)?
            .into_rgb8();
        let (src_w, src_h) = rgb.dimensions();
        let (dst_w, dst_h) = valid_dimensions(dims.0, dims.1)?;
        let (width, height, left, top) = window(
            src_w as usize,
            src_h as usize,
            dst_w as usize,
            dst_h as usize,
        );
        let rgb = if src_w % 2 != 0 || src_h % 2 != 0 {
            let scaled = image::imageops::resize(
                &rgb,
                width as u32,
                height as u32,
                image::imageops::FilterType::Triangle,
            );
            let mut padded = RgbImage::new(dst_w, dst_h);
            image::imageops::replace(&mut padded, &scaled, left as i64, top as i64);
            padded
        } else {
            rgb
        };
        let pixels = rgb.as_raw();
        let count = pixels.len() / 3;
        self.decode_buffer.resize(count * 2, 0);
        let (luma, chroma) = self.decode_buffer.split_at_mut(count);
        let (blue, red) = chroma.split_at_mut(count / 2);
        for (index, pair) in pixels.as_chunks::<6>().0.iter().enumerate() {
            let mut cb = 0;
            let mut cr = 0;
            for (offset, pixel) in pair.as_chunks::<3>().0.iter().enumerate() {
                let (r, g, b) = (
                    i32::from(pixel[0]),
                    i32::from(pixel[1]),
                    i32::from(pixel[2]),
                );
                luma[2 * index + offset] = ((77 * r + 150 * g + 29 * b + 128) >> 8) as u8;
                cb += -43 * r - 85 * g + 128 * b;
                cr += 128 * r - 107 * g - 21 * b;
            }
            blue[index] = (128 + ((cb + 256) >> 9)).clamp(0, 255) as u8;
            red[index] = (128 + ((cr + 256) >> 9)).clamp(0, 255) as u8;
        }
        self.padded_key = None;
        prepare_i422_inner(
            &self.decode_buffer,
            dst,
            (rgb.width() as i32, rgb.height() as i32),
            dims,
            format,
            aligned,
            false,
            &mut self.tmp_u,
            &mut self.tmp_v,
            &mut self.x_cache,
            &mut self.y_cache,
            &mut self.cx_cache,
            &mut self.cy_cache,
        )?;
        Ok((src_w as i32, src_h as i32))
    }

    pub fn mjpeg_to_rgb_planar(
        &mut self,
        jpeg: &[u8],
        dst: &mut [u8],
        dst_w: i32,
        dst_h: i32,
    ) -> Result<ImagePreprocessTiming, ImageBridgeError> {
        if jpeg.is_empty() {
            return Err(ImageBridgeError::InvalidInput("empty JPEG input"));
        }
        let (dst_w, dst_h) = valid_dimensions(dst_w, dst_h)?;
        let channel_size = checked_image_len(dst_w, dst_h, 1)?;
        let required_len = checked_image_len(dst_w, dst_h, 3)?;
        if dst.len() < required_len {
            return Err(ImageBridgeError::InvalidInput(
                "destination tensor buffer is too small",
            ));
        }

        let t0 = Instant::now();
        let (src_w, src_h) = decode_jpeg_rgb_into(jpeg, &mut self.decode_buffer)?;
        let decode_us = elapsed_us(t0);

        let src_w_i32 = i32::try_from(src_w)
            .map_err(|_| ImageBridgeError::InvalidInput("source image width exceeds i32"))?;
        let src_h_i32 = i32::try_from(src_h)
            .map_err(|_| ImageBridgeError::InvalidInput("source image height exceeds i32"))?;

        let scale = (dst_w as f64 / src_w as f64).min(dst_h as f64 / src_h as f64);
        let resized_w = ((src_w as f64 * scale) as u32).max(1);
        let resized_h = ((src_h as f64 * scale) as u32).max(1);
        let pad_left = (dst_w - resized_w) / 2;
        let pad_top = (dst_h - resized_h) / 2;

        let t1 = Instant::now();
        clear_letterbox_padding(
            dst,
            dst_w,
            dst_h,
            resized_w,
            resized_h,
            channel_size,
            pad_left,
            pad_top,
        );
        resize_pack_rgb_planar(
            &self.decode_buffer,
            src_w,
            src_h,
            dst,
            dst_w,
            resized_w,
            resized_h,
            channel_size,
            pad_left,
            pad_top,
            &mut self.x_cache,
            &mut self.y_cache,
        );
        let resize_us = elapsed_us(t1);

        Ok(ImagePreprocessTiming {
            src_w: src_w_i32,
            src_h: src_h_i32,
            decode_us,
            resize_us,
        })
    }
}

pub fn prepare_i422(
    src: &[u8],
    dst: &mut [u8],
    source: (i32, i32),
    target: (i32, i32),
    format: crate::tpu::ModelInputFormat,
) -> Result<(), ImageBridgeError> {
    let mut tmp_u = Vec::new();
    let mut tmp_v = Vec::new();
    let mut x_cache = InterpolationCache::default();
    let mut y_cache = InterpolationCache::default();
    let mut cx_cache = InterpolationCache::default();
    let mut cy_cache = InterpolationCache::default();
    prepare_i422_inner(
        src,
        dst,
        source,
        target,
        format,
        false,
        false,
        &mut tmp_u,
        &mut tmp_v,
        &mut x_cache,
        &mut y_cache,
        &mut cx_cache,
        &mut cy_cache,
    )
}

#[allow(clippy::too_many_arguments)]
fn prepare_i422_inner(
    src: &[u8],
    dst: &mut [u8],
    source: (i32, i32),
    target: (i32, i32),
    format: crate::tpu::ModelInputFormat,
    aligned: bool,
    skip_static_pad: bool,
    tmp_u: &mut Vec<u8>,
    tmp_v: &mut Vec<u8>,
    x_cache: &mut InterpolationCache,
    y_cache: &mut InterpolationCache,
    cx_cache: &mut InterpolationCache,
    cy_cache: &mut InterpolationCache,
) -> Result<(), ImageBridgeError> {
    use crate::tpu::ModelInputFormat::*;
    let (sw, sh) = valid_dimensions(source.0, source.1)?;
    let (dw, dh) = valid_dimensions(target.0, target.1)?;
    let (sw, sh, dw, dh) = (sw as usize, sh as usize, dw as usize, dh as usize);
    if format == RgbPlanar {
        if source == target {
            return yuv422p_to_rgb_planar(src, dst, target.0, target.1);
        }
        if dst.len() < dw * dh * 3 {
            return Err(ImageBridgeError::InvalidInput("short RGB tensor"));
        }
        let mut rgb = vec![0; sw * sh * 3];
        yuv422p_to_rgb_planar(src, &mut rgb, source.0, source.1)?;
        let (w, h, x, y) = window(sw, sh, dw, dh);
        for (plane, buf) in rgb.chunks_exact(sw * sh).zip(dst.chunks_exact_mut(dw * dh)) {
            if !skip_static_pad {
                buf.fill(0);
            }
            scale_plane_cached(
                plane,
                sw,
                sh,
                &mut PlaneWindow {
                    buf,
                    stride: dw,
                    w,
                    h,
                    x,
                    y,
                },
                x_cache,
                y_cache,
            );
        }
        return Ok(());
    }
    if source == target && format == YuvNv12 && !aligned {
        return yuv422p_to_nv12(src, dst, target.0, target.1);
    }
    if source == target && format == YuvNv21 && !aligned {
        return yuv422p_to_nv21(src, dst, target.0, target.1);
    }
    let layout = Yuv420Layout::for_tensor(dw, dh, aligned && format == Yuv420Planar);
    yuv422p_to_yuv420p_scaled_inner(
        src,
        dst,
        source.0,
        source.1,
        target.0,
        target.1,
        layout,
        skip_static_pad,
        tmp_u,
        tmp_v,
        x_cache,
        y_cache,
        cx_cache,
        cy_cache,
    )?;
    if format != Yuv420Planar {
        let count = dw * dh / 4;
        tmp_u.clear();
        tmp_u.extend_from_slice(&dst[dw * dh..dw * dh + count * 2]);
        let (blue, red) = tmp_u.split_at(count);
        for (index, pair) in dst[dw * dh..].as_chunks_mut::<2>().0.iter_mut().take(count).enumerate() {
            pair.copy_from_slice(&if format == YuvNv12 {
                [blue[index], red[index]]
            } else {
                [red[index], blue[index]]
            });
        }
    }
    Ok(())
}

/// Convert a YUV422 planar (I422 / YU16) frame into an RGB planar tensor (R
/// plane, then G plane, then B plane), without resizing. The source dimensions
/// must equal the destination dimensions; the camera is configured to output
/// frames at exactly the model input size.
///
/// I422 stores three separate planes: a full-size Y plane (w×h), then a U plane
/// and a V plane each subsampled horizontally only (w/2 × h). Two horizontally
/// adjacent pixels share one U/V sample. Uses full-range BT.601 (JFIF)
/// coefficients so the result matches the RGB the old JPEG decode path produced,
/// keeping the model input distribution stable.
pub fn yuv422p_to_rgb_planar(
    yuv: &[u8],
    dst: &mut [u8],
    width: i32,
    height: i32,
) -> Result<(), ImageBridgeError> {
    let (w, h) = valid_dimensions(width, height)?;
    let w = w as usize;
    let h = h as usize;
    if (w & 1) != 0 {
        return Err(ImageBridgeError::InvalidInput(
            "I422 conversion requires an even image width",
        ));
    }
    let y_size = w * h;
    let chroma_w = w / 2;
    let chroma_size = chroma_w * h;

    if yuv.len() < y_size + 2 * chroma_size {
        return Err(ImageBridgeError::InvalidInput(
            "YUV input smaller than one I422 frame",
        ));
    }
    if dst.len() < y_size * 3 {
        return Err(ImageBridgeError::InvalidInput(
            "destination tensor buffer is too small",
        ));
    }

    let (y_plane, chroma) = yuv.split_at(y_size);
    let (u_plane, v_plane) = chroma.split_at(chroma_size);
    let (r_plane, rest) = dst.split_at_mut(y_size);
    let (g_plane, b_plane) = rest.split_at_mut(y_size);

    #[cfg(target_arch = "riscv64")]
    {
        unsafe extern "C" {
            fn akars_i422_rgb(
                y: *const u8, u: *const u8, v: *const u8,
                r: *mut u8, g: *mut u8, b: *mut u8, pairs: usize,
            );
        }
        // Width is even and all plane sizes were checked above. Each lane
        // consumes one chroma pair and reads/writes exactly two pixels.
        unsafe {
            akars_i422_rgb(
                y_plane.as_ptr(), u_plane.as_ptr(), v_plane.as_ptr(),
                r_plane.as_mut_ptr(), g_plane.as_mut_ptr(), b_plane.as_mut_ptr(), chroma_size,
            );
        }
    }
    #[cfg(not(target_arch = "riscv64"))]
    yuv422p_to_rgb_planar_scalar(y_plane, u_plane, v_plane, r_plane, g_plane, b_plane, w, h);
    Ok(())
}

/// Convert a YUV422 planar (I422 / YU16) frame into YUV420 planar (I420): a
/// full-size Y plane, followed by U and V planes subsampled 2x horizontally and
/// 2x vertically. Width and height must both be even.
pub fn yuv422p_to_yuv420p(
    yuv422: &[u8],
    dst: &mut [u8],
    width: i32,
    height: i32,
) -> Result<(), ImageBridgeError> {
    let (w, h) = valid_dimensions(width, height)?;
    let w = w as usize;
    let h = h as usize;
    if (w & 1) != 0 || (h & 1) != 0 {
        return Err(ImageBridgeError::InvalidInput(
            "I420 conversion requires even image dimensions",
        ));
    }

    let y_size = w * h;
    let src_chroma_w = w / 2;
    let src_chroma_size = src_chroma_w * h;
    let dst_chroma_h = h / 2;
    let dst_chroma_size = src_chroma_w * dst_chroma_h;
    let dst_len = y_size + 2 * dst_chroma_size;

    if yuv422.len() < y_size + 2 * src_chroma_size {
        return Err(ImageBridgeError::InvalidInput(
            "YUV input smaller than one I422 frame",
        ));
    }
    if dst.len() < dst_len {
        return Err(ImageBridgeError::InvalidInput(
            "destination tensor buffer is too small",
        ));
    }

    let (src_y, chroma) = yuv422.split_at(y_size);
    let (src_u, src_v) = chroma.split_at(src_chroma_size);
    let (dst_y, dst_chroma) = dst.split_at_mut(y_size);
    let (dst_u, dst_v) = dst_chroma.split_at_mut(dst_chroma_size);

    dst_y.copy_from_slice(src_y);
    downsample_i422_chroma_to_i420(src_u, dst_u, src_chroma_w, h);
    downsample_i422_chroma_to_i420(src_v, dst_v, src_chroma_w, h);
    Ok(())
}

pub(crate) fn window(sw: usize, sh: usize, dw: usize, dh: usize) -> (usize, usize, usize, usize) {
    let scale = (dw as f64 / sw as f64).min(dh as f64 / sh as f64);
    let width = (((sw as f64 * scale) as usize) & !1).max(2).min(dw);
    let height = (((sh as f64 * scale) as usize) & !1).max(2).min(dh);
    (width, height, (dw - width) / 2, (dh - height) / 2)
}

/// Convert an I422 frame captured at (`src_w`, `src_h`) into an I420 tensor at
/// (`dst_w`, `dst_h`) using aspect-preserving letterbox: a single uniform scale
/// followed by a centered pad. The scale/pad geometry deliberately mirrors
/// `correct_yolo_boxes`, which assumes the tensor was filled the same way, so
/// detections map back to camera coordinates without an offset error even when
/// the capture size differs from the model input.
///
/// Luma padding is filled with 0 and chroma padding with 128 (full-range BT.601
/// black, the YUV equivalent of the RGB-black pad the MJPEG letterbox path uses).
/// This keeps a round object round instead of anamorphically stretching it, which
/// a non-uniform resize would distort and would also desynchronize from the box
/// remapping.
///
/// When the source already matches the destination this defers to the plain
/// [`yuv422p_to_yuv420p`] repack, so a camera negotiated at exactly the model
/// input size (e.g. 640x480, camera A) keeps byte-for-byte identical behavior and
/// cost.
pub fn yuv422p_to_yuv420p_scaled(
    yuv422: &[u8],
    dst: &mut [u8],
    src_w: i32,
    src_h: i32,
    dst_w: i32,
    dst_h: i32,
) -> Result<(), ImageBridgeError> {
    let (dw, dh) = valid_dimensions(dst_w, dst_h)?;
    let mut tmp_u = Vec::new();
    let mut tmp_v = Vec::new();
    let mut x_cache = InterpolationCache::default();
    let mut y_cache = InterpolationCache::default();
    let mut cx_cache = InterpolationCache::default();
    let mut cy_cache = InterpolationCache::default();
    yuv422p_to_yuv420p_scaled_inner(
        yuv422,
        dst,
        src_w,
        src_h,
        dst_w,
        dst_h,
        Yuv420Layout::packed(dw as usize, dh as usize),
        false,
        &mut tmp_u,
        &mut tmp_v,
        &mut x_cache,
        &mut y_cache,
        &mut cx_cache,
        &mut cy_cache,
    )
}

#[allow(clippy::too_many_arguments)]
fn yuv422p_to_yuv420p_scaled_inner(
    yuv422: &[u8],
    dst: &mut [u8],
    src_w: i32,
    src_h: i32,
    dst_w: i32,
    dst_h: i32,
    layout: Yuv420Layout,
    skip_static_pad: bool,
    tmp_u: &mut Vec<u8>,
    tmp_v: &mut Vec<u8>,
    x_cache: &mut InterpolationCache,
    y_cache: &mut InterpolationCache,
    cx_cache: &mut InterpolationCache,
    cy_cache: &mut InterpolationCache,
) -> Result<(), ImageBridgeError> {
    let (sw, sh) = valid_dimensions(src_w, src_h)?;
    let (dw, dh) = valid_dimensions(dst_w, dst_h)?;
    let (sw, sh, dw, dh) = (sw as usize, sh as usize, dw as usize, dh as usize);
    if (sw & 1) != 0 || (sh & 1) != 0 || (dw & 1) != 0 || (dh & 1) != 0 {
        return Err(ImageBridgeError::InvalidInput(
            "I420 conversion requires even image dimensions",
        ));
    }

    let is_packed = layout.y_stride == dw
        && layout.uv_stride == dw / 2
        && layout.u_offset == dw * dh
        && layout.v_offset == dw * dh + (dw / 2) * (dh / 2);

    if sw == dw && sh == dh && is_packed {
        return yuv422p_to_yuv420p(yuv422, dst, src_w, src_h);
    }

    let src_y = sw * sh;
    let src_chroma_w = sw / 2;
    let src_chroma_size = src_chroma_w * sh;
    if yuv422.len() < src_y + 2 * src_chroma_size {
        return Err(ImageBridgeError::InvalidInput(
            "YUV input smaller than one I422 frame",
        ));
    }

    if dst.len() < layout.total_bytes {
        return Err(ImageBridgeError::InvalidInput(
            "destination tensor buffer is too small",
        ));
    }

    let (s_y, s_rest) = yuv422.split_at(src_y);
    let (s_u, s_v) = s_rest.split_at(src_chroma_size);
    let (d_y, d_rest) = dst.split_at_mut(layout.u_offset);
    let uv_span = layout.v_offset - layout.u_offset;
    let (d_u, d_v_full) = d_rest.split_at_mut(uv_span);
    let d_v = &mut d_v_full[..layout.total_bytes - layout.v_offset];

    // Exact 5:4 zero-allocation fast path (e.g. 640x360 -> 512x288).
    if is_packed && sw * 4 == dw * 5 && sh * 4 == dh * 5 && sw % 10 == 0 && sh % 10 == 0 {
        scale_plane_5_to_4(s_y, d_y, sw, sh);
        scale_i422_chroma_5_to_4_i420(s_u, d_u, src_chroma_w, sh);
        scale_i422_chroma_5_to_4_i420(s_v, d_v, src_chroma_w, sh);
        return Ok(());
    }

    let (resized_w, resized_h, pad_left, pad_top) = window(sw, sh, dw, dh);

    if !skip_static_pad {
        if resized_w == dw && is_packed {
            let start = pad_top * layout.y_stride;
            d_y[..start].fill(0);
            d_y[start + resized_h * layout.y_stride..].fill(0);
            let cstart = (pad_top / 2) * layout.uv_stride;
            let cend = cstart + (resized_h / 2) * layout.uv_stride;
            for plane in [&mut *d_u, &mut *d_v] {
                plane[..cstart].fill(128);
                plane[cend..].fill(128);
            }
        } else {
            d_y.fill(0);
            d_u.fill(128);
            d_v.fill(128);
        }
    }

    // Exact 2:1 zero-allocation SWAR fast path (e.g. 640x360 -> 320x180 inside 320x192, strided or packed).
    if pad_left == 0 && (pad_top & 1) == 0 && resized_w * 2 == sw && resized_h * 2 == sh && (sw & 3) == 0 && (sh & 3) == 0 {
        scale_plane_2_to_1_strided(s_y, sw, sh, d_y, layout.y_stride, pad_top);
        scale_i422_chroma_2_to_1_i420_strided(s_u, src_chroma_w, sh, d_u, layout.uv_stride, pad_top / 2);
        scale_i422_chroma_2_to_1_i420_strided(s_v, src_chroma_w, sh, d_v, layout.uv_stride, pad_top / 2);
        return Ok(());
    }

    // Exact 5:3 zero-allocation fixed-point fast path (e.g. 640x360 -> 384x216 inside 384x224, strided or packed).
    if pad_left == 0
        && (pad_top & 1) == 0
        && resized_w * 5 == sw * 3
        && resized_h * 5 == sh * 3
        && sw % 10 == 0
        && sh % 10 == 0
    {
        scale_plane_5_to_3_strided(s_y, sw, sh, d_y, layout.y_stride, pad_top);
        scale_i422_chroma_5_to_3_i420_strided(s_u, src_chroma_w, sh, d_u, layout.uv_stride, pad_top / 2);
        scale_i422_chroma_5_to_3_i420_strided(s_v, src_chroma_w, sh, d_v, layout.uv_stride, pad_top / 2);
        return Ok(());
    }

    scale_plane_cached(
        s_y,
        sw,
        sh,
        &mut PlaneWindow {
            buf: d_y,
            stride: layout.y_stride,
            w: resized_w,
            h: resized_h,
            x: pad_left,
            y: pad_top,
        },
        x_cache,
        y_cache,
    );

    if resized_w == sw && resized_h == sh && layout.uv_stride == src_chroma_w && pad_left == 0 {
        let offset = (pad_top / 2) * layout.uv_stride;
        let end = offset + src_chroma_w * (sh / 2);
        downsample_i422_chroma_to_i420(s_u, &mut d_u[offset..end], src_chroma_w, sh);
        downsample_i422_chroma_to_i420(s_v, &mut d_v[offset..end], src_chroma_w, sh);
        return Ok(());
    }
    let src_chroma_i420_size = src_chroma_w * (sh / 2);
    tmp_u.resize(src_chroma_i420_size, 0);
    tmp_v.resize(src_chroma_i420_size, 0);
    downsample_i422_chroma_to_i420(s_u, tmp_u, src_chroma_w, sh);
    downsample_i422_chroma_to_i420(s_v, tmp_v, src_chroma_w, sh);
    scale_plane_cached(
        tmp_u,
        src_chroma_w,
        sh / 2,
        &mut PlaneWindow {
            buf: d_u,
            stride: layout.uv_stride,
            w: resized_w / 2,
            h: resized_h / 2,
            x: pad_left / 2,
            y: pad_top / 2,
        },
        cx_cache,
        cy_cache,
    );
    scale_plane_cached(
        tmp_v,
        src_chroma_w,
        sh / 2,
        &mut PlaneWindow {
            buf: d_v,
            stride: layout.uv_stride,
            w: resized_w / 2,
            h: resized_h / 2,
            x: pad_left / 2,
            y: pad_top / 2,
        },
        cx_cache,
        cy_cache,
    );

    Ok(())
}

/// Exact 2:1 box-average downsampler (bit-exact with `scale_plane_cached` at scale 2.0).
/// Supports arbitrary destination row stride (e.g. CV181x 128B alignment).
fn scale_plane_2_to_1_strided(
    src: &[u8],
    src_w: usize,
    src_h: usize,
    dst: &mut [u8],
    dst_stride: usize,
    pad_top: usize,
) {
    let dst_w = src_w / 2;
    let dst_h = src_h / 2;
    for dy in 0..dst_h {
        let r0 = &src[(dy * 2) * src_w..(dy * 2 + 1) * src_w];
        let r1 = &src[(dy * 2 + 1) * src_w..(dy * 2 + 2) * src_w];
        let out = &mut dst[(pad_top + dy) * dst_stride..(pad_top + dy) * dst_stride + dst_w];
        let mut dx = 0usize;
        while dx + 4 <= dst_w {
            let sx = dx * 2;
            out[dx] = ((r0[sx] as u32 + r0[sx + 1] as u32 + r1[sx] as u32 + r1[sx + 1] as u32 + 2) >> 2) as u8;
            out[dx + 1] = ((r0[sx + 2] as u32 + r0[sx + 3] as u32 + r1[sx + 2] as u32 + r1[sx + 3] as u32 + 2) >> 2) as u8;
            out[dx + 2] = ((r0[sx + 4] as u32 + r0[sx + 5] as u32 + r1[sx + 4] as u32 + r1[sx + 5] as u32 + 2) >> 2) as u8;
            out[dx + 3] = ((r0[sx + 6] as u32 + r0[sx + 7] as u32 + r1[sx + 6] as u32 + r1[sx + 7] as u32 + 2) >> 2) as u8;
            dx += 4;
        }
        while dx < dst_w {
            let sx = dx * 2;
            out[dx] = ((r0[sx] as u32 + r0[sx + 1] as u32 + r1[sx] as u32 + r1[sx + 1] as u32 + 2) >> 2) as u8;
            dx += 1;
        }
    }
}

/// Fused I422 -> I420 vertical 2x collapse + 2:1 box-average chroma downsampler (zero heap alloc, bit-exact).
fn scale_i422_chroma_2_to_1_i420_strided(
    src: &[u8],
    chroma_w: usize,
    src_h: usize,
    dst: &mut [u8],
    dst_stride: usize,
    pad_top: usize,
) {
    let dst_w = chroma_w / 2;
    let dst_h = src_h / 4;
    let mut strip = [[0u8; 512]; 2];
    let mut heap_strip: Vec<u8> = if chroma_w > 512 {
        vec![0u8; chroma_w * 2]
    } else {
        Vec::new()
    };

    for dy in 0..dst_h {
        for sub in 0..2 {
            let s0 = (dy * 4 + sub * 2) * chroma_w;
            let s1 = s0 + chroma_w;
            let target_row: &mut [u8] = if chroma_w <= 512 {
                &mut strip[sub][..chroma_w]
            } else {
                &mut heap_strip[sub * chroma_w..(sub + 1) * chroma_w]
            };
            collapse_pair_swar(&src[s0..s0 + chroma_w], &src[s1..s1 + chroma_w], target_row);
        }
        let (r0, r1): (&[u8], &[u8]) = if chroma_w <= 512 {
            (&strip[0][..chroma_w], &strip[1][..chroma_w])
        } else {
            (&heap_strip[..chroma_w], &heap_strip[chroma_w..2 * chroma_w])
        };
        let out = &mut dst[(pad_top + dy) * dst_stride..(pad_top + dy) * dst_stride + dst_w];
        for (dx, pixel) in out.iter_mut().enumerate() {
            let sx = dx * 2;
            *pixel = ((r0[sx] as u32 + r0[sx + 1] as u32 + r1[sx] as u32 + r1[sx + 1] as u32 + 2) >> 2) as u8;
        }
    }
}

/// Specialized 5:3 bilinear downsampler (e.g. 640x360 -> 384x216 inside 384x224).
/// Bit-exact with `scale_plane_cached`: every 5 source samples map to 3 destination samples
/// with exact weights `(0: 171/85), (2: 256/0), (3: 85/171)` and rounding `(+32768) >> 16`.
fn scale_plane_5_to_3_strided(
    src: &[u8],
    src_w: usize,
    src_h: usize,
    dst: &mut [u8],
    dst_stride: usize,
    pad_top: usize,
) {
    let dst_w = src_w * 3 / 5;
    let blocks_x = src_w / 5;
    let blocks_y = src_h / 5;
    const Y_SPEC: [(usize, u32, u32); 3] = [(0, 171, 85), (2, 256, 0), (3, 85, 171)];

    for by in 0..blocks_y {
        let sy_base = by * 5;
        let dy_base = pad_top + by * 3;
        for (oy, &(y_off, wy0, wy1)) in Y_SPEC.iter().enumerate() {
            let r0 = &src[(sy_base + y_off) * src_w..(sy_base + y_off + 1) * src_w];
            let r1 = if wy1 == 0 {
                r0
            } else {
                &src[(sy_base + y_off + 1) * src_w..(sy_base + y_off + 2) * src_w]
            };
            let out = &mut dst[(dy_base + oy) * dst_stride..(dy_base + oy) * dst_stride + dst_w];
            for bx in 0..blocks_x {
                let sx = bx * 5;
                let dx = bx * 3;
                let h0 = wy0 * (171 * r0[sx] as u32 + 85 * r0[sx + 1] as u32)
                    + wy1 * (171 * r1[sx] as u32 + 85 * r1[sx + 1] as u32);
                let h1 = (wy0 * r0[sx + 2] as u32 + wy1 * r1[sx + 2] as u32) << 8;
                let h2 = wy0 * (85 * r0[sx + 3] as u32 + 171 * r0[sx + 4] as u32)
                    + wy1 * (85 * r1[sx + 3] as u32 + 171 * r1[sx + 4] as u32);
                out[dx] = ((h0 + 32_768) >> 16) as u8;
                out[dx + 1] = ((h1 + 32_768) >> 16) as u8;
                out[dx + 2] = ((h2 + 32_768) >> 16) as u8;
            }
        }
    }
}

/// Fused I422 -> I420 vertical 2x collapse + 5:3 bilinear chroma downsampler (zero heap alloc, bit-exact).
fn scale_i422_chroma_5_to_3_i420_strided(
    src: &[u8],
    chroma_w: usize,
    src_h: usize,
    dst: &mut [u8],
    dst_stride: usize,
    pad_top: usize,
) {
    let dst_w = chroma_w * 3 / 5;
    let blocks_x = chroma_w / 5;
    let blocks_y = (src_h / 2) / 5;
    const Y_SPEC: [(usize, u32, u32); 3] = [(0, 171, 85), (2, 256, 0), (3, 85, 171)];

    let mut strip = [[0u8; 512]; 5];
    let mut heap_strip: Vec<u8> = if chroma_w > 512 {
        vec![0u8; chroma_w * 5]
    } else {
        Vec::new()
    };

    for by in 0..blocks_y {
        let pair_base = by * 5;
        for row_in_blk in 0..5 {
            let s0 = (pair_base + row_in_blk) * 2 * chroma_w;
            let s1 = s0 + chroma_w;
            let target_row: &mut [u8] = if chroma_w <= 512 {
                &mut strip[row_in_blk][..chroma_w]
            } else {
                &mut heap_strip[row_in_blk * chroma_w..(row_in_blk + 1) * chroma_w]
            };
            collapse_pair_swar(&src[s0..s0 + chroma_w], &src[s1..s1 + chroma_w], target_row);
        }
        let dy_base = pad_top + by * 3;
        for (oy, &(y_off, wy0, wy1)) in Y_SPEC.iter().enumerate() {
            let (r0, r1): (&[u8], &[u8]) = if chroma_w <= 512 {
                if wy1 == 0 {
                    (&strip[y_off][..chroma_w], &strip[y_off][..chroma_w])
                } else {
                    (&strip[y_off][..chroma_w], &strip[y_off + 1][..chroma_w])
                }
            } else if wy1 == 0 {
                let s = &heap_strip[y_off * chroma_w..(y_off + 1) * chroma_w];
                (s, s)
            } else {
                (
                    &heap_strip[y_off * chroma_w..(y_off + 1) * chroma_w],
                    &heap_strip[(y_off + 1) * chroma_w..(y_off + 2) * chroma_w],
                )
            };
            let out = &mut dst[(dy_base + oy) * dst_stride..(dy_base + oy) * dst_stride + dst_w];
            for bx in 0..blocks_x {
                let sx = bx * 5;
                let dx = bx * 3;
                let h0 = wy0 * (171 * r0[sx] as u32 + 85 * r0[sx + 1] as u32)
                    + wy1 * (171 * r1[sx] as u32 + 85 * r1[sx + 1] as u32);
                let h1 = (wy0 * r0[sx + 2] as u32 + wy1 * r1[sx + 2] as u32) << 8;
                let h2 = wy0 * (85 * r0[sx + 3] as u32 + 171 * r0[sx + 4] as u32)
                    + wy1 * (85 * r1[sx + 3] as u32 + 171 * r1[sx + 4] as u32);
                out[dx] = ((h0 + 32_768) >> 16) as u8;
                out[dx + 1] = ((h1 + 32_768) >> 16) as u8;
                out[dx + 2] = ((h2 + 32_768) >> 16) as u8;
            }
        }
    }
}

#[inline]
fn collapse_pair_swar(top_row: &[u8], bot_row: &[u8], out: &mut [u8]) {
    let w = out.len();
    let packed = w / 8 * 8;
    for offset in (0..packed).step_by(8) {
        let top = u64::from_ne_bytes(top_row[offset..offset + 8].try_into().unwrap());
        let bot = u64::from_ne_bytes(bot_row[offset..offset + 8].try_into().unwrap());
        let avg = (top | bot) - (((top ^ bot) & 0xfefefefefefefefe) >> 1);
        out[offset..offset + 8].copy_from_slice(&avg.to_ne_bytes());
    }
    for col in packed..w {
        out[col] = (top_row[col] as u16 + bot_row[col] as u16).div_ceil(2) as u8;
    }
}

/// Specialized 5:4 bilinear downsampler (e.g. 640x360 -> 512x288).
/// Bit-exact with `scale_plane_cached`: every 5 source samples map to 4 destination
/// samples with exact 1/8-step weights `(7,1), (5,3), (3,5), (1,7)` and rounding `+32 >> 6`.
fn scale_plane_5_to_4(src: &[u8], dst: &mut [u8], src_w: usize, src_h: usize) {
    let dst_w = src_w * 4 / 5;
    let blocks_x = src_w / 5;
    let blocks_y = src_h / 5;
    const W: [(u32, u32); 4] = [(7, 1), (5, 3), (3, 5), (1, 7)];

    for by in 0..blocks_y {
        let sy_base = by * 5;
        let dy_base = by * 4;
        for (oy, &(wy0, wy1)) in W.iter().enumerate() {
            let r0 = &src[(sy_base + oy) * src_w..(sy_base + oy + 1) * src_w];
            let r1 = &src[(sy_base + oy + 1) * src_w..(sy_base + oy + 2) * src_w];
            let out = &mut dst[(dy_base + oy) * dst_w..(dy_base + oy + 1) * dst_w];
            for bx in 0..blocks_x {
                let sx = bx * 5;
                let dx = bx * 4;
                let (a0, a1, a2, a3, a4) = (
                    r0[sx] as u32,
                    r0[sx + 1] as u32,
                    r0[sx + 2] as u32,
                    r0[sx + 3] as u32,
                    r0[sx + 4] as u32,
                );
                let (b0, b1, b2, b3, b4) = (
                    r1[sx] as u32,
                    r1[sx + 1] as u32,
                    r1[sx + 2] as u32,
                    r1[sx + 3] as u32,
                    r1[sx + 4] as u32,
                );
                let h0 = wy0 * (7 * a0 + a1) + wy1 * (7 * b0 + b1);
                let h1 = wy0 * (5 * a1 + 3 * a2) + wy1 * (5 * b1 + 3 * b2);
                let h2 = wy0 * (3 * a2 + 5 * a3) + wy1 * (3 * b2 + 5 * b3);
                let h3 = wy0 * (a3 + 7 * a4) + wy1 * (b3 + 7 * b4);
                out[dx] = ((h0 + 32) >> 6) as u8;
                out[dx + 1] = ((h1 + 32) >> 6) as u8;
                out[dx + 2] = ((h2 + 32) >> 6) as u8;
                out[dx + 3] = ((h3 + 32) >> 6) as u8;
            }
        }
    }
}

/// Fused I422 -> I420 vertical 2x chroma collapse + 5:4 bilinear downscale.
/// Processes 5 collapsed chroma rows at a time in a tiny L1-resident stack buffer (zero heap alloc).
fn scale_i422_chroma_5_to_4_i420(src: &[u8], dst: &mut [u8], chroma_w: usize, src_h: usize) {
    let dst_w = chroma_w * 4 / 5;
    let blocks_x = chroma_w / 5;
    let i420_h = src_h / 2;
    let blocks_y = i420_h / 5;
    const W: [(u32, u32); 4] = [(7, 1), (5, 3), (3, 5), (1, 7)];

    let mut strip = [[0u8; 512]; 5];
    // For widths > 512 fall back to heap-backed strip (camera is 640 -> chroma_w=320 <= 512).
    let mut heap_strip: Vec<u8> = if chroma_w > 512 {
        vec![0u8; chroma_w * 5]
    } else {
        Vec::new()
    };

    for by in 0..blocks_y {
        let pair_base = by * 5;
        for row_in_blk in 0..5 {
            let s0 = (pair_base + row_in_blk) * 2 * chroma_w;
            let s1 = s0 + chroma_w;
            let target_row: &mut [u8] = if chroma_w <= 512 {
                &mut strip[row_in_blk][..chroma_w]
            } else {
                &mut heap_strip[row_in_blk * chroma_w..(row_in_blk + 1) * chroma_w]
            };
            let packed = chroma_w / 8 * 8;
            for offset in (0..packed).step_by(8) {
                let top = u64::from_ne_bytes(src[s0 + offset..s0 + offset + 8].try_into().unwrap());
                let bottom =
                    u64::from_ne_bytes(src[s1 + offset..s1 + offset + 8].try_into().unwrap());
                let avg = (top | bottom) - (((top ^ bottom) & 0xfefefefefefefefe) >> 1);
                target_row[offset..offset + 8].copy_from_slice(&avg.to_ne_bytes());
            }
            for col in packed..chroma_w {
                target_row[col] = (src[s0 + col] as u16 + src[s1 + col] as u16).div_ceil(2) as u8;
            }
        }
        let dy_base = by * 4;
        for (oy, &(wy0, wy1)) in W.iter().enumerate() {
            let (r0, r1): (&[u8], &[u8]) = if chroma_w <= 512 {
                (&strip[oy][..chroma_w], &strip[oy + 1][..chroma_w])
            } else {
                (
                    &heap_strip[oy * chroma_w..(oy + 1) * chroma_w],
                    &heap_strip[(oy + 1) * chroma_w..(oy + 2) * chroma_w],
                )
            };
            let out = &mut dst[(dy_base + oy) * dst_w..(dy_base + oy + 1) * dst_w];
            for bx in 0..blocks_x {
                let sx = bx * 5;
                let dx = bx * 4;
                let (a0, a1, a2, a3, a4) = (
                    r0[sx] as u32,
                    r0[sx + 1] as u32,
                    r0[sx + 2] as u32,
                    r0[sx + 3] as u32,
                    r0[sx + 4] as u32,
                );
                let (b0, b1, b2, b3, b4) = (
                    r1[sx] as u32,
                    r1[sx + 1] as u32,
                    r1[sx + 2] as u32,
                    r1[sx + 3] as u32,
                    r1[sx + 4] as u32,
                );
                let h0 = wy0 * (7 * a0 + a1) + wy1 * (7 * b0 + b1);
                let h1 = wy0 * (5 * a1 + 3 * a2) + wy1 * (5 * b1 + 3 * b2);
                let h2 = wy0 * (3 * a2 + 5 * a3) + wy1 * (3 * b2 + 5 * b3);
                let h3 = wy0 * (a3 + 7 * a4) + wy1 * (b3 + 7 * b4);
                out[dx] = ((h0 + 32) >> 6) as u8;
                out[dx + 1] = ((h1 + 32) >> 6) as u8;
                out[dx + 2] = ((h2 + 32) >> 6) as u8;
                out[dx + 3] = ((h3 + 32) >> 6) as u8;
            }
        }
    }
}

/// Destination sub-region of an 8-bit plane: a `w x h` window placed at
/// (`x`, `y`) inside a `stride`-wide buffer.
struct PlaneWindow<'a> {
    buf: &'a mut [u8],
    stride: usize,
    w: usize,
    h: usize,
    x: usize,
    y: usize,
}

/// Bilinearly resample a single 8-bit plane (row-major, source stride == width)
/// into the destination window. Pixels outside the window keep whatever the
/// caller prefilled (the letterbox pad). When the window equals the source size
/// the interpolation tables degenerate to an exact copy.
fn scale_plane_cached(
    src: &[u8],
    src_w: usize,
    src_h: usize,
    win: &mut PlaneWindow<'_>,
    x_cache: &mut InterpolationCache,
    y_cache: &mut InterpolationCache,
) {
    if src_w == 0 || src_h == 0 || win.w == 0 || win.h == 0 {
        return;
    }
    if src_w == win.w && src_h == win.h {
        if win.stride == src_w && win.x == 0 {
            let offset = win.y * src_w;
            let len = src_w * src_h;
            win.buf[offset..offset + len].copy_from_slice(&src[..len]);
            return;
        }
        for row in 0..src_h {
            let s = row * src_w;
            let d = (win.y + row) * win.stride + win.x;
            win.buf[d..d + src_w].copy_from_slice(&src[s..s + src_w]);
        }
        return;
    }
    let x_table = x_cache.ensure(src_w as u32, win.w as u32);
    let y_table = y_cache.ensure(src_h as u32, win.h as u32);
    for (dy, y) in y_table.iter().enumerate() {
        let row0 = y.start as usize * src_w;
        let row1 = y.end as usize * src_w;
        let base = (win.y + dy) * win.stride + win.x;
        let iw_y = 256 - y.weight;
        for (dx, x) in x_table.iter().enumerate() {
            let iw_x = 256 - x.weight;
            let value = src[row0 + x.start as usize] as u32 * iw_x * iw_y
                + src[row0 + x.end as usize] as u32 * x.weight * iw_y
                + src[row1 + x.start as usize] as u32 * iw_x * y.weight
                + src[row1 + x.end as usize] as u32 * x.weight * y.weight;
            win.buf[base + dx] = ((value + 32_768) >> 16) as u8;
        }
    }
}

/// Convert I422 into NV12: full-size Y plane followed by interleaved U/V pairs
/// at 2x2 chroma subsampling.
pub fn yuv422p_to_nv12(
    yuv422: &[u8],
    dst: &mut [u8],
    width: i32,
    height: i32,
) -> Result<(), ImageBridgeError> {
    yuv422p_to_yuv420sp(yuv422, dst, width, height, false)
}

/// Convert I422 into NV21: full-size Y plane followed by interleaved V/U pairs
/// at 2x2 chroma subsampling.
pub fn yuv422p_to_nv21(
    yuv422: &[u8],
    dst: &mut [u8],
    width: i32,
    height: i32,
) -> Result<(), ImageBridgeError> {
    yuv422p_to_yuv420sp(yuv422, dst, width, height, true)
}

fn yuv422p_to_yuv420sp(
    yuv422: &[u8],
    dst: &mut [u8],
    width: i32,
    height: i32,
    vu_order: bool,
) -> Result<(), ImageBridgeError> {
    let (w, h) = valid_dimensions(width, height)?;
    let w = w as usize;
    let h = h as usize;
    if (w & 1) != 0 || (h & 1) != 0 {
        return Err(ImageBridgeError::InvalidInput(
            "YUV420 conversion requires even image dimensions",
        ));
    }

    let y_size = w * h;
    let chroma_w = w / 2;
    let src_chroma_size = chroma_w * h;
    let dst_len = y_size + y_size / 2;

    if yuv422.len() < y_size + 2 * src_chroma_size {
        return Err(ImageBridgeError::InvalidInput(
            "YUV input smaller than one I422 frame",
        ));
    }
    if dst.len() < dst_len {
        return Err(ImageBridgeError::InvalidInput(
            "destination tensor buffer is too small",
        ));
    }

    let (src_y, chroma) = yuv422.split_at(y_size);
    let (src_u, src_v) = chroma.split_at(src_chroma_size);
    let (dst_y, dst_uv) = dst.split_at_mut(y_size);
    dst_y.copy_from_slice(src_y);

    for row_pair in 0..h / 2 {
        let src_row0 = row_pair * 2 * chroma_w;
        let src_row1 = src_row0 + chroma_w;
        let dst_row = row_pair * w;
        for col in 0..chroma_w {
            let u = (src_u[src_row0 + col] as u16 + src_u[src_row1 + col] as u16).div_ceil(2) as u8;
            let v = (src_v[src_row0 + col] as u16 + src_v[src_row1 + col] as u16).div_ceil(2) as u8;
            let dst_idx = dst_row + col * 2;
            if vu_order {
                dst_uv[dst_idx] = v;
                dst_uv[dst_idx + 1] = u;
            } else {
                dst_uv[dst_idx] = u;
                dst_uv[dst_idx + 1] = v;
            }
        }
    }
    Ok(())
}

fn downsample_i422_chroma_to_i420(src: &[u8], dst: &mut [u8], chroma_w: usize, h: usize) {
    for row_pair in 0..h / 2 {
        let row0 = row_pair * 2 * chroma_w;
        let row1 = row0 + chroma_w;
        let dst_row = row_pair * chroma_w;
        let packed = chroma_w / 8 * 8;
        for offset in (0..packed).step_by(8) {
            let top = u64::from_ne_bytes(src[row0 + offset..row0 + offset + 8].try_into().unwrap());
            let bottom =
                u64::from_ne_bytes(src[row1 + offset..row1 + offset + 8].try_into().unwrap());
            let average = (top | bottom) - (((top ^ bottom) & 0xfefefefefefefefe) >> 1);
            dst[dst_row + offset..dst_row + offset + 8].copy_from_slice(&average.to_ne_bytes());
        }
        for col in packed..chroma_w {
            dst[dst_row + col] = (src[row0 + col] as u16 + src[row1 + col] as u16).div_ceil(2) as u8;
        }
    }
}

#[cfg(any(not(target_arch = "riscv64"), test))]
#[expect(clippy::too_many_arguments, reason = "The hot path takes independent plane dimensions, strides and buffers") ]
fn yuv422p_to_rgb_planar_scalar(
    y_plane: &[u8],
    u_plane: &[u8],
    v_plane: &[u8],
    r_plane: &mut [u8],
    g_plane: &mut [u8],
    b_plane: &mut [u8],
    w: usize,
    h: usize,
) {
    let chroma_w = w / 2;

    // I422 shares one U/V sample across two horizontal pixels, so compute the
    // chroma contribution once per pair and reuse it for both luma samples.
    for row in 0..h {
        let y_row = row * w;
        let chroma_row = row * chroma_w;
        for pair in 0..chroma_w {
            let chroma_idx = chroma_row + pair;
            let u = u_plane[chroma_idx] as i32 - 128;
            let v = v_plane[chroma_idx] as i32 - 128;
            let r_uv = (91881 * v) >> 16;
            let g_uv = (22554 * u + 46802 * v) >> 16;
            let b_uv = (116130 * u) >> 16;

            let idx0 = y_row + pair * 2;
            let y0 = y_plane[idx0] as i32;
            r_plane[idx0] = clamp_u8(y0 + r_uv);
            g_plane[idx0] = clamp_u8(y0 - g_uv);
            b_plane[idx0] = clamp_u8(y0 + b_uv);

            let idx1 = idx0 + 1;
            let y1 = y_plane[idx1] as i32;
            r_plane[idx1] = clamp_u8(y1 + r_uv);
            g_plane[idx1] = clamp_u8(y1 - g_uv);
            b_plane[idx1] = clamp_u8(y1 + b_uv);
        }
    }
}

/// Convert an I422 frame to RGB and save it as an image (format inferred from
/// the output path extension). Handy for inspecting the raw YUV camera path.
#[cfg(feature = "imaging")]
pub fn save_yuv422p(
    yuv: &[u8],
    width: i32,
    height: i32,
    out_path: &Path,
) -> Result<(), ImageBridgeError> {
    save_rgb_image(&rgb_from_yuv422p(yuv, width, height)?, out_path)
}

#[cfg(feature = "imaging")]
pub(crate) fn rgb_from_yuv422p(
    yuv: &[u8],
    width: i32,
    height: i32,
) -> Result<RgbImage, ImageBridgeError> {
    let (w, h) = valid_dimensions(width, height)?;
    let plane = (w as usize) * (h as usize);
    let mut planar = vec![0u8; plane * 3];
    yuv422p_to_rgb_planar(yuv, &mut planar, width, height)?;

    let mut image = RgbImage::new(w, h);
    for y in 0..h as usize {
        for x in 0..w as usize {
            let idx = y * w as usize + x;
            image.put_pixel(
                x as u32,
                y as u32,
                Rgb([planar[idx], planar[plane + idx], planar[2 * plane + idx]]),
            );
        }
    }
    Ok(image)
}

#[cfg(any(not(target_arch = "riscv64"), test))]
#[inline]
fn clamp_u8(value: i32) -> u8 {
    value.clamp(0, 255) as u8
}

#[cfg(feature = "imaging")]
pub fn draw_detections(
    image: &[u8],
    detections: &[crate::detector::Detection],
    out_path: &Path,
) -> Result<(), ImageBridgeError> {
    if image.is_empty() {
        return Err(ImageBridgeError::InvalidInput("empty image input"));
    }

    let mut rgb = image::load_from_memory(image)
        .map_err(ImageBridgeError::ImageDecode)?
        .into_rgb8();
    for detection in detections {
        draw_detection(&mut rgb, detection);
    }
    save_rgb_image(&rgb, out_path)
}

fn valid_dimensions(width: i32, height: i32) -> Result<(u32, u32), ImageBridgeError> {
    if width <= 0 || height <= 0 {
        return Err(ImageBridgeError::InvalidInput(
            "image dimensions must be positive",
        ));
    }
    Ok((width as u32, height as u32))
}

fn checked_image_len(width: u32, height: u32, channels: usize) -> Result<usize, ImageBridgeError> {
    (width as usize)
        .checked_mul(height as usize)
        .and_then(|pixels| pixels.checked_mul(channels))
        .ok_or(ImageBridgeError::InvalidInput(
            "image dimensions overflow usize",
        ))
}

fn decode_jpeg_rgb_into(jpeg: &[u8], out: &mut Vec<u8>) -> Result<(u32, u32), ImageBridgeError> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let mut decoder = JpegDecoder::new_with_options(ZCursor::new(jpeg), options);
    decoder
        .decode_headers()
        .map_err(ImageBridgeError::JpegDecode)?;
    let info = decoder
        .info()
        .ok_or(ImageBridgeError::InvalidInput("JPEG metadata is missing"))?;
    let output_size = decoder
        .output_buffer_size()
        .ok_or(ImageBridgeError::InvalidInput("JPEG output size overflow"))?;
    out.resize(output_size, 0);
    decoder
        .decode_into(out)
        .map_err(ImageBridgeError::JpegDecode)?;
    Ok((info.width as u32, info.height as u32))
}

#[expect(clippy::too_many_arguments, reason = "The hot path takes independent plane dimensions, strides and buffers") ]
fn resize_pack_rgb_planar(
    src: &[u8],
    src_w: u32,
    src_h: u32,
    dst: &mut [u8],
    dst_w: u32,
    resized_w: u32,
    resized_h: u32,
    channel_size: usize,
    pad_left: u32,
    pad_top: u32,
    x_cache: &mut InterpolationCache,
    y_cache: &mut InterpolationCache,
) {
    if src_w == resized_w && src_h == resized_h {
        pack_rgb_planar_copy(
            src,
            src_w,
            src_h,
            dst,
            dst_w,
            channel_size,
            pad_left,
            pad_top,
        );
        return;
    }

    let x_table = x_cache.ensure(src_w, resized_w);
    let y_table = y_cache.ensure(src_h, resized_h);
    let (r_plane, rest) = dst.split_at_mut(channel_size);
    let (g_plane, b_plane) = rest.split_at_mut(channel_size);

    for (dy, y) in y_table.iter().enumerate() {
        let dst_row = (pad_top as usize + dy) * dst_w as usize + pad_left as usize;
        let src_row0 = y.start as usize * src_w as usize * 3;
        let src_row1 = y.end as usize * src_w as usize * 3;
        for (dx, x) in x_table.iter().enumerate() {
            let dst_idx = dst_row + dx;
            let src00 = src_row0 + x.start as usize * 3;
            let src01 = src_row0 + x.end as usize * 3;
            let src10 = src_row1 + x.start as usize * 3;
            let src11 = src_row1 + x.end as usize * 3;

            r_plane[dst_idx] =
                interpolate_channel(src, src00, src01, src10, src11, x.weight, y.weight, 0);
            g_plane[dst_idx] =
                interpolate_channel(src, src00, src01, src10, src11, x.weight, y.weight, 1);
            b_plane[dst_idx] =
                interpolate_channel(src, src00, src01, src10, src11, x.weight, y.weight, 2);
        }
    }
}

#[expect(clippy::too_many_arguments, reason = "The hot path takes independent plane dimensions, strides and buffers") ]
fn pack_rgb_planar_copy(
    src: &[u8],
    src_w: u32,
    src_h: u32,
    dst: &mut [u8],
    dst_w: u32,
    channel_size: usize,
    pad_left: u32,
    pad_top: u32,
) {
    let src_w = src_w as usize;
    let src_h = src_h as usize;
    let dst_w = dst_w as usize;
    let pad_left = pad_left as usize;
    let pad_top = pad_top as usize;
    let (r_plane, rest) = dst.split_at_mut(channel_size);
    let (g_plane, b_plane) = rest.split_at_mut(channel_size);

    for y in 0..src_h {
        let src_row = y * src_w * 3;
        let dst_row = (pad_top + y) * dst_w + pad_left;
        for x in 0..src_w {
            let src_idx = src_row + x * 3;
            let dst_idx = dst_row + x;
            r_plane[dst_idx] = src[src_idx];
            g_plane[dst_idx] = src[src_idx + 1];
            b_plane[dst_idx] = src[src_idx + 2];
        }
    }
}

#[expect(clippy::too_many_arguments, reason = "The hot path takes independent plane dimensions, strides and buffers") ]
fn clear_letterbox_padding(
    dst: &mut [u8],
    dst_w: u32,
    dst_h: u32,
    resized_w: u32,
    resized_h: u32,
    channel_size: usize,
    pad_left: u32,
    pad_top: u32,
) {
    let dst_w = dst_w as usize;
    let dst_h = dst_h as usize;
    let resized_w = resized_w as usize;
    let resized_h = resized_h as usize;
    let pad_left = pad_left as usize;
    let pad_top = pad_top as usize;
    let pad_bottom = pad_top + resized_h;
    let pad_right = pad_left + resized_w;

    for plane in dst[..channel_size * 3].chunks_exact_mut(channel_size) {
        plane[..pad_top * dst_w].fill(0);
        plane[pad_bottom * dst_w..dst_h * dst_w].fill(0);
        if pad_left == 0 && pad_right == dst_w {
            continue;
        }
        for row in pad_top..pad_bottom {
            let row_start = row * dst_w;
            plane[row_start..row_start + pad_left].fill(0);
            plane[row_start + pad_right..row_start + dst_w].fill(0);
        }
    }
}

#[derive(Default)]
struct InterpolationCache {
    table: Vec<Interpolation>,
    key: Option<(u32, u32)>,
}

impl InterpolationCache {
    fn ensure(&mut self, src_len: u32, dst_len: u32) -> &[Interpolation] {
        if self.key == Some((src_len, dst_len)) {
            return &self.table;
        }

        self.key = Some((src_len, dst_len));
        self.table.clear();
        self.table.reserve(dst_len as usize);
        let scale = src_len as f64 / dst_len as f64;
        let last = src_len - 1;
        self.table.extend((0..dst_len).map(|dst| {
            let src = (dst as f64 + 0.5) * scale - 0.5;
            if src <= 0.0 {
                return Interpolation {
                    start: 0,
                    end: 0,
                    weight: 0,
                };
            }
            let start = src.floor() as u32;
            if start >= last {
                return Interpolation {
                    start: last,
                    end: last,
                    weight: 0,
                };
            }
            Interpolation {
                start,
                end: start + 1,
                weight: ((src - start as f64) * 256.0).round() as u32,
            }
        }));
        &self.table
    }
}

#[derive(Clone, Copy)]
struct Interpolation {
    start: u32,
    end: u32,
    weight: u32,
}

#[expect(clippy::too_many_arguments, reason = "The hot path takes independent plane dimensions, strides and buffers") ]
fn interpolate_channel(
    src: &[u8],
    src00: usize,
    src01: usize,
    src10: usize,
    src11: usize,
    wx: u32,
    wy: u32,
    channel: usize,
) -> u8 {
    let iw_x = 256 - wx;
    let iw_y = 256 - wy;
    let value = src[src00 + channel] as u32 * iw_x * iw_y
        + src[src01 + channel] as u32 * wx * iw_y
        + src[src10 + channel] as u32 * iw_x * wy
        + src[src11 + channel] as u32 * wx * wy;
    ((value + 32_768) >> 16) as u8
}

#[cfg(feature = "imaging")]
fn draw_detection(image: &mut RgbImage, detection: &crate::detector::Detection) {
    let cx = detection.bbox.x;
    let cy = detection.bbox.y;
    let w = detection.bbox.w;
    let h = detection.bbox.h;
    let x1 = (cx - w / 2.0) as i32;
    let y1 = (cy - h / 2.0) as i32;
    let x2 = (cx + w / 2.0) as i32;
    let y2 = (cy + h / 2.0) as i32;

    let color = if detection.cls == 1 { Rgb([255, 156, 0]) } else { Rgb([0, 255, 0]) };
    draw_hollow_rect(image, x1, y1, x2, y2, color, 2);

    let label = format!("{} {:.2}", detection.cls, detection.score);
    let (text_w, text_h) = text_size(&label, 2);
    let label_top = (y1 - text_h as i32 - 2).max(0);
    draw_filled_rect(
        image,
        x1,
        label_top,
        x1 + text_w as i32 + 2,
        label_top + text_h as i32 + 2,
        color,
    );
    draw_text(image, x1 + 1, label_top + 1, &label, Rgb([0, 0, 0]), 2);
}

#[cfg(feature = "imaging")]
fn draw_hollow_rect(
    image: &mut RgbImage,
    x1: i32,
    y1: i32,
    x2: i32,
    y2: i32,
    color: Rgb<u8>,
    thickness: i32,
) {
    if x1 > x2 || y1 > y2 || thickness <= 0 {
        return;
    }
    for offset in 0..thickness {
        draw_horizontal_line(image, x1, x2, y1 + offset, color);
        draw_horizontal_line(image, x1, x2, y2 - offset, color);
        draw_vertical_line(image, x1 + offset, y1, y2, color);
        draw_vertical_line(image, x2 - offset, y1, y2, color);
    }
}

#[cfg(feature = "imaging")]
fn draw_horizontal_line(image: &mut RgbImage, x1: i32, x2: i32, y: i32, color: Rgb<u8>) {
    if y < 0 || y >= image.height() as i32 {
        return;
    }
    let start = x1.max(0) as u32;
    let end = x2.min(image.width() as i32 - 1);
    if end < start as i32 {
        return;
    }
    for x in start..=end as u32 {
        image.put_pixel(x, y as u32, color);
    }
}

#[cfg(feature = "imaging")]
fn draw_vertical_line(image: &mut RgbImage, x: i32, y1: i32, y2: i32, color: Rgb<u8>) {
    if x < 0 || x >= image.width() as i32 {
        return;
    }
    let start = y1.max(0) as u32;
    let end = y2.min(image.height() as i32 - 1);
    if end < start as i32 {
        return;
    }
    for y in start..=end as u32 {
        image.put_pixel(x as u32, y, color);
    }
}

#[cfg(feature = "imaging")]
fn draw_filled_rect(image: &mut RgbImage, x1: i32, y1: i32, x2: i32, y2: i32, color: Rgb<u8>) {
    let x_start = x1.max(0) as u32;
    let y_start = y1.max(0) as u32;
    let x_end = x2.min(image.width() as i32 - 1);
    let y_end = y2.min(image.height() as i32 - 1);
    if x_end < x_start as i32 || y_end < y_start as i32 {
        return;
    }
    for y in y_start..=y_end as u32 {
        for x in x_start..=x_end as u32 {
            image.put_pixel(x, y, color);
        }
    }
}

#[cfg(feature = "imaging")]
fn text_size(text: &str, scale: i32) -> (u32, u32) {
    let glyph_width = (FONT_WIDTH + 1) * scale;
    let width = text.chars().count() as i32 * glyph_width;
    ((width.max(0)) as u32, (FONT_HEIGHT * scale) as u32)
}

#[cfg(feature = "imaging")]
fn draw_text(image: &mut RgbImage, x: i32, y: i32, text: &str, color: Rgb<u8>, scale: i32) {
    let mut cursor_x = x;
    for ch in text.chars() {
        draw_glyph(image, cursor_x, y, ch, color, scale);
        cursor_x += (FONT_WIDTH + 1) * scale;
    }
}

#[cfg(feature = "imaging")]
fn draw_glyph(image: &mut RgbImage, x: i32, y: i32, ch: char, color: Rgb<u8>, scale: i32) {
    let glyph = glyph_rows(ch);
    for (row_idx, row) in glyph.iter().enumerate() {
        for col in 0..FONT_WIDTH {
            if row & (1 << (FONT_WIDTH - 1 - col)) == 0 {
                continue;
            }
            let px = x + col * scale;
            let py = y + row_idx as i32 * scale;
            draw_filled_rect(image, px, py, px + scale - 1, py + scale - 1, color);
        }
    }
}

#[cfg(feature = "imaging")]
fn glyph_rows(ch: char) -> [u8; FONT_HEIGHT as usize] {
    match ch {
        '0' => [
            0b11111, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b11111,
        ],
        '1' => [
            0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        '2' => [
            0b11110, 0b00001, 0b00001, 0b11110, 0b10000, 0b10000, 0b11111,
        ],
        '3' => [
            0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        '4' => [
            0b10010, 0b10010, 0b10010, 0b11111, 0b00010, 0b00010, 0b00010,
        ],
        '5' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b00001, 0b00001, 0b11110,
        ],
        '6' => [
            0b01111, 0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110,
        ],
        '7' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000,
        ],
        '8' => [
            0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110,
        ],
        '9' => [
            0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00001, 0b11110,
        ],
        '-' => [
            0b00000, 0b00000, 0b00000, 0b11110, 0b00000, 0b00000, 0b00000,
        ],
        '.' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100,
        ],
        ' ' => [0; FONT_HEIGHT as usize],
        _ => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b00100, 0b00000, 0b00100,
        ],
    }
}

#[cfg(feature = "imaging")]
fn save_rgb_image(image: &RgbImage, out_path: &Path) -> Result<(), ImageBridgeError> {
    let format = ImageFormat::from_path(out_path).map_err(ImageBridgeError::Save)?;
    if format == ImageFormat::Jpeg {
        let file = File::create(out_path).map_err(ImageBridgeError::Io)?;
        let mut output = std::io::BufWriter::with_capacity(32768, file);
        JpegEncoder::new_with_quality(&mut output, 95)
            .encode(
                image.as_raw(),
                image.width(),
                image.height(),
                ExtendedColorType::Rgb8,
            )
            .map_err(ImageBridgeError::Save)?;
        return std::io::Write::flush(&mut output).map_err(ImageBridgeError::Io);
    }
    DynamicImage::ImageRgb8(image.clone())
        .save_with_format(out_path, format)
        .map_err(ImageBridgeError::Save)
}

fn elapsed_us(start: Instant) -> i64 {
    start.elapsed().as_micros() as i64
}

#[cfg(feature = "imaging")]
const FONT_WIDTH: i32 = 5;
#[cfg(feature = "imaging")]
const FONT_HEIGHT: i32 = 7;

#[cfg(test)]
mod tests {
    #[cfg(feature = "imaging")]
    use super::{draw_detection, text_size};
    use super::{
        pack_rgb_planar_copy, yuv422p_to_nv12, yuv422p_to_nv21, yuv422p_to_yuv420p,
        yuv422p_to_yuv420p_scaled, ImagePreprocessor,
    };
    use crate::detector::{Box2d, Detection};
    #[cfg(feature = "imaging")]
    use image::codecs::jpeg::JpegEncoder;
    #[cfg(feature = "imaging")]
    use image::{ExtendedColorType, Rgb, RgbImage};

    #[test]
    fn i422_rgb_matches_reference_for_short_and_partial_vectors() {
        for pairs in [1, 3, 15, 16, 17, 31, 32, 33, 319, 320, 321, 65536] {
            let mut src = vec![0u8; 4 * pairs];
            for i in 0..pairs {
                src[i * 2] = (i * 127) as u8;
                src[i * 2 + 1] = (i * 71 + 255) as u8;
                src[2 * pairs + i] = i as u8;
                src[3 * pairs + i] = (i / 256) as u8;
            }
            let mut expected = vec![0x55; 6 * pairs + 2];
            let (r, gb) = expected[1..].split_at_mut(2 * pairs);
            let (g, b) = gb.split_at_mut(2 * pairs);
            super::yuv422p_to_rgb_planar_scalar(
                &src[..2 * pairs], &src[2 * pairs..3 * pairs], &src[3 * pairs..],
                r, g, b, 2 * pairs, 1,
            );
            let mut got = vec![0x55; expected.len()];
            super::yuv422p_to_rgb_planar(&src, &mut got[1..], (2 * pairs) as i32, 1).unwrap();
            assert_eq!(got, expected, "pairs={pairs}");
        }
    }

    #[test]
    fn race_384_planes_match_generic_scaler() {
        use super::{downsample_i422_chroma_to_i420, scale_i422_chroma_5_to_3_i420_strided,
            scale_plane_5_to_3_strided, scale_plane_cached, InterpolationCache, PlaneWindow};
        use std::{hint::black_box, time::Instant};
        let mut seed = 617u32;
        for (plane, width, stride, padding) in [("Y", 640, 384, 4), ("U", 320, 192, 2), ("V", 320, 192, 2)] {
            let src: Vec<u8> = (0..width * 360).map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as u8
            }).collect();
            let chroma = plane != "Y";
            let height = if chroma { 180 } else { 360 };
            let reduced;
            let input = if chroma {
                let mut tmp = vec![0; width * height];
                downsample_i422_chroma_to_i420(&src, &mut tmp, width, 360);
                reduced = tmp;
                &reduced
            } else {
                &src
            };
            let mut reference = vec![0xA5; stride * (height * 3 / 5 + 2 * padding)];
            let mut actual = reference.clone();
            scale_plane_cached(input, width, height,
                &mut PlaneWindow { buf: &mut reference, stride, w: stride, h: height * 3 / 5, x: 0, y: padding },
                &mut InterpolationCache::default(), &mut InterpolationCache::default());
            let mut times = Vec::new();
            for _ in 0..32 {
                let start = Instant::now();
                if chroma {
                    scale_i422_chroma_5_to_3_i420_strided(black_box(&src), width, 360, black_box(&mut actual), stride, padding);
                } else {
                    scale_plane_5_to_3_strided(black_box(&src), width, 360, black_box(&mut actual), stride, padding);
                }
                times.push(start.elapsed().as_micros());
            }
            assert_eq!(actual.iter().zip(&reference).position(|(got, want)| got != want), None, "{plane}");
            times.sort_unstable();
            eprintln!("plane={plane} median_us={} p95_us={}", times[15], times[30]);
        }
    }

    #[test]
    fn packed_chroma_matches_every_byte_pair_and_tail() {
        for top in 0..=255u8 {
            let mut rows = vec![top; 257];
            rows.extend((0..=255u8).chain([17]));
            let mut result = [0; 257];
            super::downsample_i422_chroma_to_i420(&rows, &mut result, 257, 2);
            for (index, &sample) in result.iter().enumerate() {
                assert_eq!(
                    sample,
                    (u16::from(top) + u16::from(rows[257 + index])).div_ceil(2) as u8
                );
            }
        }
    }

    #[cfg(feature = "imaging")]
    #[test]
    fn offline_red_png_matches_live_i422_for_every_model_format() {
        use crate::tpu::ModelInputFormat::*;
        let image = RgbImage::from_pixel(4, 2, Rgb([255, 0, 0]));
        let mut encoded = std::io::Cursor::new(Vec::new());
        image
            .write_to(&mut encoded, image::ImageFormat::Png)
            .unwrap();
        let mut frame = vec![77; 8];
        frame.extend([85; 4]);
        frame.extend([255; 4]);
        for format in [Yuv420Planar, YuvNv12, YuvNv21, RgbPlanar] {
            let mut offline = vec![123; format.buffer_len(4, 6).unwrap()];
            let mut live = offline.clone();
            assert_eq!(
                ImagePreprocessor::new()
                    .image_to_tensor(encoded.get_ref(), &mut offline, (4, 6), format)
                    .unwrap(),
                (4, 2)
            );
            super::prepare_i422(&frame, &mut live, (4, 2), (4, 6), format).unwrap();
            assert_eq!(offline, live);
            if format == Yuv420Planar {
                assert_eq!(&live[..8], &[0; 8]);
                assert_eq!(&live[8..16], &[77; 8]);
                assert_eq!(&live[24..30], &[128, 128, 85, 85, 128, 128]);
                assert_eq!(&live[30..], &[128, 128, 255, 255, 128, 128]);
            }
        }
    }
    #[test]
    fn rounded_letterbox_inverse_recovers_original_box() {
        let mut detections = [Detection {
            bbox: Box2d {
                x: 4.0,
                y: 4.0,
                w: 4.0,
                h: 2.0,
            },
            ..Default::default()
        }];
        crate::detector::correct_yolo_boxes(&mut detections, 6, 10, 8, 8);
        let bbox = detections[0].bbox;
        assert_eq!((bbox.x, bbox.y, bbox.w, bbox.h), (5., 3., 5., 3.));
    }

    #[cfg(feature = "imaging")]
    #[test]
    fn letterboxes_and_packs_rgb_planes() {
        let jpeg = encode_test_jpeg(4, 2, |x, y| Rgb([x as u8 * 40, y as u8 * 70, 200]));
        let mut dst = vec![255; 6 * 6 * 3];
        let mut preprocessor = ImagePreprocessor::new();
        let timing = preprocessor
            .mjpeg_to_rgb_planar(&jpeg, &mut dst, 6, 6)
            .unwrap();

        assert_eq!(timing.src_w, 4);
        assert_eq!(timing.src_h, 2);

        let plane = 6 * 6;
        assert_eq!(dst[0], 0);
        assert_eq!(dst[plane], 0);
        assert_eq!(dst[plane * 2], 0);
        assert!(dst[2 * 6 + 3] > 0);
        assert!(dst[plane + 2 * 6 + 3] > 0);
        assert!(dst[plane * 2 + 2 * 6 + 3] > 0);
    }

    #[test]
    fn identity_path_packs_without_interpolation() {
        let src = [10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120];
        let mut dst = vec![255; 4 * 4 * 3];
        let channel_size = 4 * 4;

        pack_rgb_planar_copy(&src, 2, 2, &mut dst, 4, channel_size, 1, 1);

        assert_eq!(dst[5], 10);
        assert_eq!(dst[6], 40);
        assert_eq!(dst[9], 70);
        assert_eq!(dst[10], 100);
        assert_eq!(dst[channel_size + 5], 20);
        assert_eq!(dst[channel_size + 6], 50);
        assert_eq!(dst[channel_size * 2 + 5], 30);
        assert_eq!(dst[channel_size * 2 + 10], 120);
    }

    #[cfg(feature = "imaging")]
    #[test]
    fn rejects_small_destination_buffer() {
        let jpeg = encode_test_jpeg(1, 1, |_, _| Rgb([255, 0, 0]));
        let mut dst = vec![0; 2];
        let mut preprocessor = ImagePreprocessor::new();
        assert!(preprocessor
            .mjpeg_to_rgb_planar(&jpeg, &mut dst, 1, 1)
            .is_err());
    }

    #[cfg(feature = "imaging")]
    #[test]
    fn draws_green_detection_box_and_label_background() {
        let mut image = RgbImage::from_pixel(20, 20, Rgb([0, 0, 0]));
        let detection = Detection {
            bbox: Box2d {
                x: 10.0,
                y: 10.0,
                w: 8.0,
                h: 8.0,
            },
            cls: 0,
            score: 0.9,
            batch_idx: 0,
        };

        draw_detection(&mut image, &detection);

        assert_eq!(*image.get_pixel(6, 6), Rgb([0, 255, 0]));
        assert_eq!(*image.get_pixel(6, 0), Rgb([0, 255, 0]));
        assert!(text_size("0 0.90", 2).0 > 0);
    }

    #[test]
    fn converts_i422_to_yuv420_layouts() {
        let y = [1, 2, 3, 4, 5, 6, 7, 8];
        let u = [10, 20, 30, 40];
        let v = [50, 60, 70, 80];
        let mut src = Vec::new();
        src.extend_from_slice(&y);
        src.extend_from_slice(&u);
        src.extend_from_slice(&v);

        let mut i420 = vec![0; 12];
        yuv422p_to_yuv420p(&src, &mut i420, 4, 2).unwrap();
        assert_eq!(&i420, &[1, 2, 3, 4, 5, 6, 7, 8, 20, 30, 60, 70]);

        let mut nv12 = vec![0; 12];
        yuv422p_to_nv12(&src, &mut nv12, 4, 2).unwrap();
        assert_eq!(&nv12, &[1, 2, 3, 4, 5, 6, 7, 8, 20, 60, 30, 70]);

        let mut nv21 = vec![0; 12];
        yuv422p_to_nv21(&src, &mut nv21, 4, 2).unwrap();
        assert_eq!(&nv21, &[1, 2, 3, 4, 5, 6, 7, 8, 60, 20, 70, 30]);
    }

    #[test]
    fn scaled_identity_matches_plain_repack() {
        // A camera captured exactly at the model input size must be byte-for-byte
        // identical to the plain repack, so the 640x480 path stays unchanged.
        let y = [1, 2, 3, 4, 5, 6, 7, 8];
        let u = [10, 20, 30, 40];
        let v = [50, 60, 70, 80];
        let mut src = Vec::new();
        src.extend_from_slice(&y);
        src.extend_from_slice(&u);
        src.extend_from_slice(&v);

        let mut plain = vec![0; 12];
        yuv422p_to_yuv420p(&src, &mut plain, 4, 2).unwrap();

        let mut scaled = vec![0; 12];
        yuv422p_to_yuv420p_scaled(&src, &mut scaled, 4, 2, 4, 2).unwrap();

        assert_eq!(scaled, plain);
    }

    #[test]
    fn scaling_smaller_capture_letterboxes_into_tensor() {
        // Reproduces camera B: a 4x2 (16:9-like) I422 capture fed to a 4x4 (4:3)
        // I420 tensor. The result must be an aspect-preserving letterbox, not a
        // stretch: uniform scale 1.0 keeps the frame 4x2 and pads one luma row on
        // top and bottom (Y=0), with chroma padded to neutral 128. This matches the
        // pad_top=1 the post-processing reconstructs in correct_yolo_boxes.
        let y = [1, 2, 3, 4, 5, 6, 7, 8];
        let u = [10, 20, 30, 40];
        let v = [50, 60, 70, 80];
        let mut src = Vec::new();
        src.extend_from_slice(&y);
        src.extend_from_slice(&u);
        src.extend_from_slice(&v);

        let mut dst = vec![255; 4 * 4 + 2 * (4 / 2) * (4 / 2)];
        yuv422p_to_yuv420p_scaled(&src, &mut dst, 4, 2, 4, 4).unwrap();

        // Y plane 4x4: blank top/bottom rows, untouched frame in the middle two.
        // U/V chroma planes 2x2: averaged row kept, padded row set to 128.
        let expected = [
            0, 0, 0, 0, // luma pad row
            1, 2, 3, 4, // scaled source row 0 (scale 1.0 => copy)
            5, 6, 7, 8, // scaled source row 1
            0, 0, 0, 0, // luma pad row
            20, 30, 128, 128, // U: avg(10,30), avg(20,40), pad
            60, 70, 128, 128, // V: avg(50,70), avg(60,80), pad
        ];
        assert_eq!(&dst[..], &expected[..]);
    }

    #[test]
    fn vertical_pad_blit_lands_each_row_verbatim() {
        // Guards the identity-window blit: same width, shorter height means a
        // centered vertical letterbox with zero horizontal resampling. Each source
        // luma row must be copied verbatim to (pad_top + row), and the pad rows to
        // 0. Distinct per-row markers catch any row-order or pad_top offset error
        // that a symmetric small fixture could hide.
        let (sw, sh, dw, dh) = (6usize, 4usize, 6usize, 8usize);
        let mut src = vec![0u8; sw * sh + 2 * (sw / 2) * sh];
        for r in 0..sh {
            for c in 0..sw {
                src[r * sw + c] = (r as u8 + 1) * 10 + c as u8; // row-dominant markers
            }
        }

        let mut dst = vec![0xEE; dw * dh + 2 * (dw / 2) * (dh / 2)];
        yuv422p_to_yuv420p_scaled(&src, &mut dst, sw as i32, sh as i32, dw as i32, dh as i32)
            .unwrap();

        let pad_top = (dh - sh) / 2; // 2 luma rows
        for r in 0..dh {
            for c in 0..dw {
                let got = dst[r * dw + c];
                if r < pad_top || r >= pad_top + sh {
                    assert_eq!(got, 0, "pad luma row {r}");
                } else {
                    let sr = r - pad_top;
                    assert_eq!(got, src[sr * sw + c], "copied row {r} col {c}");
                }
            }
        }
    }

    #[test]
    fn plain_repack_rejects_undersized_capture_for_model_dims() {
        // Documents the original failure: interpreting a 4x2 buffer as a 4x4 I422
        // frame needs 32 bytes but only 16 exist, so the non-scaling repack errors.
        let src = vec![0u8; 4 * 2 + 2 * (4 / 2) * 2];
        let mut dst = vec![0; 4 * 4 + 2 * (4 / 2) * (4 / 2)];
        assert!(yuv422p_to_yuv420p(&src, &mut dst, 4, 4).is_err());
    }

    #[test]
    fn five_to_four_fast_path_matches_generic_bilinear_bit_for_bit() {
        use super::{
            downsample_i422_chroma_to_i420, scale_plane_cached, InterpolationCache, PlaneWindow,
        };
        let (sw, sh, dw, dh) = (640usize, 360usize, 512usize, 288usize);
        let src_y = sw * sh;
        let src_c = (sw / 2) * sh;
        let mut src = vec![0u8; src_y + 2 * src_c];
        let mut state = 0x9e37_79b9u32;
        for byte in &mut src {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            *byte = (state >> 24) as u8;
        }

        let dst_len = dw * dh + 2 * (dw / 2) * (dh / 2);
        let mut fast = vec![0xAA; dst_len];
        yuv422p_to_yuv420p_scaled(&src, &mut fast, sw as i32, sh as i32, dw as i32, dh as i32)
            .unwrap();

        // Generic reference using scale_plane_cached + downsample_i422_chroma_to_i420.
        let mut reference = vec![0x55; dst_len];
        let (s_y, s_rest) = src.split_at(src_y);
        let (s_u, s_v) = s_rest.split_at(src_c);
        let (d_y, d_rest) = reference.split_at_mut(dw * dh);
        let (d_u, d_v) = d_rest.split_at_mut((dw / 2) * (dh / 2));
        let mut xc = InterpolationCache::default();
        let mut yc = InterpolationCache::default();
        scale_plane_cached(
            s_y,
            sw,
            sh,
            &mut PlaneWindow {
                buf: d_y,
                stride: dw,
                w: dw,
                h: dh,
                x: 0,
                y: 0,
            },
            &mut xc,
            &mut yc,
        );
        let mut tmp_u = vec![0u8; (sw / 2) * (sh / 2)];
        let mut tmp_v = vec![0u8; (sw / 2) * (sh / 2)];
        downsample_i422_chroma_to_i420(s_u, &mut tmp_u, sw / 2, sh);
        downsample_i422_chroma_to_i420(s_v, &mut tmp_v, sw / 2, sh);
        let mut cxc = InterpolationCache::default();
        let mut cyc = InterpolationCache::default();
        scale_plane_cached(
            &tmp_u,
            sw / 2,
            sh / 2,
            &mut PlaneWindow {
                buf: d_u,
                stride: dw / 2,
                w: dw / 2,
                h: dh / 2,
                x: 0,
                y: 0,
            },
            &mut cxc,
            &mut cyc,
        );
        scale_plane_cached(
            &tmp_v,
            sw / 2,
            sh / 2,
            &mut PlaneWindow {
                buf: d_v,
                stride: dw / 2,
                w: dw / 2,
                h: dh / 2,
                x: 0,
                y: 0,
            },
            &mut cxc,
            &mut cyc,
        );
        assert_eq!(fast, reference, "5:4 kernel must be bit-exact with generic bilinear");
    }

    #[test]
    fn cached_i422_preprocess_preserves_static_pad_and_matches_uncached() {
        use super::prepare_i422;
        let (sw, sh, dw, dh) = (640i32, 360i32, 640i32, 480i32);
        let src_len = (sw * sh * 2) as usize;
        let dst_len = (dw * dh * 3 / 2) as usize;
        let frame1: Vec<u8> = (0..src_len).map(|i| (i * 13 % 251) as u8).collect();
        let frame2: Vec<u8> = (0..src_len).map(|i| ((i * 29 + 7) % 251) as u8).collect();

        let mut pre = ImagePreprocessor::new();
        let mut cached = vec![0x77; dst_len];
        let mut uncached = vec![0x77; dst_len];

        pre.prepare_i422_cached(
            &frame1,
            &mut cached,
            (sw, sh),
            (dw, dh),
            crate::tpu::ModelInputFormat::Yuv420Planar,
        )
        .unwrap();
        prepare_i422(
            &frame1,
            &mut uncached,
            (sw, sh),
            (dw, dh),
            crate::tpu::ModelInputFormat::Yuv420Planar,
        )
        .unwrap();
        assert_eq!(cached, uncached);

        // Second frame skips static letterbox fill; output must still match uncached byte-for-byte.
        pre.prepare_i422_cached(
            &frame2,
            &mut cached,
            (sw, sh),
            (dw, dh),
            crate::tpu::ModelInputFormat::Yuv420Planar,
        )
        .unwrap();
        prepare_i422(
            &frame2,
            &mut uncached,
            (sw, sh),
            (dw, dh),
            crate::tpu::ModelInputFormat::Yuv420Planar,
        )
        .unwrap();
        assert_eq!(cached, uncached);
    }

    #[test]
    fn two_to_one_and_five_to_three_kernels_are_bit_exact_including_cv181x_alignment() {
        use super::{
            downsample_i422_chroma_to_i420, scale_plane_cached, window, InterpolationCache,
            PlaneWindow, Yuv420Layout,
        };
        let (sw, sh) = (640usize, 360usize);
        let src_y = sw * sh;
        let src_c = (sw / 2) * sh;
        let mut src = vec![0u8; src_y + 2 * src_c];
        let mut state = 0x517c_c1b7u32;
        for byte in &mut src {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            *byte = (state >> 24) as u8;
        }
        let (s_y, s_rest) = src.split_at(src_y);
        let (s_u, s_v) = s_rest.split_at(src_c);
        let mut tmp_u = vec![0u8; (sw / 2) * (sh / 2)];
        let mut tmp_v = vec![0u8; (sw / 2) * (sh / 2)];
        downsample_i422_chroma_to_i420(s_u, &mut tmp_u, sw / 2, sh);
        downsample_i422_chroma_to_i420(s_v, &mut tmp_v, sw / 2, sh);

        for (dw, dh, aligned) in [(320usize, 192usize, false), (320, 192, true), (384, 224, true)] {
            let layout = Yuv420Layout::for_tensor(dw, dh, aligned);
            let mut fast = vec![0xAA; layout.total_bytes];
            let mut pre = ImagePreprocessor::new();
            pre.prepare_i422_cached_aligned(
                &src,
                &mut fast,
                (sw as i32, sh as i32),
                (dw as i32, dh as i32),
                crate::tpu::ModelInputFormat::Yuv420Planar,
                aligned,
            )
            .unwrap();

            let (rw, rh, pl, pt) = window(sw, sh, dw, dh);
            let mut reference = vec![0x00; layout.total_bytes];
            reference[layout.u_offset..].fill(128);
            let (dy, rest) = reference.split_at_mut(layout.u_offset);
            let (du, dv_full) = rest.split_at_mut(layout.v_offset - layout.u_offset);
            let dv = &mut dv_full[..layout.total_bytes - layout.v_offset];
            let mut xc = InterpolationCache::default();
            let mut yc = InterpolationCache::default();
            scale_plane_cached(
                s_y,
                sw,
                sh,
                &mut PlaneWindow { buf: dy, stride: layout.y_stride, w: rw, h: rh, x: pl, y: pt },
                &mut xc,
                &mut yc,
            );
            let mut cxc = InterpolationCache::default();
            let mut cyc = InterpolationCache::default();
            scale_plane_cached(
                &tmp_u,
                sw / 2,
                sh / 2,
                &mut PlaneWindow { buf: du, stride: layout.uv_stride, w: rw / 2, h: rh / 2, x: pl / 2, y: pt / 2 },
                &mut cxc,
                &mut cyc,
            );
            scale_plane_cached(
                &tmp_v,
                sw / 2,
                sh / 2,
                &mut PlaneWindow { buf: dv, stride: layout.uv_stride, w: rw / 2, h: rh / 2, x: pl / 2, y: pt / 2 },
                &mut cxc,
                &mut cyc,
            );
            assert_eq!(fast, reference, "mismatch for {dw}x{dh} aligned={aligned}");
        }
    }

    #[cfg(feature = "imaging")]
    fn encode_test_jpeg(width: u32, height: u32, pixel: impl Fn(u32, u32) -> Rgb<u8>) -> Vec<u8> {
        let mut image = RgbImage::new(width, height);
        for y in 0..height {
            for x in 0..width {
                image.put_pixel(x, y, pixel(x, y));
            }
        }
        let mut out = Vec::new();
        JpegEncoder::new_with_quality(&mut out, 100)
            .encode(image.as_raw(), width, height, ExtendedColorType::Rgb8)
            .unwrap();
        out
    }
}
