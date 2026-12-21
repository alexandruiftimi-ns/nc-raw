//! nc-raw: decode one camera RAW file to 8-bit sRGB and write it to stdout.
//!
//! Usage: `nc-raw <file>`
//! Output: the 4 bytes `NCRW`, width and height as little-endian u32, then width*height*3 bytes of RGB8,
//! rows top to bottom in sensor orientation (the caller applies the EXIF orientation).
//! `nc-raw <file> <x>,<y>,<w>,<h>` sends a part of the picture first: `NCRP`, the whole width and height, then x, y, w and h
//! of the part (all zero if this file can't be done in parts) as u32, the brightness of the whole picture (0 to 1) as
//! f32, the part's RGB8, and after that the whole picture as above.
//! `nc-raw --wb` reads file names from stdin, one a line, and answers each with the camera's white balance as `<kelvin> <tint>`,
//! or `-` if it can't be told.
//! Errors go to stderr with exit code 1. The file is only opened for reading.
//!
//! This is a separate program so that rawler (LGPL-2.1) is not linked into North Cull itself.
use rawler::imgop::develop::{Intermediate, ProcessingStep::*, RawDevelop};
use rawler::imgop::{sensor::SensorType, Dim2, Point, Rect};
use rawler::rawimage::RawPhotometricInterpretation;
use rawler::{RawImage, RawImageData};
use rayon::prelude::*;
use std::io::Write;
mod wb;

/// The sRGB curve as a table: linear light in 65,536 steps to 8 bits.
fn curve() -> Vec<u8> {
    (0..=65535u32).map(|i| { let v = i as f32 / 65535.0; let s = if v <= 0.00304 { v * 12.92 } else { v.powf(1.0 / 2.4) * 1.055 - 0.055 }; (s * 255.0).round().clamp(0.0, 255.0) as u8 }).collect()
}

/// Everything but the last step: rawler does the sRGB curve on one core, which took as long as all the rest.
const STEPS: [rawler::imgop::develop::ProcessingStep; 7] = [Rescale, Demosaic, FujiRotate, CropActiveArea, WhiteBalance, Calibrate, CropDefault];

/// Develop to 8-bit RGB: width, height, pixels.
fn develop(raw: &RawImage, curve: &[u8]) -> Result<(u32, u32, Vec<u8>), String> {
    let img = RawDevelop::new_with(&STEPS).develop_intermediate(raw).map_err(|e| format!("develop: {e}"))?;
    let (w, h) = (img.dim().w as u32, img.dim().h as u32);
    let to8 = |v: f32| curve[((v * 65535.0) as usize).min(65535)]; // below zero and not-a-number become 0
    let mut rgb = vec![0u8; w as usize * h as usize * 3];
    match &img {
        Intermediate::ThreeColor(p) => rgb.par_chunks_mut(3 * 4096).zip(p.data.par_chunks(4096)).for_each(|(out, px)| {
            for (o, p) in out.chunks_exact_mut(3).zip(px) { for k in 0..3 { o[k] = to8(p[k]); } }
        }),
        Intermediate::Monochrome(p) => rgb.par_chunks_mut(3 * 4096).zip(p.data.par_chunks(4096)).for_each(|(out, px)| {
            for (o, p) in out.chunks_exact_mut(3).zip(px) { o.fill(to8(*p)); }
        }),
        Intermediate::FourColor(_) => return Err("develop: no image".into()), // the Calibrate step has made these three colours
    }
    Ok((w, h, rgb))
}

/// The same photo with other sensor pixels: `pick` gives the source position of each new one.
fn remake(raw: &RawImage, w: usize, h: usize, crop: Option<Rect>, pick: impl Fn(usize, usize) -> usize + Sync) -> RawImage {
    fn take<T: Copy + Default + Send + Sync>(d: &[T], w: usize, h: usize, pick: impl Fn(usize, usize) -> usize + Sync) -> Vec<T> {
        let mut out = vec![T::default(); w * h];
        out.par_chunks_mut(w).enumerate().for_each(|(y, row)| for (x, v) in row.iter_mut().enumerate() { *v = d[pick(x, y)]; });
        out
    }
    let data = match &raw.data { RawImageData::Integer(d) => RawImageData::Integer(take(d, w, h, pick)), RawImageData::Float(d) => RawImageData::Float(take(d, w, h, pick)) };
    RawImage { camera: raw.camera.clone(), make: raw.make.clone(), model: raw.model.clone(), clean_make: raw.clean_make.clone(), clean_model: raw.clean_model.clone(),
        width: w, height: h, cpp: 1, bps: raw.bps, wb_coeffs: raw.wb_coeffs, whitelevel: raw.whitelevel.clone(), blacklevel: raw.blacklevel.clone(), xyz_to_cam: raw.xyz_to_cam,
        photometric: raw.photometric.clone(), active_area: None, crop_area: crop, blackareas: vec![], orientation: raw.orientation, data, color_matrix: raw.color_matrix.clone(), dng_tags: Default::default(), fuji_rotation_width: None }
}

/// Can parts of this photo be developed on their own? Only plain Bayer sensors. Returns the area of the finished picture.
fn parts(raw: &RawImage) -> Option<Rect> {
    let RawPhotometricInterpretation::Cfa(c) = &raw.photometric else { return None };
    (raw.cpp == 1 && raw.fuji_rotation_width.is_none() && c.cfa.is_rgb() && c.sensor == SensorType::Bayer && (c.cfa.width, c.cfa.height) == (2, 2)
        && (raw.blacklevel.width, raw.blacklevel.height) <= (2, 2)).then(|| raw.crop_area.or(raw.active_area).unwrap_or(Rect::new(Point::new(0, 0), raw.dim())))
}

fn part(raw: &RawImage, at: [u32; 4], curve: &[u8]) -> Option<(Rect, [u32; 4], f32, Vec<u8>)> {
    let area = parts(raw)?;
    let (x, y) = (at[0].min(area.d.w as u32 - 1), at[1].min(area.d.h as u32 - 1));
    let (w, h) = (at[2].min(area.d.w as u32 - x), at[3].min(area.d.h as u32 - y));
    // Some sensor pixels around it, so the edges come out as in the whole picture. Even steps keep the colour pattern.
    let (sx, sy) = (area.p.x + x as usize, area.p.y + y as usize);
    let (ox, oy) = (sx.saturating_sub(12) & !1, sy.saturating_sub(12) & !1);
    let (ex, ey) = ((sx + w as usize + 12).min(raw.width), (sy + h as usize + 12).min(raw.height));
    let crop = Rect::new(Point::new(sx - ox, sy - oy), Dim2::new(w as usize, h as usize));
    let small = remake(raw, ex - ox, ey - oy, Some(crop), |i, j| (oy + j) * raw.width + ox + i);
    let (dw, dh, rgb) = develop(&small, curve).ok()?;
    if (dw, dh) != (w, h) { return None; }
    // One 2x2 block in every 16x16 stands for the whole picture.
    let (bx, by) = (area.p.x & !1, area.p.y & !1);
    let (mw, mh) = ((area.d.w / 16).max(4) * 2, (area.d.h / 16).max(4) * 2);
    let mini = remake(raw, mw, mh, None, |i, j| (by + j / 2 * 16 + j % 2).min(raw.height - 1) * raw.width + (bx + i / 2 * 16 + i % 2).min(raw.width - 1));
    let (_, _, px) = develop(&mini, curve).ok()?;
    let luma = px.chunks_exact(3).map(|p| 0.299 * p[0] as f64 + 0.587 * p[1] as f64 + 0.114 * p[2] as f64).sum::<f64>() / (px.len() / 3) as f64 / 255.0;
    Some((area, [x, y, w, h], luma as f32, rgb))
}

fn run(path: &str, at: Option<[u32; 4]>) -> Result<(), String> {
    let raw = rawler::decode_file(path).map_err(|e| format!("decode: {e}"))?;
    let curve = curve();
    let mut out = std::io::BufWriter::with_capacity(1 << 20, std::io::stdout().lock());
    let bad = |e: std::io::Error| format!("write: {e}");
    let put = |out: &mut dyn Write, v: &[u32]| v.iter().try_for_each(|x| out.write_all(&x.to_le_bytes()));
    if let Some(at) = at {
        out.write_all(b"NCRP").map_err(bad)?;
        match part(&raw, at, &curve) {
            Some((area, p, luma, rgb)) => { put(&mut out, &[area.d.w as u32, area.d.h as u32, p[0], p[1], p[2], p[3]]).and_then(|_| out.write_all(&luma.to_le_bytes())).and_then(|_| out.write_all(&rgb)).map_err(bad)?; }
            None => put(&mut out, &[0; 7]).map_err(bad)?,
        }
        out.flush().map_err(bad)?;
    }
    let (w, h, rgb) = develop(&raw, &curve)?;
    drop(raw);
    out.write_all(b"NCRW").and_then(|_| put(&mut out, &[w, h])).and_then(|_| out.write_all(&rgb)).and_then(|_| out.flush()).map_err(bad)
}

fn main() {
    let mut args = std::env::args().skip(1);
    let Some(path) = args.next() else { eprintln!("usage: nc-raw <file> [x,y,w,h]"); std::process::exit(2) };
    if path == "--wb" {
        std::panic::set_hook(Box::new(|_| {}));
        let files: Vec<String> = std::io::stdin().lines().map_while(Result::ok).collect();
        let _ = rayon::ThreadPoolBuilder::new().num_threads(4).build_global(); // each holds a file's worth of memory
        let said: Vec<String> = files.par_iter().map(|f| wb::read(f).map_or("-".into(), |(t, i)| format!("{t:.0} {i:.0}"))).collect();
        for l in said { println!("{l}"); }
        return;
    }
    let at = args.next().and_then(|a| <[u32; 4]>::try_from(a.split(',').filter_map(|v| v.parse().ok()).collect::<Vec<u32>>()).ok()).filter(|a| a[2] > 0 && a[3] > 0);
    if let Err(e) = run(&path, at) { eprintln!("{e}"); std::process::exit(1); }
}
