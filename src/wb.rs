//! The white balance the camera chose, as the temperature and tint Lightroom shows for "As Shot": the camera's neutral colour,
//! taken back through its colour matrices (interpolated between tungsten and daylight), then placed beside the line of black
//! bodies (Robertson's method). Follows the public DNG specification.
use rawler::{imgop::xyz::Illuminant, rawsource::RawSource, RawImage};

type M = [[f64; 3]; 3];
/// Mired, u, v and slope of the lines of equal temperature.
const LINES: [[f64; 4]; 31] = [
    [0., 0.18006, 0.26352, -0.24341], [10., 0.18066, 0.26589, -0.25479], [20., 0.18133, 0.26846, -0.26876], [30., 0.18208, 0.27119, -0.28539], [40., 0.18293, 0.27407, -0.30470],
    [50., 0.18388, 0.27709, -0.32675], [60., 0.18494, 0.28021, -0.35156], [70., 0.18611, 0.28342, -0.37915], [80., 0.18740, 0.28668, -0.40955], [90., 0.18880, 0.28997, -0.44278],
    [100., 0.19032, 0.29326, -0.47888], [125., 0.19462, 0.30141, -0.58204], [150., 0.19962, 0.30921, -0.70471], [175., 0.20525, 0.31647, -0.84901], [200., 0.21142, 0.32312, -1.0182],
    [225., 0.21807, 0.32909, -1.2168], [250., 0.22511, 0.33439, -1.4512], [275., 0.23247, 0.33904, -1.7298], [300., 0.24010, 0.34308, -2.0637], [325., 0.24792, 0.34655, -2.4681],
    [350., 0.25591, 0.34951, -2.9641], [375., 0.26400, 0.35200, -3.5814], [400., 0.27218, 0.35407, -4.3633], [425., 0.28039, 0.35577, -5.3762], [450., 0.28863, 0.35714, -6.7262],
    [475., 0.29685, 0.35823, -8.5955], [500., 0.30505, 0.35907, -11.324], [525., 0.31320, 0.35968, -15.628], [550., 0.32129, 0.36011, -23.325], [575., 0.32931, 0.36038, -40.770], [600., 0.33724, 0.36051, -116.45]];

fn temperature(x: f64, y: f64) -> (f64, f64) {
    let d = 1.5 - x + 6.0 * y; let (u, v) = (2.0 * x / d, 3.0 * y / d);
    let (mut last, mut ldu, mut ldv) = (0.0, 0.0, 0.0);
    for i in 1..LINES.len() {
        let [r, lu, lv, t] = LINES[i]; let len = (1.0 + t * t).sqrt(); let (du, dv) = (1.0 / len, t / len);
        let mut dt = -(u - lu) * dv + (v - lv) * du;
        if dt <= 0.0 || i == LINES.len() - 1 {
            dt = -dt.min(0.0);
            let f = if i == 1 { 0.0 } else { dt / (last + dt) }; let [pr, pu, pv, _] = LINES[i - 1];
            let (uu, vv) = (u - (pu * f + lu * (1.0 - f)), v - (pv * f + lv * (1.0 - f)));
            let (mut a, mut b) = (du * (1.0 - f) + ldu * f, dv * (1.0 - f) + ldv * f); let n = (a * a + b * b).sqrt(); a /= n; b /= n;
            return (1e6 / (pr * f + r * (1.0 - f)), (uu * a + vv * b) * -3000.0);
        }
        (last, ldu, ldv) = (dt, du, dv);
    }
    unreachable!()
}
fn solve(m: &M, b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: &M| m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let d = det(m); if d.abs() < 1e-9 { return None; }
    let mut out = [0.0; 3];
    for c in 0..3 { let mut t = *m; for r in 0..3 { t[r][c] = b[r]; } out[c] = det(&t) / d; }
    Some(out)
}
fn matrix(raw: &RawImage, i: Illuminant) -> Option<M> {
    let v = raw.color_matrix.get(&i).filter(|v| v.len() == 9)?; let mut m = [[0.0; 3]; 3];
    for k in 0..9 { m[k / 3][k % 3] = v[k] as f64; } Some(m)
}
/// Interpolated between tungsten and daylight for the light at `xy`.
fn for_light(warm: &M, day: &M, at: (f64, f64)) -> M {
    let t = temperature(at.0, at.1).0.clamp(2850.0, 6500.0); let g = (1.0 / t - 1.0 / 6500.0) / (1.0 / 2850.0 - 1.0 / 6500.0);
    let mut m = [[0.0; 3]; 3]; for r in 0..3 { for c in 0..3 { m[r][c] = warm[r][c] * g + day[r][c] * (1.0 - g); } }
    m
}
/// Sony writes its own daylight for the lens in use, because lenses tint the light a little. Lightroom shows the light without that,
/// as if daylight were always this colour. Measured on 240 photos of an A7 III with three lenses: within 1 % and half a point of tint.
const SONY_DAY: (f64, f64) = (0.33289, 0.34557);
/// `day`: red and blue of the camera's daylight against green, for this lens.
fn as_shot(raw: &RawImage, lens_day: Option<(f64, f64)>) -> Option<(f64, f64)> {
    let mut w = raw.wb_coeffs; if w[..3].iter().any(|v| !v.is_finite() || *v <= 0.0) || w[..3] == [1.0; 3] { return None; }
    let (day, warm) = (matrix(raw, Illuminant::D65), matrix(raw, Illuminant::A));
    let day = day.or(warm)?; let warm = warm.unwrap_or(day);
    if let Some((r, b)) = lens_day {
        let m = for_light(&warm, &day, SONY_DAY); let (x, y) = SONY_DAY; let p = [x / y, 1.0, (1.0 - x - y) / y];
        let n = m.map(|row| row[0] * p[0] + row[1] * p[1] + row[2] * p[2]);
        w[0] *= (n[1] / n[0] / r) as f32; w[2] *= (n[1] / n[2] / b) as f32;
    }
    let neutral = [1.0 / w[0] as f64, 1.0 / w[1] as f64, 1.0 / w[2] as f64];
    let mut at = (0.3457, 0.3585);
    for _ in 0..30 {
        let m = for_light(&warm, &day, at);
        let p = solve(&m, neutral)?; let s = p[0] + p[1] + p[2]; if !(s > 0.0) { return None; }
        let next = (p[0] / s, p[1] / s); let moved = (next.0 - at.0).abs() + (next.1 - at.1).abs(); at = next;
        if moved < 1e-7 { break; }
    }
    let (t, tint) = temperature(at.0, at.1);
    (t.is_finite() && (1500.0..=60000.0).contains(&t) && tint.abs() < 200.0).then_some((t, tint))
}
/// The daylight table in Sony's scrambled private data (tag 0x7820 of SR2SubIFD).
fn sony_day(b: &[u8]) -> Option<(f64, f64)> {
    let u32at = |b: &[u8], o: usize| Some(u32::from_le_bytes(b.get(o..o.checked_add(4)?)?.try_into().ok()?));
    let u16at = |b: &[u8], o: usize| Some(u16::from_le_bytes(b.get(o..o.checked_add(2)?)?.try_into().ok()?));
    // The value field of a tag: a number, four bytes or a place.
    let tag = |b: &[u8], ifd: usize, want: u16| -> Option<u32> { (0..u16at(b, ifd)? as usize).map(|i| ifd + 2 + i * 12).find(|o| u16at(b, *o) == Some(want)).and_then(|o| u32at(b, o + 8)) };
    if b.get(..4)? != b"II*\0" { return None; }
    let private = tag(b, u32at(b, 4)? as usize, 0xC634)? as usize;
    let (off, len, mut key) = (tag(b, private, 0x7200)? as usize, tag(b, private, 0x7201)? as usize, tag(b, private, 0x7221)?);
    let hidden = b.get(off..off.checked_add(len)?)?;
    let mut pad = [0u32; 128];
    for p in &mut pad[..4] { key = key.wrapping_mul(48828125).wrapping_add(1); *p = key; }
    pad[3] = pad[3] << 1 | (pad[0] ^ pad[2]) >> 31;
    for i in 4..127 { pad[i] = (pad[i - 4] ^ pad[i - 2]) << 1 | (pad[i - 3] ^ pad[i - 1]) >> 31; }
    for p in &mut pad { *p = p.swap_bytes(); }
    let mut plain = Vec::with_capacity(len);
    for (i, w) in hidden.chunks_exact(4).enumerate() { let i = i + 127; pad[i & 127] = pad[(i + 1) & 127] ^ pad[(i + 65) & 127]; plain.extend((u32::from_le_bytes(w.try_into().unwrap()) ^ pad[i & 127]).to_le_bytes()); }
    let at = (tag(&plain, 0, 0x7820)? as usize).checked_sub(off)?;
    let (r, g, bl) = (u16at(&plain, at)? as f64, u16at(&plain, at + 2)? as f64, u16at(&plain, at + 4)? as f64);
    ((400.0..8000.0).contains(&r) && (400.0..4000.0).contains(&g) && (400.0..8000.0).contains(&bl)).then_some((r / g, bl / g))
}
/// What the app needs to turn this camera's colour into Lightroom's: the colour matrices (XYZ to camera, tungsten and
/// daylight), the camera's white as shot (a neutral in camera colour, with Sony's lens daylight taken out as Lightroom does),
/// and that white as kelvin and tint.
pub fn colour(raw: &RawImage, file: &[u8]) -> serde_json::Value {
    let (day, warm) = (matrix(raw, Illuminant::D65), matrix(raw, Illuminant::A));
    let lens = if file.starts_with(b"II*\0") { sony_day(file) } else { None };
    let mut w = raw.wb_coeffs;
    if let (Some(d), Some(a), Some((r, b))) = (day, warm.or(day), lens) {
        let m = for_light(&a, &d, SONY_DAY); let (x, y) = SONY_DAY; let p = [x / y, 1.0, (1.0 - x - y) / y];
        let n = m.map(|row| row[0] * p[0] + row[1] * p[1] + row[2] * p[2]); w[0] *= (n[1] / n[0] / r) as f32; w[2] *= (n[1] / n[2] / b) as f32;
    }
    let shot = as_shot(raw, lens);
    serde_json::json!({ "day": day, "warm": warm, "neutral": [1.0 / w[0] as f64, 1.0 / w[1] as f64, 1.0 / w[2] as f64], "shot": shot.map(|s| [s.0, s.1]) })
}
/// Reads only the file's own data, not the picture.
pub fn read(path: &str) -> Option<(f64, f64)> {
    let path = std::path::Path::new(path);
    let sony = path.extension().map_or(false, |e| e.eq_ignore_ascii_case("arw"));
    std::panic::catch_unwind(|| {
        if sony {
            // Everything needed stands in front, on an A7 III in the first 135 KB; so the start is tried alone, then with the
            // rest of the file left empty: 50 MB are not read for a few numbers.
            for (most, whole) in [(256 << 10, false), (256 << 10, true), (4 << 20, true)] {
                let mut f = std::fs::File::open(path).ok()?; let len = f.metadata().ok()?.len() as usize;
                let n = len.min(most); let mut b = vec![0u8; if whole { len } else { n }]; std::io::Read::read_exact(&mut f, &mut b[..n]).ok()?;
                let day = sony_day(&b);
                let read = std::panic::catch_unwind(|| rawler::decode_dummy(&RawSource::new_from_shared_vec(std::sync::Arc::new(b)).with_path(path)).ok()).ok().flatten();
                if let Some(v) = read.and_then(|r| as_shot(&r, day)) { return Some(v); }
            }
        }
        as_shot(&rawler::decode_dummy(&RawSource::new(path).ok()?).ok()?, None)
    }).ok()?
}

#[cfg(test)]
mod tests {
    #[test]
    fn known_lights() {
        let near = |(x, y): (f64, f64), t: f64| { let g = super::temperature(x, y).0; assert!((g - t).abs() < t * 0.01, "{g} {t}"); };
        near((0.3127, 0.3290), 6504.0); near((0.4476, 0.4074), 2856.0); near((0.3457, 0.3585), 5003.0);
    }
}
