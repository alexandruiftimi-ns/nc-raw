//! The lens corrections Sony writes into its RAWs (tags 0x7032 vignetting, 0x7035 colour fringes, 0x7037 distortion, in the
//! RAW's sub-IFD), as darktable reads them: 16 points from the centre (0) to the corner (1, half the diagonal).
//! Out: `vig` light gain, `dist` source radius per output radius, `ca_r`/`ca_b` red and blue radius against green.

fn u16_at(b: &[u8], o: usize, le: bool) -> Option<u16> { let s: [u8; 2] = b.get(o..o + 2)?.try_into().ok()?; Some(if le { u16::from_le_bytes(s) } else { u16::from_be_bytes(s) }) }
fn u32_at(b: &[u8], o: usize, le: bool) -> Option<u32> { let s: [u8; 4] = b.get(o..o + 4)?.try_into().ok()?; Some(if le { u32::from_le_bytes(s) } else { u32::from_be_bytes(s) }) }

/// Signed 16-bit arrays of the wanted tags, from IFD0 and its sub-IFDs.
fn tags(b: &[u8]) -> Option<std::collections::HashMap<u16, Vec<i32>>> {
    let le = match b.get(..2)? { b"II" => true, b"MM" => false, _ => return None };
    let mut out = std::collections::HashMap::new(); let mut todo = vec![(u32_at(b, 4, le)? as usize, 0)]; let mut seen = 0;
    while let Some((off, depth)) = todo.pop() {
        seen += 1; if seen > 16 || off == 0 { continue; }
        let n = u16_at(b, off, le)? as usize; if n > 512 { continue; }
        for i in 0..n {
            let e = off + 2 + i * 12; let (t, ty, c) = (u16_at(b, e, le)?, u16_at(b, e + 2, le)?, u32_at(b, e + 4, le)? as usize);
            if t == 0x14a && depth < 2 { let at = if c == 1 { e + 8 } else { u32_at(b, e + 8, le)? as usize }; for k in 0..c.min(8) { if let Some(o) = u32_at(b, at + k * 4, le) { todo.push((o as usize, depth + 1)); } } }
            if matches!(t, 0x7032 | 0x7035 | 0x7037) && matches!(ty, 3 | 8) && c <= 64 {
                let at = if c * 2 <= 4 { e + 8 } else { u32_at(b, e + 8, le)? as usize };
                let v: Option<Vec<i32>> = (0..c).map(|k| u16_at(b, at + k * 2, le).map(|x| if ty == 8 { x as i16 as i32 } else { x as i32 })).collect();
                if let Some(v) = v { out.entry(t).or_insert(v); }
            }
        }
    }
    Some(out)
}

pub fn read(file: &[u8]) -> serde_json::Value {
    let Some(t) = tags(file) else { return serde_json::Value::Null };
    let list = |tag: u16| -> Option<Vec<i32>> { let v = t.get(&tag)?; let n = *v.first()? as usize; (n >= 2 && v.len() > n).then(|| v[1..=n].to_vec()) };
    let mut o = serde_json::Map::new();
    if let Some(v) = list(0x7032) { o.insert("vig".into(), v.iter().map(|&x| 2f64.powf(2f64.powf(x as f64 / 8192.0 - 1.0) - 0.5)).collect::<Vec<_>>().into()); }
    if let Some(v) = list(0x7037) { o.insert("dist".into(), v.iter().map(|&x| 1.0 + x as f64 / 16384.0).collect::<Vec<_>>().into()); }
    if let Some(v) = list(0x7035) { if v.len() % 2 == 0 { let h = v.len() / 2;
        o.insert("ca_r".into(), v[..h].iter().map(|&x| 1.0 + x as f64 / 2097152.0).collect::<Vec<_>>().into());
        o.insert("ca_b".into(), v[h..].iter().map(|&x| 1.0 + x as f64 / 2097152.0).collect::<Vec<_>>().into()); } }
    if o.is_empty() { serde_json::Value::Null } else { o.into() }
}
