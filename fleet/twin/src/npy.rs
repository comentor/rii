//! A reader for the two kinds of `.npy` file the site uses: C-ordered `<f4` and `|u1`, version 1.x.

use std::path::Path;

fn payload(path: &Path, descr: &str, rows: usize, cols: usize, item: usize) -> Result<Vec<u8>, String> {
    let b = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if b.len() < 10 || &b[..6] != b"\x93NUMPY" {
        return Err(format!("{}: not an .npy file", path.display()));
    }
    if b[6] != 1 {
        return Err(format!("{}: .npy version {} is not supported", path.display(), b[6]));
    }
    let hlen = u16::from_le_bytes([b[8], b[9]]) as usize;
    let header = String::from_utf8_lossy(&b[10..10 + hlen]).to_string();
    let squeezed: String = header.chars().filter(|c| !c.is_whitespace()).collect();
    if !squeezed.contains(&format!("'descr':'{descr}'")) {
        return Err(format!("{}: expected dtype {descr}, header is {header}", path.display()));
    }
    if !squeezed.contains("'fortran_order':False") {
        return Err(format!("{}: Fortran order is not supported", path.display()));
    }
    if !squeezed.contains(&format!("'shape':({rows},{cols})")) {
        return Err(format!("{}: expected shape ({rows}, {cols}), header is {header}", path.display()));
    }
    let data = &b[10 + hlen..];
    if data.len() != rows * cols * item {
        return Err(format!("{}: {} bytes of data, expected {}", path.display(), data.len(), rows * cols * item));
    }
    Ok(data.to_vec())
}

pub fn read_f32(path: &Path, rows: usize, cols: usize) -> Result<Vec<f32>, String> {
    let d = payload(path, "<f4", rows, cols, 4)?;
    Ok(d.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect())
}

pub fn read_u8(path: &Path, rows: usize, cols: usize) -> Result<Vec<u8>, String> {
    payload(path, "|u1", rows, cols, 1)
}
