//! A reader for the two kinds of `.npy` file the site uses: C-ordered `<f4` and `|u1`, version 1.x.

use std::path::Path;

fn payload(
    path: &Path,
    descr: &str,
    rows: usize,
    cols: usize,
    item: usize,
) -> Result<Vec<u8>, String> {
    let b = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if b.len() < 10 || &b[..6] != b"\x93NUMPY" {
        return Err(format!("{}: not an .npy file", path.display()));
    }
    if b[6] != 1 {
        return Err(format!(
            "{}: .npy version {} is not supported",
            path.display(),
            b[6]
        ));
    }
    let hlen = u16::from_le_bytes([b[8], b[9]]) as usize;
    // A file cut off inside its header has fewer bytes than the header says it has.
    let data_at = 10 + hlen;
    if data_at > b.len() {
        return Err(format!(
            "{}: the file ends inside its header ({} bytes, the header alone is {data_at})",
            path.display(),
            b.len()
        ));
    }
    let header = String::from_utf8_lossy(&b[10..data_at]).to_string();
    let squeezed: String = header.chars().filter(|c| !c.is_whitespace()).collect();
    if !squeezed.contains(&format!("'descr':'{descr}'")) {
        return Err(format!(
            "{}: expected dtype {descr}, header is {header}",
            path.display()
        ));
    }
    if !squeezed.contains("'fortran_order':False") {
        return Err(format!(
            "{}: Fortran order is not supported",
            path.display()
        ));
    }
    if !squeezed.contains(&format!("'shape':({rows},{cols})")) {
        return Err(format!(
            "{}: expected shape ({rows}, {cols}), header is {header}",
            path.display()
        ));
    }
    let data = &b[data_at..];
    let want = rows
        .checked_mul(cols)
        .and_then(|n| n.checked_mul(item))
        .ok_or_else(|| format!("{}: shape ({rows}, {cols}) is too large", path.display()))?;
    if data.len() != want {
        return Err(format!(
            "{}: {} bytes of data, expected {want}",
            path.display(),
            data.len()
        ));
    }
    Ok(data.to_vec())
}

pub fn read_f32(path: &Path, rows: usize, cols: usize) -> Result<Vec<f32>, String> {
    let d = payload(path, "<f4", rows, cols, 4)?;
    Ok(d.as_chunks::<4>()
        .0
        .iter()
        .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect())
}

pub fn read_u8(path: &Path, rows: usize, cols: usize) -> Result<Vec<u8>, String> {
    payload(path, "|u1", rows, cols, 1)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A version 1.0 file: magic, version, header length, a header padded the way numpy pads it, then the data.
    fn file(descr: &str, shape: &str, data: &[u8]) -> Vec<u8> {
        let mut h = format!("{{'descr': '{descr}', 'fortran_order': False, 'shape': {shape}, }}");
        while (10 + h.len() + 1) % 64 != 0 {
            h.push(' ');
        }
        h.push('\n');
        let mut b = b"\x93NUMPY\x01\x00".to_vec();
        b.extend((h.len() as u16).to_le_bytes());
        b.extend(h.as_bytes());
        b.extend(data);
        b
    }

    fn read(name: &str, bytes: &[u8], rows: usize, cols: usize) -> Result<Vec<u8>, String> {
        let dir = std::env::temp_dir().join(format!("twin-npy-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join(name);
        std::fs::write(&p, bytes).unwrap();
        read_u8(&p, rows, cols)
    }

    #[test]
    fn a_good_file_reads_and_a_truncated_or_wrong_one_is_an_error_not_a_panic() {
        let good = file("|u1", "(2, 3)", &[1, 2, 3, 4, 5, 6]);
        assert_eq!(
            read("good.npy", &good, 2, 3).unwrap(),
            vec![1, 2, 3, 4, 5, 6]
        );
        // Cut anywhere inside the header (or just after the version): an error, whatever the length.
        for cut in 0..good.len() - 6 {
            assert!(read("cut.npy", &good[..cut], 2, 3).is_err(), "cut at {cut}");
        }
        assert!(
            read("short-data.npy", &good[..good.len() - 1], 2, 3).is_err(),
            "one data byte short"
        );
        assert!(read("shape.npy", &good, 3, 2).is_err(), "another shape");
        let huge = file("|u1", &format!("({}, 2)", usize::MAX), &[]);
        let e = read("huge.npy", &huge, usize::MAX, 2).unwrap_err();
        assert!(
            e.contains("too large"),
            "a shape whose size does not fit: {e}"
        );
        assert!(
            read("float.npy", &file("<f4", "(2, 3)", &[0; 24]), 2, 3).is_err(),
            "another dtype"
        );
    }
}
