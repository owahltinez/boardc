use std::collections::HashSet;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;

const CRC32_POLY: u32 = 0xEDB8_8320;
const DOS_TIME_MIDNIGHT: u16 = 0;
const DOS_DATE_1980_01_01: u16 = 0x0021;
const UNIX_FILE_ATTRS: u32 = 0o100644 << 16;
const VERSION_MADE_BY_UNIX_20: u16 = (3 << 8) | 20;
const VERSION_NEEDED_20: u16 = 20;

const fn build_crc32_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = i as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = if (crc & 1) != 0 {
                (crc >> 1) ^ CRC32_POLY
            } else {
                crc >> 1
            };
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

const CRC32_TABLE: [u32; 256] = build_crc32_table();

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in bytes {
        crc = CRC32_TABLE[((crc ^ b as u32) & 0xFF) as usize] ^ (crc >> 8);
    }
    !crc
}

fn validate_entry_name(name: &str) -> Result<(), String> {
    if name.is_empty() {
        return Err("zip entry name must not be empty".into());
    }
    if name.contains('\\') || name.starts_with('/') || name.ends_with('/') {
        return Err(format!("invalid zip entry path '{name}'"));
    }
    if name
        .split('/')
        .any(|seg| seg.is_empty() || seg == "." || seg == "..")
    {
        return Err(format!("invalid zip entry path traversal '{name}'"));
    }
    if name.len() > u16::MAX as usize {
        return Err(format!("zip entry name '{name}' exceeds u16::MAX bytes"));
    }
    Ok(())
}

struct CdEntry<'a> {
    name: &'a [u8],
    flags: u16,
    crc: u32,
    size: u32,
    offset: u32,
}

fn precompute_zip32_layout(entries: &[(&str, usize)]) -> Result<(Vec<u32>, u32, u32), String> {
    if entries.len() >= u16::MAX as usize {
        return Err(format!(
            "zip archive entry count {} meets/exceeds ZIP32 limit {}",
            entries.len(),
            u16::MAX
        ));
    }
    let mut offsets = Vec::with_capacity(entries.len());
    let mut offset: u64 = 0;
    let mut cd_size: u64 = 0;
    for &(name, data_len) in entries {
        if data_len >= u32::MAX as usize {
            return Err(format!(
                "zip entry '{name}' size {data_len} meets/exceeds ZIP32 limit {}",
                u32::MAX
            ));
        }
        if offset >= u32::MAX as u64 {
            return Err(format!(
                "zip archive offset exceeds ZIP32 limit at '{name}'"
            ));
        }
        offsets.push(offset as u32);
        offset += 30 + name.len() as u64 + data_len as u64;
        cd_size += 46 + name.len() as u64;
    }
    if offset >= u32::MAX as u64 {
        return Err("zip central directory offset exceeds ZIP32 limit".to_string());
    }
    if cd_size >= u32::MAX as u64 {
        return Err("zip central directory size exceeds ZIP32 limit".to_string());
    }
    Ok((offsets, offset as u32, cd_size as u32))
}

fn write_zip_archive(out_path: &Path, files: &[(String, Vec<u8>)]) -> Result<(), String> {
    let mut sorted: Vec<(&str, &[u8])> = Vec::with_capacity(files.len());
    let mut seen = HashSet::with_capacity(files.len());
    for (name, data) in files {
        validate_entry_name(name)?;
        if !seen.insert(name.as_str()) {
            return Err(format!("duplicate zip entry '{name}'"));
        }
        sorted.push((name.as_str(), data.as_slice()));
    }
    sorted.sort_by(|a, b| a.0.cmp(b.0));

    let sizes: Vec<(&str, usize)> = sorted.iter().map(|&(n, d)| (n, d.len())).collect();
    let (offsets, cd_offset, cd_size) = precompute_zip32_layout(&sizes)?;

    let file = File::create(out_path)
        .map_err(|e| format!("failed to create zip '{}': {e}", out_path.display()))?;
    let mut w = BufWriter::new(file);

    (|| -> std::io::Result<()> {
        let mut cd = Vec::with_capacity(sorted.len());
        for ((name, data), local_offset) in sorted.into_iter().zip(offsets) {
            let name_bytes = name.as_bytes();
            let name_len = name_bytes.len() as u16;
            let size = data.len() as u32;
            let crc = crc32(data);
            let flags = if name.is_ascii() { 0u16 } else { 0x0800u16 };

            w.write_all(&0x0403_4B50u32.to_le_bytes())?;
            w.write_all(&VERSION_NEEDED_20.to_le_bytes())?;
            w.write_all(&flags.to_le_bytes())?;
            w.write_all(&0u16.to_le_bytes())?;
            w.write_all(&DOS_TIME_MIDNIGHT.to_le_bytes())?;
            w.write_all(&DOS_DATE_1980_01_01.to_le_bytes())?;
            w.write_all(&crc.to_le_bytes())?;
            w.write_all(&size.to_le_bytes())?;
            w.write_all(&size.to_le_bytes())?;
            w.write_all(&name_len.to_le_bytes())?;
            w.write_all(&0u16.to_le_bytes())?;
            w.write_all(name_bytes)?;
            w.write_all(data)?;

            cd.push(CdEntry {
                name: name_bytes,
                flags,
                crc,
                size,
                offset: local_offset,
            });
        }

        for e in &cd {
            let name_len = e.name.len() as u16;
            w.write_all(&0x0201_4B50u32.to_le_bytes())?;
            w.write_all(&VERSION_MADE_BY_UNIX_20.to_le_bytes())?;
            w.write_all(&VERSION_NEEDED_20.to_le_bytes())?;
            w.write_all(&e.flags.to_le_bytes())?;
            w.write_all(&0u16.to_le_bytes())?;
            w.write_all(&DOS_TIME_MIDNIGHT.to_le_bytes())?;
            w.write_all(&DOS_DATE_1980_01_01.to_le_bytes())?;
            w.write_all(&e.crc.to_le_bytes())?;
            w.write_all(&e.size.to_le_bytes())?;
            w.write_all(&e.size.to_le_bytes())?;
            w.write_all(&name_len.to_le_bytes())?;
            w.write_all(&0u16.to_le_bytes())?;
            w.write_all(&0u16.to_le_bytes())?;
            w.write_all(&0u16.to_le_bytes())?;
            w.write_all(&0u16.to_le_bytes())?;
            w.write_all(&UNIX_FILE_ATTRS.to_le_bytes())?;
            w.write_all(&e.offset.to_le_bytes())?;
            w.write_all(e.name)?;
        }

        let count = cd.len() as u16;
        w.write_all(&0x0605_4B50u32.to_le_bytes())?;
        w.write_all(&0u16.to_le_bytes())?;
        w.write_all(&0u16.to_le_bytes())?;
        w.write_all(&count.to_le_bytes())?;
        w.write_all(&count.to_le_bytes())?;
        w.write_all(&cd_size.to_le_bytes())?;
        w.write_all(&cd_offset.to_le_bytes())?;
        w.write_all(&0u16.to_le_bytes())?;
        w.flush()
    })()
    .map_err(|e| format!("failed to write zip '{}': {e}", out_path.display()))
}

/// Packages existing files on disk into `out_path` using each file's basename.
pub(crate) fn write_zip_from_paths(out_path: &Path, paths: &[&Path]) -> Result<(), String> {
    let mut entries = Vec::with_capacity(paths.len());
    for p in paths {
        let name = p
            .file_name()
            .and_then(|s| s.to_str())
            .ok_or_else(|| format!("invalid file name for zip '{}'", p.display()))?
            .to_string();
        let data =
            fs::read(p).map_err(|e| format!("failed to read '{}' for zip: {e}", p.display()))?;
        entries.push((name, data));
    }
    write_zip_archive(out_path, &entries)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zip32_sentinels_rejected_before_creating_file() {
        let out =
            std::env::temp_dir().join(format!("boardc_zip_sentinel_{}.zip", std::process::id()));
        let _ = fs::remove_file(&out);
        let too_many: Vec<(String, Vec<u8>)> = (0..u16::MAX as usize)
            .map(|i| (format!("f{i}.txt"), Vec::new()))
            .collect();
        assert!(write_zip_archive(&out, &too_many).is_err());
        assert!(!out.exists(), "must not create partial zip on limit error");

        assert!(precompute_zip32_layout(&[("a", u32::MAX as usize)]).is_err());
        assert!(precompute_zip32_layout(&[("a", u32::MAX as usize - 10), ("b", 1)]).is_err());
        let big_name = "x".repeat(65_530);
        let many_cd: Vec<(&str, usize)> = vec![(big_name.as_str(), 0); 65_534];
        assert!(precompute_zip32_layout(&many_cd).is_err());
    }
}
