// SPDX-License-Identifier: GPL-3.0-or-later
use json::JsonValue;
use std::fs;

/// Recursively applies `overlay` onto `base`.
///
/// For JSON objects, keys present in `overlay` are merged into `base`:
/// nested objects are merged recursively while scalars, arrays, and null
/// replace or insert the corresponding key in `base`.
pub fn apply_json_overlay(base: &mut JsonValue, overlay: &JsonValue) {
    if base.is_object() && overlay.is_object() {
        for (key, value) in overlay.entries() {
            if base.has_key(key) && base[key].is_object() && value.is_object() {
                apply_json_overlay(&mut base[key], value);
            } else {
                base[key] = value.clone();
            }
        }
    } else {
        *base = overlay.clone();
    }
}

/// Applies multiple JSON overlays onto `base` sequentially (later overlays win).
pub fn apply_json_overlays(base: &mut JsonValue, overlays: &[JsonValue]) {
    for overlay in overlays {
        apply_json_overlay(base, overlay);
    }
}

/// Parses a base JSON file and sequentially applies each overlay JSON file.
pub fn load_json_with_overlays<S: AsRef<str>>(base_path: &str, overlay_paths: &[S]) -> JsonValue {
    let base_contents = fs::read_to_string(base_path).expect("File not found");
    let mut jobj = json::parse(&base_contents).expect("file format error");
    for overlay_path in overlay_paths {
        let path = overlay_path.as_ref();
        let contents = fs::read_to_string(path).expect("Overlay file not found");
        let overlay = json::parse(&contents).expect("overlay file format error");
        apply_json_overlay(&mut jobj, &overlay);
    }
    jobj
}
