//! Generator of `assets/icon.png` (256 px) and `assets/icon.ico` (16–256 px): a white sine wave on
//! a flat blue rounded square. Regenerate with
//! `cargo test -p stormsheet --release make_icon -- --ignored`.

use std::f32::consts::TAU;

const SIZES: [u32; 7] = [16, 24, 32, 48, 64, 128, 256];
const BLUE: [f32; 3] = [37.0, 99.0, 235.0];
const WHITE: [f32; 3] = [255.0; 3];
/// The wave: one period over x ∈ [0.22, 0.78], amplitude 0.16, stroke 0.045 with round caps.
const SAMPLES: usize = 80;

/// Signed distance to a rounded square of half-size `h` and corner radius `r`, centred at (0.5, 0.5).
fn rounded_square(x: f32, y: f32, h: f32, r: f32) -> f32 {
    let (qx, qy) = ((x - 0.5).abs() - (h - r), (y - 0.5).abs() - (h - r));
    qx.max(0.0).hypot(qy.max(0.0)) + qx.max(qy).min(0.0) - r
}

fn wave(k: usize) -> (f32, f32) {
    let t = k as f32 / SAMPLES as f32;
    (0.22 + 0.56 * t, 0.5 - 0.16 * (TAU * t).sin())
}

/// Distance from (x, y) to the sampled wave polyline.
fn wave_dist(x: f32, y: f32) -> f32 {
    (0..SAMPLES)
        .map(|k| {
            let ((ax, ay), (bx, by)) = (wave(k), wave(k + 1));
            let (dx, dy) = (bx - ax, by - ay);
            let t = (((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
            (x - ax - t * dx).hypot(y - ay - t * dy)
        })
        .fold(f32::INFINITY, f32::min)
}

/// Straight RGBA of the icon at `px` × `px` (3 × 3 supersampling).
pub fn render(px: u32) -> Vec<u8> {
    const N: u32 = 3;
    let mut out = Vec::with_capacity((px * px * 4) as usize);
    for j in 0..px {
        for i in 0..px {
            let (mut acc, mut alpha) = ([0.0f32; 3], 0.0f32);
            for sj in 0..N {
                for si in 0..N {
                    let x = (i as f32 + (si as f32 + 0.5) / N as f32) / px as f32;
                    let y = (j as f32 + (sj as f32 + 0.5) / N as f32) / px as f32;
                    if rounded_square(x, y, 0.46, 0.18) > 0.0 {
                        continue;
                    }
                    let near = (0.15..0.85).contains(&x) && (0.2..0.8).contains(&y);
                    let c = if near && wave_dist(x, y) < 0.0225 { WHITE } else { BLUE };
                    for k in 0..3 {
                        acc[k] += c[k];
                    }
                    alpha += 1.0;
                }
            }
            let n = alpha.max(1.0);
            out.extend_from_slice(&[(acc[0] / n) as u8, (acc[1] / n) as u8, (acc[2] / n) as u8, (alpha / (N * N) as f32 * 255.0).round() as u8]);
        }
    }
    out
}

pub fn png(px: u32) -> Vec<u8> {
    let mut buf = vec![];
    let mut enc = png::Encoder::new(&mut buf, px, px);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.set_compression(png::Compression::High);
    enc.write_header().unwrap().write_image_data(&render(px)).unwrap();
    buf
}

/// ICO container with one PNG image per size (supported since Windows Vista).
pub fn ico() -> Vec<u8> {
    let images: Vec<Vec<u8>> = SIZES.iter().map(|&s| png(s)).collect();
    let mut out = vec![0, 0, 1, 0];
    out.extend_from_slice(&(SIZES.len() as u16).to_le_bytes());
    let mut offset = 6 + 16 * SIZES.len() as u32;
    for (&s, img) in SIZES.iter().zip(&images) {
        let b = if s >= 256 { 0 } else { s as u8 }; // 0 means 256
        out.extend_from_slice(&[b, b, 0, 0, 1, 0, 32, 0]);
        out.extend_from_slice(&(img.len() as u32).to_le_bytes());
        out.extend_from_slice(&offset.to_le_bytes());
        offset += img.len() as u32;
    }
    images.concat().into_iter().for_each(|b| out.push(b));
    out
}

#[test]
#[ignore]
fn make_icon() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("icon.png"), png(256)).unwrap();
    std::fs::write(dir.join("icon.ico"), ico()).unwrap();
}

/// The committed assets are what the window and the exe use: 256 px PNG and a 16–256 px ICO.
#[test]
fn icon_assets_are_valid() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
    let img = eframe::icon_data::from_png_bytes(&std::fs::read(dir.join("icon.png")).unwrap()).expect("assets/icon.png decodes");
    assert_eq!((img.width, img.height), (256, 256));
    assert!(img.rgba.chunks(4).any(|p| p[3] == 255) && img.rgba[3] == 0, "opaque inside, transparent corners");
    let ico = std::fs::read(dir.join("icon.ico")).unwrap();
    assert_eq!(&ico[..4], [0, 0, 1, 0]);
    let n = u16::from_le_bytes([ico[4], ico[5]]) as usize;
    let sizes: Vec<u32> = (0..n).map(|k| ico[6 + 16 * k] as u32).map(|b| if b == 0 { 256 } else { b }).collect();
    assert_eq!(sizes, SIZES);
}
