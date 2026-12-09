//! Generator of `assets/icon.png` (256 px) and `assets/icon.ico` (16–256 px): a lightning bolt and
//! a sine wave on a schematic-blue rounded square, in the app's palette. Regenerate with
//! `cargo test -p stormsheet --release make_icon -- --ignored`.

use std::f32::consts::TAU;

const SIZES: [u32; 7] = [16, 24, 32, 48, 64, 128, 256];
const BOLT: [(f32, f32); 6] = [(0.60, 0.12), (0.28, 0.54), (0.47, 0.54), (0.40, 0.74), (0.72, 0.40), (0.53, 0.40)];

fn lerp(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

/// Signed distance to a rounded square of half-size `h` and corner radius `r`, centred at (0.5, 0.5).
fn rounded_square(x: f32, y: f32, h: f32, r: f32) -> f32 {
    let (qx, qy) = ((x - 0.5).abs() - (h - r), (y - 0.5).abs() - (h - r));
    qx.max(0.0).hypot(qy.max(0.0)) + qx.max(qy).min(0.0) - r
}

fn in_bolt(x: f32, y: f32) -> bool {
    let mut inside = false;
    for i in 0..BOLT.len() {
        let ((x0, y0), (x1, y1)) = (BOLT[i], BOLT[(i + 1) % BOLT.len()]);
        if (y0 > y) != (y1 > y) && x < x0 + (y - y0) / (y1 - y0) * (x1 - x0) {
            inside = !inside;
        }
    }
    inside
}

fn wave_y(x: f32) -> f32 {
    0.83 + 0.04 * ((x - 0.17) / 0.66 * 2.0 * TAU).sin()
}

/// Whether (x, y) is within `half` of the sine wave (sampled, the slope is gentle).
fn on_wave(x: f32, y: f32, half: f32) -> bool {
    if !(0.17..=0.83).contains(&x) || (y - 0.83).abs() > 0.1 {
        return false;
    }
    (0..=24).any(|k| {
        let sx = x + (k as f32 - 12.0) * 0.004;
        (sx - x).hypot(wave_y(sx) - y) < half
    })
}

/// Straight RGBA of the icon at `px` × `px` (3 × 3 supersampling).
pub fn render(px: u32) -> Vec<u8> {
    const N: u32 = 3;
    let (bg_top, bg_bot, blue, yellow, green) = ([38.0, 46.0, 60.0], [16.0, 19.0, 25.0], [90.0, 175.0, 255.0], [245.0, 215.0, 110.0], [70.0, 200.0, 120.0]);
    let mut out = Vec::with_capacity((px * px * 4) as usize);
    for j in 0..px {
        for i in 0..px {
            let (mut acc, mut alpha) = ([0.0f32; 3], 0.0f32);
            for sj in 0..N {
                for si in 0..N {
                    let x = (i as f32 + (si as f32 + 0.5) / N as f32) / px as f32;
                    let y = (j as f32 + (sj as f32 + 0.5) / N as f32) / px as f32;
                    let d = rounded_square(x, y, 0.46, 0.2);
                    if d > 0.0 {
                        continue;
                    }
                    let c = if in_bolt(x, y) {
                        yellow
                    } else if on_wave(x, y, 0.022) {
                        green
                    } else if d > -0.03 {
                        blue
                    } else {
                        lerp(bg_top, bg_bot, y)
                    };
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
