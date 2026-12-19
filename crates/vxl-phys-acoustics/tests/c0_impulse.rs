//! C0 impulse → C1 参考渲染（BSHSQ 侧入口）判据：与 `yue` golden 逐样本一致。

#![forbid(unsafe_code)]

use vxl_phys_acoustics::audio;
use vxl_phys_acoustics::c0::{render_c0_impulses, C0Impulse};

const FS: u32 = 48_000;
const FRAMES: usize = 48_000;

fn render(events: &[C0Impulse]) -> Vec<u8> {
    match render_c0_impulses(FS, FRAMES, events) {
        Ok(clip) => audio::wav_bytes(&clip),
        Err(_) => Vec::new(),
    }
}

fn pcm_at(wav: &[u8], index: usize) -> i16 {
    let offset = 44 + index * 2;
    i16::from_le_bytes([wav[offset], wav[offset + 1]])
}

#[test]
fn c0_unit_impulse_matches_yue_reference() {
    let wav = render(&[C0Impulse {
        frame: 0,
        energy: 1.0,
    }]);
    assert_eq!(pcm_at(&wav, 0), 8192);
    assert!(wav[46..].iter().all(|&b| b == 0));
}

#[test]
fn c0_delayed_and_double_match_yue_reference() {
    let delayed = render(&[C0Impulse {
        frame: 480,
        energy: 1.0,
    }]);
    assert!(delayed[44..44 + 480 * 2].iter().all(|&b| b == 0));
    assert_eq!(pcm_at(&delayed, 480), 8192);

    let double = render(&[
        C0Impulse {
            frame: 0,
            energy: 1.0,
        },
        C0Impulse {
            frame: 0,
            energy: 1.0,
        },
    ]);
    assert_eq!(pcm_at(&double, 0), 16_384);
}

#[test]
fn c0_silent_is_zero_and_invalid_events_are_rejected() {
    let silent = render(&[C0Impulse {
        frame: 0,
        energy: 0.0,
    }]);
    assert!(silent[44..].iter().all(|&b| b == 0));

    assert!(render_c0_impulses(
        FS,
        FRAMES,
        &[C0Impulse {
            frame: FRAMES,
            energy: 1.0,
        }],
    )
    .is_err());
    assert!(render_c0_impulses(
        FS,
        FRAMES,
        &[C0Impulse {
            frame: 0,
            energy: 1.5,
        }],
    )
    .is_err());
    assert!(render_c0_impulses(
        FS,
        FRAMES,
        &[
            C0Impulse {
                frame: 480,
                energy: 1.0,
            },
            C0Impulse {
                frame: 0,
                energy: 1.0,
            },
        ],
    )
    .is_err());
}
