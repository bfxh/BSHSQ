//! **C0 impulse 事件 → C1 参考渲染**（离线桥，确定性参考脉冲）。
//!
//! 只做一件事：把已经过 C0 字段语义约束的 `(frame, energy)` 事件按 `yue` 参考桥的
//! 定标渲染成单声道 `Clip`：每个事件在 `frame` 处贡献 `energy * 0.25`（Q31 定点），
//! 同帧累加、出口钳到 `[-1, 1]`。它不是物理声学模型，不改变 A1–A10 的传播/渲染语义；
//! JSONL/manifest/checksum 的严格校验由 `scripts/validate_c0.py` 与调用方负责。

use crate::audio::Clip;

/// 参考脉冲峰值因子（`energy = 1.0` 时线性幅度为 `0.25`，PCM16 样本 `8192`）。
pub const REFERENCE_PEAK: f32 = 0.25;

/// 单声道 PCM16 帧数上限（与 C0 契约一致，防畸形输入触发超大分配）。
pub const MAX_FRAME_COUNT: usize = 10_000_000;

const Q31_ONE: i64 = 1 << 30;

/// 一条 C0 impulse 事件的最小渲染视图（帧号 + 归一化能量）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct C0Impulse {
    /// 0 基样本帧号，必须小于 `frame_count`。
    pub frame: usize,
    /// 归一化能量，有限且在 `0.0..=1.0`。
    pub energy: f32,
}

/// 把事件按 `yue` 参考桥的 Q31 定标渲染为 PCM16 等价的浮点 `Clip`。
///
/// 校验顺序：`sample_rate` 范围 → `frame_count` 上限 → 逐事件的 `frame` 范围、
/// `energy` 有限/范围、`frame` 非降序。`Clip.samples` 每个值都是 `i16 / 32768`
/// 可精确表示的量，交给 [`crate::audio::wav_bytes`] 写盘与 `yue` 的 `Wav` 逐字节一致。
pub fn render_c0_impulses(
    sample_rate: u32,
    frame_count: usize,
    events: &[C0Impulse],
) -> Result<Clip, String> {
    if sample_rate == 0 || sample_rate > 192_000 {
        return Err(format!("C0 sample_rate 非法: {sample_rate}"));
    }
    if frame_count > MAX_FRAME_COUNT {
        return Err(format!("C0 frame_count 超过上限: {frame_count}"));
    }
    let mut acc = vec![0i64; frame_count];
    let mut previous: Option<usize> = None;
    for event in events {
        if event.frame >= frame_count {
            return Err(format!("C0 frame 越界: {} >= {frame_count}", event.frame));
        }
        if !event.energy.is_finite() || !(0.0..=1.0).contains(&event.energy) {
            return Err(format!("C0 energy 非法: {}", event.energy));
        }
        if let Some(prev) = previous {
            if event.frame < prev {
                return Err(format!(
                    "C0 事件未按 frame 非降序: {prev} -> {}",
                    event.frame
                ));
            }
        }
        previous = Some(event.frame);
        acc[event.frame] += q31_from_f32(event.energy * REFERENCE_PEAK);
    }
    let samples = acc
        .into_iter()
        .map(|value| {
            let q = value.clamp(-Q31_ONE, Q31_ONE);
            let pcm = (q >> 15).clamp(-32_768, 32_767) as i32;
            pcm as f32 / 32_768.0
        })
        .collect();
    Ok(Clip {
        sample_rate,
        samples,
    })
}

/// 与 `yue-core::Q31::from_f32` 同口径：乘 `2^30` 四舍五入并饱和到 `[-ONE, ONE]`。
fn q31_from_f32(x: f32) -> i64 {
    let scaled = (x * Q31_ONE as f32).round();
    if scaled >= Q31_ONE as f32 {
        Q31_ONE
    } else if scaled <= -(Q31_ONE as f32) {
        -Q31_ONE
    } else {
        scaled as i64
    }
}
