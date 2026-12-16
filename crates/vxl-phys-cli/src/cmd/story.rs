//! `story`：叙事不变量层 + 物理运行时的最小帧循环样板。
//!
//! 演示三件事，都是给集成方照抄的：
//! ① 每 tick 走 `Runtime::step_gated()` —— 叙事状态被判破损就**一帧都不推进**；
//! ② 剧情按声明边推进，门禁没开会明确拒绝（不 panic、不静默跳过）；
//! ③ 存档走 `vxl_story::encode` / `decode` 往返，读回来照样过审计才拿得到运行时。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{Autosave, DiskDone, FileError, Runtime, SaveDir, SaveIoError};
use vxl_story::{build, decode, encode, Beat, BeatId, Edge, Guard, StoryRunner, Tri};

/// 一块地板 + 一个落体 + 一个运动学体。
fn scene() -> Result<Scene, String> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0)).map_err(|e| e.to_string())?;
    scene
        .push(
            BodyKind::Static,
            Shape::Box {
                half: Vec3::new(6.0, 0.5, 6.0),
            },
            Vec3::new(0.0, -0.5, 0.0),
            Quat::IDENTITY,
            0.0,
        )
        .map_err(|e| e.to_string())?;
    scene
        .push(
            BodyKind::Dynamic,
            Shape::Box {
                half: Vec3::splat(0.25),
            },
            Vec3::new(0.0, 3.0, 0.0),
            Quat::IDENTITY,
            1000.0,
        )
        .map_err(|e| e.to_string())?;
    scene
        .push(
            BodyKind::Kinematic,
            Shape::Box {
                half: Vec3::splat(0.2),
            },
            Vec3::new(2.0, 1.0, 0.0),
            Quat::IDENTITY,
            0.0,
        )
        .map_err(|e| e.to_string())?;
    Ok(scene)
}

/// 三拍剧情：序章 →（开门，要「拿到钥匙」标志）→ 结局。
fn story() -> Result<StoryRunner, String> {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("见门", [BeatId(0)]),
        Beat::terminal("结局", [BeatId(1)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), vxl_story::all([vxl_story::flag(0)])),
    ];
    build(beats, edges).map_err(|e| e.to_string())
}

/// 跑 `ticks` 帧，打印末态与叙事日志摘要。
pub fn story_cmd(ticks: usize) -> Result<String, String> {
    let mut runtime = Runtime::new(scene()?).map_err(|e| e.to_string())?;
    // 存档往返：先编码、再解码（解码末步强制审计），拿回来的运行时才挂上去。
    let saved = encode(&story()?);
    let runner = decode(&saved).map_err(|e| e.to_string())?;
    runtime.attach_story(runner);

    let mut rejected = 0usize;
    // 自动存档：每 2 帧把同一份字节同时写进内存环与磁盘目录（崩溃后还在）。
    let auto_dir = std::env::temp_dir().join(format!("vxlr-cli-auto-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&auto_dir);
    let auto_store = SaveDir::open(&auto_dir, 3).map_err(|e| e.to_string())?;
    let mut autosave = Autosave::new(2);
    let mut auto_writes = 0usize;
    let mut auto_disk_errors = 0usize;
    let mut auto_skipped = 0usize;
    let mut auto_stale = 0usize;
    let mut auto_rewound = 0u32;
    for tick in 0..ticks {
        // 统一帧入口：poll 上一份 → step → 按推进后的世界决定是否排下一份。
        let report = autosave
            .frame(&mut runtime, &auto_store)
            .map_err(|e| e.to_string())?;
        if report.skipped {
            auto_skipped += 1;
        }
        auto_rewound += report.rewound;
        match report.polled {
            Some(Ok(DiskDone::Saved(_))) => auto_writes += 1,
            Some(Ok(DiskDone::Stale(_))) => auto_stale += 1,
            Some(Err(FileError::Store(_))) => auto_disk_errors += 1,
            Some(Err(err)) => return Err(err.to_string()),
            None => {}
        }
        match report.queue_error {
            Some(FileError::Store(_)) => auto_disk_errors += 1,
            Some(err) => return Err(err.to_string()),
            None => {}
        }
        match tick {
            // 第一拍：序章 → 见门（无门禁）。
            0 => {
                runtime.advance_story(0).map_err(|e| e.to_string())?;
            }
            // 第二拍前先给钥匙；没给就推进必须被拒 —— 这里刻意先不给，让门禁拒一次。
            1 => {
                if runtime.advance_story(1).is_err() {
                    rejected += 1;
                    let runner = runtime.story_mut().ok_or("story detached")?;
                    runner.set_flag(0, Tri::Open).map_err(|e| e.to_string())?;
                }
                runtime.advance_story(1).map_err(|e| e.to_string())?;
            }
            _ => {}
        }
        // 模拟真实帧间隔：给后台线程一点时间；真实引擎里这段就是下一帧的 16ms。
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    // 退出前把最后一份在飞的档等完，别让进程先走。
    match autosave.flush_disk(&mut runtime) {
        Some(Ok(DiskDone::Saved(_))) => auto_writes += 1,
        Some(Ok(DiskDone::Stale(_))) => auto_stale += 1,
        Some(Err(FileError::Store(_))) => auto_disk_errors += 1,
        Some(Err(err)) => return Err(err.to_string()),
        None => {}
    }
    // 模拟“进程退出后重启”：新运行时只拿盘上的目录，从最新一份恢复。
    let recovery = if auto_disk_errors == 0 {
        let mut reboot = Runtime::new(scene()?).map_err(|e| e.to_string())?;
        let recovered = reboot.load_newest(&auto_store).map_err(|e| e.to_string())?;
        let reboot_tick = reboot.snapshot().tick;
        let reboot_y = reboot.snapshot().body(SimId(1)).map(|b| b.position.y);
        let reboot_node = reboot.story().map(|r| r.state().cur().0);
        Some(format!(
            "重启恢复：gen {}（跳过 {} 份），tick {}，节点 {}，y {}（只拿盘上的目录）\n",
            recovered.gen,
            recovered.skipped,
            reboot_tick,
            reboot_node.unwrap_or(u32::MAX),
            reboot_y.map_or("?".to_string(), |y| format!("{y:.3}"))
        ))
    } else {
        None
    };
    let _irs = std::fs::remove_dir_all(&auto_dir);

    let (cur, epoch, breaks) = match runtime.story() {
        Some(runner) => (
            runner.state().cur().0,
            runner.state().epoch(),
            runner.audit().len(),
        ),
        None => (u32::MAX, 0, 0),
    };
    // v2 存档：把**跑过之后**的运行时（带检查点栈）再存一次，读回来验证回滚深度没丢。
    // 上面那份 `saved` 是开跑前的新档（0 份检查点），这份才是"长局中途存盘"的形状。
    let live_save = runtime.story().map(encode);
    let snapshot = runtime.snapshot();
    let bodies = snapshot.bodies.len();
    let (tick, time_s) = (snapshot.tick, snapshot.time_s);
    let mut out = String::new();
    out.push_str(&format!(
        "story: {} tick，{} 体，末态节点 {}，epoch {}，审计破损 {}，存档 {} 字节（成功往返），被拒推进 {}\n",
        ticks, bodies, cur, epoch, breaks, saved.len(), rejected
    ));
    out.push_str(&format!(
        "自动存档：{} 份（环 + 盘，后台编码，每 {} 帧，共 {} 帧；忙时跳过 {} 拍，回滚作废 {} 份，自愈回退 {} 格；歪帧跳过且不消耗间隔）\n",
        auto_writes,
        autosave.every(),
        ticks,
        auto_skipped,
        auto_stale,
        auto_rewound
    ));
    match recovery {
        Some(line) => out.push_str(&line),
        None => out.push_str(&format!(
            "盘写降级：{} 次（这一帧仍在环里，节拍照走；重启恢复不可用）\n",
            auto_disk_errors
        )),
    }
    out.push_str(&format!("末态 tick {tick}，time {time_s:.3}s\n"));
    if let Some(bytes) = live_save {
        let mut reloaded = decode(&bytes).map_err(|e| e.to_string())?;
        let depth = reloaded.checkpoints().len();
        let from = reloaded.state().cur().0;
        let to = match reloaded.rollback() {
            Ok(cp) => cp.cur().0,
            Err(_) => u32::MAX,
        };
        out.push_str(&format!(
            "存档 v2：{} 字节 / {depth} 份检查点；读档后回滚 {} → {}\n",
            bytes.len(),
            from,
            to
        ));
    }
    if breaks > 0 {
        return Err(out + "叙事破损：世界已停摆，需要回滚或补演");
    }
    // ④ 叙事与物理**一起**回滚：退一格，落体必须跟着回到「剧情还停在上一节点」的那一帧。
    let y_before = runtime.snapshot().body(SimId(1)).map(|b| b.position.y);
    let cur_before = runtime.story().map(|r| r.state().cur().0);
    match runtime.rewind() {
        Ok(cp) => {
            let y_after = runtime.snapshot().body(SimId(1)).map(|b| b.position.y);
            let cur_after = runtime.story().map(|r| r.state().cur().0);
            let (y0, y1) = match (y_before, y_after) {
                (Some(a), Some(b)) => (format!("{a:.3}"), format!("{b:.3}")),
                _ => ("?".into(), "?".into()),
            };
            out.push_str(&format!(
                "回滚 {} → {}（回到 epoch {}）：落体 y {y0} → {y1}（世界一起退回）\n",
                cur_before.unwrap_or(u32::MAX),
                cur_after.unwrap_or(u32::MAX),
                cp.epoch()
            ));
        }
        Err(err) => out.push_str(&format!("回滚失败（{err}）：两边都没动\n")),
    }
    // ⑤ 运行时存档：剧情 + 世界写进同一段字节，读回来两边一起回到那一帧。
    out.push_str(&runtime_save_round_trip(&mut runtime));
    Ok(out)
}

/// 存一次 → 把世界推远 → 读回来，用落体高度证明「世界也回来了」。
fn runtime_save_round_trip(runtime: &mut Runtime) -> String {
    let bytes = match runtime.encode_save() {
        Ok(bytes) => bytes,
        Err(err) => return format!("运行时存档失败（{err}）\n"),
    };
    let saved = runtime.snapshot().body(SimId(1)).map(|b| b.position.y);
    let tick = runtime.world().tick;
    for _ in 0..20 {
        runtime.step();
    }
    let drifted = runtime.snapshot().body(SimId(1)).map(|b| b.position.y);
    if let Err(err) = runtime.decode_save(&bytes) {
        return format!("读档失败（{err}）\n");
    }
    let loaded = runtime.snapshot().body(SimId(1)).map(|b| b.position.y);
    let (a, b, c) = match (saved, drifted, loaded) {
        (Some(a), Some(b), Some(c)) => (format!("{a:.3}"), format!("{b:.3}"), format!("{c:.3}")),
        _ => ("?".into(), "?".into(), "?".into()),
    };
    let cur = runtime.story().map_or(u32::MAX, |r| r.state().cur().0);
    let tamper = tamper_probe(&bytes, runtime);
    let ring = ring_probe(runtime);
    let disk = disk_probe(runtime);
    format!(
        "运行时存档 {} 字节（tick {tick}）：y {a} → 跑远 {b} → 读档 {c}；节点 {cur}，读回来还带 {} 份回滚历史；{tamper}；{ring}；{disk}\n",
        bytes.len(),
        runtime.save_points()
    )
}

/// 落盘演示：原子写两份档，跑远，再从目录读最新那份 —— 世界回到写档那一刻。
fn disk_probe(runtime: &mut Runtime) -> String {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxl-story-demo-{}", std::process::id()));
    let store = match SaveDir::open(&dir, 2) {
        Ok(store) => store,
        Err(err) => return format!("落盘：开目录失败（{err}）"),
    };
    // 独占：第二个写入者必须被拒，否则两边会发同一个代次、互相覆盖。
    let guard = match store.lock() {
        Ok(guard) => guard,
        Err(err) => {
            let _irs = std::fs::remove_dir_all(&dir);
            return format!("落盘：拿目录锁失败（{err}）");
        }
    };
    let second_writer = match SaveDir::open(&dir, 2) {
        Ok(store2) => match store2.lock() {
            Err(_) => "第二实例被拒",
            Ok(_) => "第二实例居然拿到了锁",
        },
        Err(_) => "第二实例开不了目录",
    };
    let first = match runtime.save_to(&store) {
        Ok(gen) => gen,
        Err(err) => {
            let _irs = std::fs::remove_dir_all(&dir);
            return format!("落盘：写档失败（{err}）");
        }
    };
    runtime.step();
    let second = match runtime.save_to(&store) {
        Ok(gen) => gen,
        Err(err) => {
            let _irs = std::fs::remove_dir_all(&dir);
            return format!("落盘：写档失败（{err}）");
        }
    };
    let saved = runtime.snapshot().body(SimId(1)).map(|b| b.position.y);
    for _ in 0..6 {
        runtime.step();
    }
    let drifted = runtime
        .snapshot()
        .body(SimId(1))
        .map_or(f32::NAN, |b| b.position.y);
    let loaded = runtime.load_newest(&store);
    // 先记下这次读档的结果：下面那段「截半再读」会把世界改到上一份去。
    let back = runtime
        .snapshot()
        .body(SimId(1))
        .map_or(f32::NAN, |b| b.position.y);
    let path = dir.join(format!("save-{second:016}.vxlr"));
    let mut extra = String::new();
    if let Ok(bytes) = std::fs::read(&path) {
        let cut = bytes.len().saturating_sub(3).max(1);
        if std::fs::write(&path, &bytes[..cut]).is_ok() {
            if let Ok(again) = runtime.load_newest(&store) {
                extra = format!(
                    "；再把最新那份截半 → 隔离 {} 份，退回 {}",
                    again.quarantined.len(),
                    again.gen
                );
            }
        }
    }
    let _irs = std::fs::remove_dir_all(&dir);
    drop(guard);
    match (loaded, saved) {
        (Ok(load), Some(saved)) => {
            format!(
                "落盘 gen {first}→{second}（{second_writer}），读回 {}：y {drifted:.3} → {back:.3}（存档时 {saved:.3}），跳过 {} 份{extra}",
                load.gen, load.skipped
            )
        }
        (Ok(load), None) => {
            format!(
                "落盘 gen {first}→{second}（{second_writer}），读回 {}{extra}",
                load.gen
            )
        }
        (Err(err), _) => format!("落盘：读档失败（{err}）"),
    }
}

/// 存档环演示：最新那份坏了，还能退到上一格 —— 坏档不等于进度全丢。
fn ring_probe(runtime: &mut Runtime) -> String {
    if runtime.push_autosave().is_err() {
        return "环：写档失败".to_string();
    }
    runtime.step();
    if runtime.push_autosave().is_err() {
        return "环：写档失败".to_string();
    }
    let newest = runtime.ring().newest_first().next().map(|(slot, _)| slot);
    if let Some(slot) = newest {
        if let Some(bytes) = runtime.ring_mut().slot_mut(slot) {
            let at = bytes.len().saturating_sub(1);
            if let Some(byte) = bytes.get_mut(at) {
                *byte ^= 1;
            }
        }
    }
    let alive = runtime.snapshot().body(SimId(1)).map(|b| b.position.y);
    match runtime.restore_newest_healthy() {
        Ok(report) => {
            let back = runtime.snapshot().body(SimId(1)).map(|b| b.position.y);
            let (alive, back) = match (alive, back) {
                (Some(a), Some(b)) => (format!("{a:.3}"), format!("{b:.3}")),
                _ => ("?".into(), "?".into()),
            };
            format!(
                "环 {} 格：最新坏 → 跳过 {} 份，y {alive} → 退回 {back}",
                runtime.ring().capacity(),
                report.skipped
            )
        }
        Err(err) => format!("环：全坏（{err}）"),
    }
}

/// 歪档演示：把第一个体位置字节的最低位翻掉，世界不许动。
///
/// `VXLR` v2 的校验和覆盖「头（除校验和）+ 载荷」，所以这种“结构还合法、内容已经歪了”
/// 的档会在落笔之前被拒 —— 玩家读到的不是半个世界，而是一条明确的错误。
fn tamper_probe(bytes: &[u8], runtime: &mut Runtime) -> String {
    const HEAD: usize = 30;
    let story_len = bytes.get(18..22).map_or(0, |raw| {
        u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]) as usize
    });
    let mut bad = bytes.to_vec();
    if let Some(slot) = bad.get_mut(HEAD + story_len) {
        *slot ^= 1;
    }
    match runtime.decode_save(&bad) {
        Ok(()) => "翻掉一位 → 竟然通过（不该发生）".to_string(),
        Err(SaveIoError::Checksum { .. }) => "翻掉一位 → 校验和不符，拒".to_string(),
        Err(err) => format!("翻掉一位 → 拒（{err}）"),
    }
}
