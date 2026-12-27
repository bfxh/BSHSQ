//! 叙事接入：把 `vxl-story` 的放行判定挂到运动学驱动上。
//!
//! 叙事层不参与求解，只当闸用：剧情到了终态、或状态被审计判为破损，
//! 玩家驱动（`set_kinematic_*`）一律拒绝；自由体照常落、照常滚 ——
//! 物理不会因为剧情停下，但“人能推的东西”被剧情卡住。
//!
//! 正常路径零开销：`live` 是缓存，只有接上新档、动过叙事状态之后才重算一次审计。

use vxl_story::{Step, StoryRunner};

use crate::RuntimeError;

/// 运行时里的叙事层。
pub(crate) struct StoryLink {
    runner: Option<StoryRunner>,
    /// 缓存：审计为空且当前节点非终态。任何可能改变它的操作都置 `false`。
    live: bool,
}

impl StoryLink {
    pub(crate) fn empty() -> Self {
        Self {
            runner: None,
            live: true,
        }
    }

    pub(crate) fn attach(&mut self, runner: StoryRunner) {
        self.runner = Some(runner);
        self.live = false;
    }

    pub(crate) fn detach(&mut self) {
        self.runner = None;
        self.live = true;
    }

    pub(crate) fn runner(&self) -> Option<&StoryRunner> {
        self.runner.as_ref()
    }

    pub(crate) fn runner_mut(&mut self) -> Option<&mut StoryRunner> {
        self.live = false;
        self.runner.as_mut()
    }

    /// 叙事放行闸。没接叙事层时恒放行。
    pub(crate) fn ensure_live(&mut self) -> Result<(), RuntimeError> {
        if self.live {
            return Ok(());
        }
        let verdict = match &self.runner {
            None => Ok(()),
            Some(runner) => {
                let breaks = runner.audit();
                if !breaks.is_empty() {
                    Err(RuntimeError::StoryDamaged(breaks.len()))
                } else {
                    let cur = runner.state().cur();
                    if runner.graph().is_terminal(cur) {
                        Err(RuntimeError::StoryFrozen(cur))
                    } else {
                        Ok(())
                    }
                }
            }
        };
        if verdict.is_ok() {
            self.live = true;
        }
        verdict
    }

    /// 当前状态的破损条数（0 = 健康）。**不看缓存**：这是每帧闸用的，宁可多算一次审计。
    pub(crate) fn damaged(&self) -> usize {
        match &self.runner {
            None => 0,
            Some(runner) => runner.audit().len(),
        }
    }

    /// 推进一格。被拒的原因由叙事层写进自己的日志，这里只转成运行时错误。
    pub(crate) fn advance(&mut self, edge: u32) -> Result<Step, RuntimeError> {
        self.live = false;
        let runner = match self.runner.as_mut() {
            Some(runner) => runner,
            None => return Err(RuntimeError::NoStory),
        };
        runner.advance(edge).map_err(RuntimeError::StoryRejected)
    }
}
