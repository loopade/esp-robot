use serde::Serialize;

use crate::arm::{TelemetryState, JOINT_COUNT};

#[derive(Debug, Serialize)]
pub struct JointStatePacket {
    pub r#type: &'static str,
    pub seq: u64,
    pub current_deg: [f32; JOINT_COUNT],
    pub target_deg: [f32; JOINT_COUNT],
    pub speed_scale: f32,
    pub startup_calibrated: bool,
    pub startup_deg: [f32; JOINT_COUNT],
    pub min_angle_deg: [f32; JOINT_COUNT],
    pub max_angle_deg: [f32; JOINT_COUNT],
    /// 是否已收到显式使能；false 时固件不向舵机写脉冲。
    pub output_enabled: bool,
    /// 是否因 stop 或目标超时原地冻结（继续输出同一角度）。
    pub holding: bool,
    pub plan_steps_left: u32,
    /// 未使能期间被拒绝的目标数，用来区分「没收到」和「收到了但没使能」。
    pub rejected_goals: u32,
    /// 控制循环单次最长耗时，用于实测调度延迟。
    pub max_cycle_ms: u32,
}

impl From<TelemetryState> for JointStatePacket {
    fn from(value: TelemetryState) -> Self {
        Self {
            r#type: "joint_state",
            seq: value.seq,
            current_deg: value.current_deg,
            target_deg: value.target_deg,
            speed_scale: value.speed_scale,
            startup_calibrated: value.startup_calibrated,
            startup_deg: value.startup_deg,
            min_angle_deg: value.min_angle_deg,
            max_angle_deg: value.max_angle_deg,
            output_enabled: value.output_enabled,
            holding: value.holding,
            plan_steps_left: value.plan_steps_left,
            rejected_goals: value.rejected_goals,
            max_cycle_ms: value.max_cycle_ms,
        }
    }
}
