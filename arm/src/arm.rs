use std::net::SocketAddr;

pub const JOINT_COUNT: usize = 6;
const CONTROL_PERIOD_SEC: f32 = 1.0 / 30.0;
const BASE_MAX_STEP_DEG: f32 = 0.8;
// 100% means a useful 24 deg/s; 300% reaches 72 deg/s.
const BASE_MAX_VELOCITY_DEG_S: f32 = 24.0;
const MIN_SPEED_SCALE: f32 = 0.1;
const MAX_SPEED_SCALE: f32 = 3.0;

#[derive(Copy, Clone)]
pub struct ArmConfig {
    pub servo_channels: [u8; JOINT_COUNT],
    pub home_position_deg: [f32; JOINT_COUNT],
    pub direction_signs: [f32; JOINT_COUNT],
    pub angle_offsets_deg: [f32; JOINT_COUNT],
    pub min_angle_deg: [f32; JOINT_COUNT],
    pub max_angle_deg: [f32; JOINT_COUNT],
    pub servo_min_deg: [f32; JOINT_COUNT],
    pub servo_max_deg: [f32; JOINT_COUNT],
    pub servo_pulse_min_us: [f32; JOINT_COUNT],
    pub servo_pulse_max_us: [f32; JOINT_COUNT],
    pub fixed_output_channels: [u8; 1],
    pub fixed_output_angles_deg: [f32; 1],
}

pub const ARM_CONFIG: ArmConfig = ArmConfig {
    servo_channels: [0, 1, 2, 3, 4, 5],
    home_position_deg: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    // 实车实测（2026-11-29，项目主人通电确认）：五个机械臂关节统一是「URDF/Fusion
    // 正方向 = 舵机角度增大」。初版这里给 J1/J2 写了 -1，那只是初始化项目时的推测、
    // 从未实测，结果实车 J1/J2 与 Fusion 相反、J3/J4/J5 一致。全部取 +1。
    // 2026-12-06 新增的云台关节沿用同一约定（角度增大 = 低头）。
    // 翻转只改运动方向：joint 0° 仍映射到 offset=90°，所以使能时保持上电姿态不受影响。
    direction_signs: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    angle_offsets_deg: [90.0, 90.0, 90.0, 90.0, 90.0, 90.0],
    // joint_6 = 摄像头云台俯仰，机械限位 0~28°。网页可经 set_joint_limits 覆盖。
    min_angle_deg: [-90.0, -90.0, -90.0, -90.0, -90.0, 0.0],
    max_angle_deg: [90.0, 90.0, 90.0, 90.0, 90.0, 28.0],
    servo_min_deg: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    servo_max_deg: [180.0, 180.0, 180.0, 180.0, 180.0, 180.0],
    servo_pulse_min_us: [500.0, 500.0, 500.0, 500.0, 500.0, 500.0],
    servo_pulse_max_us: [2500.0, 2500.0, 2500.0, 2500.0, 2500.0, 2500.0],
    fixed_output_channels: [12],
    fixed_output_angles_deg: [90.0],
};

#[derive(Clone, Copy, Debug)]
struct MotionPlan {
    start_deg: [f32; JOINT_COUNT],
    goal_deg: [f32; JOINT_COUNT],
    step_index: u32,
    steps_total: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct TelemetryState {
    pub seq: u64,
    pub current_deg: [f32; JOINT_COUNT],
    pub target_deg: [f32; JOINT_COUNT],
    pub speed_scale: f32,
    pub startup_calibrated: bool,
    pub startup_deg: [f32; JOINT_COUNT],
    pub min_angle_deg: [f32; JOINT_COUNT],
    pub max_angle_deg: [f32; JOINT_COUNT],
    pub output_enabled: bool,
    pub holding: bool,
    pub plan_steps_left: u32,
    pub rejected_goals: u32,
    pub max_cycle_ms: u32,
}

pub struct SharedArmState {
    config: &'static ArmConfig,
    pub current_deg: [f32; JOINT_COUNT],
    target_deg: [f32; JOINT_COUNT],
    speed_scale: f32,
    command_seq: u64,
    motion_plan: Option<MotionPlan>,
    pub last_peer: Option<SocketAddr>,
    startup_calibrated: bool,
    startup_deg: [f32; JOINT_COUNT],
    min_angle_deg: [f32; JOINT_COUNT],
    max_angle_deg: [f32; JOINT_COUNT],
    /// 上电后默认关闭：未收到显式使能前不向舵机写任何角度。
    output_enabled: bool,
    /// 最近一次动作是否已被 stop 或目标超时原地冻结。
    holding: bool,
    rejected_goals: u32,
    max_cycle_ms: u32,
}

impl SharedArmState {
    pub fn new(config: &'static ArmConfig, startup_pose: [f32; JOINT_COUNT], startup_calibrated: bool) -> Self {
        Self {
            config,
            current_deg: startup_pose,
            target_deg: startup_pose,
            speed_scale: 1.0,
            command_seq: 0,
            motion_plan: None,
            last_peer: None,
            startup_calibrated,
            startup_deg: startup_pose,
            min_angle_deg: config.min_angle_deg,
            max_angle_deg: config.max_angle_deg,
            output_enabled: false,
            holding: false,
            rejected_goals: 0,
            max_cycle_ms: 0,
        }
    }

    /// 显式使能输出。返回是否由关闭变为使能。
    ///
    /// 使能本身不产生运动：`current_deg` 此时等于上电姿态，固件只是把
    /// 这个姿态写进舵机。所以操作员必须先手动把臂摆到该姿态附近。
    pub fn enable_output(&mut self) -> bool {
        if self.output_enabled {
            return false;
        }
        self.output_enabled = true;
        self.holding = false;
        true
    }

    /// 取消在途轨迹并原地冻结，同时保持力矩。
    ///
    /// 这是失联、急停和「停止」共用的语义：目标收敛到当前位置，之后
    /// 固件继续输出同一角度，机械臂停住而不是掉下来。
    pub fn hold(&mut self) -> bool {
        let cancelled = self.motion_plan.is_some();
        self.motion_plan = None;
        self.target_deg = self.current_deg;
        if cancelled {
            self.holding = true;
        }
        cancelled
    }

    /// 取消在途轨迹并撤掉舵机脉冲（松轴）。返回是否撤销了在途动作。
    pub fn release_output(&mut self) -> bool {
        let cancelled = self.hold();
        self.output_enabled = false;
        self.holding = false;
        cancelled
    }

    pub fn output_enabled(&self) -> bool {
        self.output_enabled
    }

    /// 记录一次控制循环耗时，保留最大值供验收读取。
    pub fn note_cycle(&mut self, elapsed_ms: u32) {
        if elapsed_ms > self.max_cycle_ms {
            self.max_cycle_ms = elapsed_ms;
        }
    }

    pub fn set_startup_pose(&mut self, pose: [f32; JOINT_COUNT]) {
        self.startup_deg = self.clamp_pose(pose);
        self.startup_calibrated = true;
    }

    /// 是否已经有一份记忆姿态（NVS 里读到过，或本次运行保存过）。
    pub fn startup_calibrated(&self) -> bool {
        self.startup_calibrated
    }

    /// 当前姿态与已记忆的上电姿态是否相差超过 `epsilon_deg`。
    ///
    /// 用于自动记忆前判断要不要写 flash：没变就不写，避免反复擦写。
    pub fn pose_differs_from_startup(&self, epsilon_deg: f32) -> bool {
        (0..JOINT_COUNT).any(|i| (self.current_deg[i] - self.startup_deg[i]).abs() > epsilon_deg)
    }

    /// 没有在途轨迹，即机械臂已经停在目标上。
    pub fn settled(&self) -> bool {
        self.motion_plan.is_none()
    }

    pub fn set_joint_limits(&mut self, minimum: [f32; JOINT_COUNT], maximum: [f32; JOINT_COUNT]) -> bool {
        if (0..JOINT_COUNT).any(|i| !minimum[i].is_finite() || !maximum[i].is_finite() || minimum[i] >= maximum[i]) { return false; }
        self.min_angle_deg = minimum;
        self.max_angle_deg = maximum;
        self.startup_deg = self.clamp_pose(self.startup_deg);
        self.target_deg = self.clamp_pose(self.target_deg);
        self.current_deg = self.clamp_pose(self.current_deg);
        self.motion_plan = Some(MotionPlan::new(self.current_deg, self.target_deg, self.speed_scale));
        true
    }

    fn clamp_pose(&self, pose: [f32; JOINT_COUNT]) -> [f32; JOINT_COUNT] {
        core::array::from_fn(|i| clamp(pose[i], self.min_angle_deg[i], self.max_angle_deg[i]))
    }

    pub fn clamp_to_joint_limits(&self, pose: [f32; JOINT_COUNT]) -> [f32; JOINT_COUNT] { self.clamp_pose(pose) }

    /// 接受一个目标。未使能时拒绝并计数，返回是否被接受。
    pub fn apply_goal(
        &mut self,
        positions_deg: [f32; JOINT_COUNT],
        speed_scale: Option<f32>,
        seq: Option<u64>,
    ) -> bool {
        if !self.output_enabled {
            self.rejected_goals = self.rejected_goals.saturating_add(1);
            return false;
        }

        let previous_speed_scale = self.speed_scale;
        if let Some(value) = speed_scale {
            self.speed_scale = clamp(value, MIN_SPEED_SCALE, MAX_SPEED_SCALE);
        }

        let mut target = [0.0; JOINT_COUNT];
        for index in 0..JOINT_COUNT {
            target[index] = clamp(
                positions_deg[index],
                self.min_angle_deg[index],
                self.max_angle_deg[index],
            );
        }

        // Web real-time mode repeats goals periodically. Keep the in-flight
        // trajectory when a repeated goal has not changed.
        if target == self.target_deg {
            if self.speed_scale != previous_speed_scale && self.motion_plan.is_some() {
                self.motion_plan = Some(MotionPlan::new(self.current_deg, target, self.speed_scale));
            }
            return true;
        }

        self.target_deg = target;
        self.command_seq = seq.unwrap_or_else(|| self.command_seq.wrapping_add(1));
        self.holding = false;

        let plan = MotionPlan::new(self.current_deg, self.target_deg, self.speed_scale);
        if plan.steps_total == 0 {
            self.current_deg = self.target_deg;
            self.motion_plan = None;
        } else {
            self.motion_plan = Some(plan);
        }
        true
    }

    pub fn set_speed_scale(&mut self, value: f32) {
        self.speed_scale = clamp(value, MIN_SPEED_SCALE, MAX_SPEED_SCALE);
        if self.motion_plan.is_some() {
            self.motion_plan = Some(MotionPlan::new(
                self.current_deg,
                self.target_deg,
                self.speed_scale,
            ));
        }
    }

    pub fn set_last_peer(&mut self, peer: SocketAddr) {
        self.last_peer = Some(peer);
    }

    pub fn step(&mut self) -> bool {
        let Some(mut plan) = self.motion_plan else {
            return false;
        };

        if let Some(next) = plan.next() {
            self.current_deg = next;
        }

        if plan.is_complete() {
            self.current_deg = self.target_deg;
            self.motion_plan = None;
        } else {
            self.motion_plan = Some(plan);
        }

        true
    }

    pub fn telemetry(&self) -> TelemetryState {
        TelemetryState {
            seq: self.command_seq,
            current_deg: self.current_deg,
            target_deg: self.target_deg,
            speed_scale: self.speed_scale,
            startup_calibrated: self.startup_calibrated,
            startup_deg: self.startup_deg,
            min_angle_deg: self.min_angle_deg,
            max_angle_deg: self.max_angle_deg,
            output_enabled: self.output_enabled,
            holding: self.holding,
            plan_steps_left: self
                .motion_plan
                .map(|plan| plan.steps_total.saturating_sub(plan.step_index))
                .unwrap_or(0),
            rejected_goals: self.rejected_goals,
            max_cycle_ms: self.max_cycle_ms,
        }
    }
}

impl ArmConfig {
    pub fn joint_to_servo_angle(&self, index: usize, joint_deg: f32) -> f32 {
        let signed = joint_deg * self.direction_signs[index];
        clamp(
            signed + self.angle_offsets_deg[index],
            self.servo_min_deg[index],
            self.servo_max_deg[index],
        )
    }
}

impl MotionPlan {
    fn new(start_deg: [f32; JOINT_COUNT], goal_deg: [f32; JOINT_COUNT], speed_scale: f32) -> Self {
        let mut max_travel = 0.0_f32;
        for index in 0..JOINT_COUNT {
            max_travel = max_travel.max((goal_deg[index] - start_deg[index]).abs());
        }

        if max_travel <= 1e-6 {
            return Self {
                start_deg,
                goal_deg,
                step_index: 0,
                steps_total: 0,
            };
        }

        let max_step_deg = (BASE_MAX_STEP_DEG * speed_scale).max(1e-6);
        let max_velocity_deg_s = (BASE_MAX_VELOCITY_DEG_S * speed_scale).max(1e-6);
        let step_limited = (max_travel / max_step_deg).ceil().max(1.0);
        let duration_sec = (max_travel / max_velocity_deg_s).max(CONTROL_PERIOD_SEC);
        let velocity_limited = (duration_sec / CONTROL_PERIOD_SEC).ceil().max(1.0);
        let steps_total = step_limited.max(velocity_limited) as u32;

        Self {
            start_deg,
            goal_deg,
            step_index: 0,
            steps_total,
        }
    }

    fn next(&mut self) -> Option<[f32; JOINT_COUNT]> {
        if self.steps_total == 0 || self.step_index >= self.steps_total {
            return None;
        }

        self.step_index += 1;
        let ratio = self.step_index as f32 / self.steps_total as f32;
        let eased = 0.5 - 0.5 * (core::f32::consts::PI * ratio).cos();
        let mut positions = [0.0; JOINT_COUNT];
        for index in 0..JOINT_COUNT {
            positions[index] =
                self.start_deg[index] + (self.goal_deg[index] - self.start_deg[index]) * eased;
        }

        Some(positions)
    }

    fn is_complete(&self) -> bool {
        self.steps_total == 0 || self.step_index >= self.steps_total
    }
}

fn clamp(value: f32, minimum: f32, maximum: f32) -> f32 {
    value.max(minimum).min(maximum)
}
