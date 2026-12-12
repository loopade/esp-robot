//! 机械臂控制循环：命令解析、轨迹推进、失联冻结、遥测。
//!
//! 这一份被两个固件共用：独立固件 `arm/src/main.rs` 与合并固件
//! `chassis`（通过 `#[path]` 引入）。只改这里，不要再复制第二份。

use std::io::ErrorKind;
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use embassy_time::Timer;
use esp_idf_hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_hal::units::FromValueType as _;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};

use crate::arm::{SharedArmState, ARM_CONFIG, JOINT_COUNT};
use crate::pca9685;
use crate::protocol::JointStatePacket;

const UDP_BIND_ADDR: &str = "0.0.0.0:8888";
const CONTROL_LOOP_PERIOD: Duration = Duration::from_millis(33);
const TELEMETRY_INTERVAL: Duration = Duration::from_millis(100);
const DISCOVERY_INTERVAL: Duration = Duration::from_secs(1);
const TELEMETRY_MULTICAST: &str = "239.255.42.99:4211";
const PCA9685_ADDRESS: u8 = 0x40;

/// 最后一个有效目标之后仍需推进轨迹的时限。
///
/// 位置目标本身就是心跳：网页在按住/发送期间每 100 ms 重发同一个目标。
/// 超过这个时限没有新目标，固件就把目标收敛到当前位置并继续输出同一角度，
/// 机械臂停在原地保持力矩，而不是把剩余轨迹盲走完。
const GOAL_TIMEOUT: Duration = Duration::from_millis(400);

/// 静止多久之后把当前姿态自动记成下次上电姿态。
///
/// 舵机是开环的（PCA9685 只发脉冲，没有位置反馈），所以「静止」只能由固件
/// 自己判断：输出已使能、没有在途轨迹、且这么久没有产生过位移。断电重启后
/// 收到 `enable` 就会把这个姿态写进舵机。
const AUTO_SAVE_IDLE: Duration = Duration::from_secs(60);

/// 姿态变化小于这个量就不重写 NVS，避免同一块 flash 被反复擦写。
const AUTO_SAVE_EPSILON_DEG: f32 = 0.5;

#[derive(Default, Clone, Copy)]
struct Events {
    goal: bool,
    enable: bool,
    release: bool,
    stop: bool,
}

impl Events {
    fn merge(&mut self, other: Events) {
        self.goal |= other.goal;
        self.enable |= other.enable;
        self.release |= other.release;
        self.stop |= other.stop;
    }
}

/// 读取 NVS 姿态。旧固件只存 5 个 f32，新增关节用配置默认值补齐，
/// 避免改关节数后丢失已标定的上电姿态。
fn load_startup_pose(nvs: &EspNvs<esp_idf_svc::nvs::NvsDefault>) -> (bool, [f32; JOINT_COUNT]) {
    let mut blob = [0_u8; JOINT_COUNT * 4];
    match nvs.get_blob("startup", &mut blob) {
        Ok(Some(data)) if data.len() >= 4 && data.len() % 4 == 0 => {
            let mut pose = ARM_CONFIG.home_position_deg;
            for (value, chunk) in pose.iter_mut().zip(data.chunks_exact(4)) {
                *value = f32::from_le_bytes(chunk.try_into().unwrap());
            }
            if pose.iter().all(|value| value.is_finite()) {
                return (true, pose);
            }
        }
        _ => {}
    }
    (false, ARM_CONFIG.home_position_deg)
}

/// 读取 NVS 限位。兼容旧的 5 关节 blob；未覆盖的关节沿用配置默认值。
fn load_joint_limits(
    nvs: &EspNvs<esp_idf_svc::nvs::NvsDefault>,
) -> ([f32; JOINT_COUNT], [f32; JOINT_COUNT]) {
    let mut blob = [0_u8; JOINT_COUNT * 8];
    if let Ok(Some(data)) = nvs.get_blob("joint_limits", &mut blob) {
        if data.len() >= 8 && data.len() % 8 == 0 {
            let stored_count = data.len() / 8;
            let max_offset = data.len() / 2;
            let mut minimum = ARM_CONFIG.min_angle_deg;
            let mut maximum = ARM_CONFIG.max_angle_deg;
            for i in 0..stored_count.min(JOINT_COUNT) {
                minimum[i] = f32::from_le_bytes(data[i * 4..i * 4 + 4].try_into().unwrap());
                maximum[i] = f32::from_le_bytes(
                    data[max_offset + i * 4..max_offset + i * 4 + 4]
                        .try_into()
                        .unwrap(),
                );
            }
            if minimum
                .iter()
                .zip(maximum.iter())
                .all(|(low, high)| low.is_finite() && high.is_finite() && low < high)
            {
                return (minimum, maximum);
            }
        }
    }
    (ARM_CONFIG.min_angle_deg, ARM_CONFIG.max_angle_deg)
}

pub async fn run(
    nvs_partition: EspDefaultNvsPartition,
    i2c0: esp_idf_hal::i2c::I2C0,
    gpio21: esp_idf_hal::gpio::Gpio21,
    gpio22: esp_idf_hal::gpio::Gpio22,
) -> Result<()> {
    let i2c_config = I2cConfig::new().baudrate(100.kHz().into());
    let i2c = I2cDriver::new(i2c0, gpio21, gpio22, &i2c_config)
        .context("failed to initialize I2C0 on GPIO21/GPIO22")?;
    let pwm = pca9685::Pca9685::new(i2c, PCA9685_ADDRESS, 50.0)
        .context("failed to initialize PCA9685")?;

    let nvs = EspNvs::new(nvs_partition, "arm_pose", true)
        .context("failed to open arm pose NVS namespace")?;
    let (calibrated, startup_pose) = load_startup_pose(&nvs);
    if calibrated {
        log::info!("loaded saved startup arm pose: {:?}", startup_pose);
    } else {
        log::info!("no saved startup arm pose; using configured home pose");
    }

    let (minimum, maximum) = load_joint_limits(&nvs);
    let mut state = SharedArmState::new(&ARM_CONFIG, startup_pose, calibrated);
    let _ = state.set_joint_limits(minimum, maximum);
    let socket = UdpSocket::bind(UDP_BIND_ADDR)
        .with_context(|| format!("failed to bind {UDP_BIND_ADDR}"))?;
    socket
        .set_nonblocking(true)
        .context("failed to switch UDP socket to nonblocking mode")?;
    log::info!("listening for arm commands on udp://{UDP_BIND_ADDR}");

    control_loop(pwm, socket, state, nvs).await;
}

fn receive_pending_commands(
    socket: &UdpSocket,
    state: &mut SharedArmState,
    nvs: &mut EspNvs<esp_idf_svc::nvs::NvsDefault>,
) -> Events {
    let mut buffer = [0_u8; 1024];
    let mut events = Events::default();

    loop {
        match socket.recv_from(&mut buffer) {
            Ok((size, peer)) => events.merge(handle_command(&buffer[..size], peer, state, nvs)),
            Err(error) if error.kind() == ErrorKind::WouldBlock => break,
            Err(error) => {
                log::error!("udp receive failed: {error}");
                break;
            }
        }
    }

    events
}

fn handle_command(
    packet: &[u8],
    peer: SocketAddr,
    state: &mut SharedArmState,
    nvs: &mut EspNvs<esp_idf_svc::nvs::NvsDefault>,
) -> Events {
    let text = match core::str::from_utf8(packet) {
        Ok(value) => value,
        Err(_) => return Events::default(),
    };

    if text.contains("\"type\":\"enable\"") {
        // 就地使能，保证同一批里紧跟的目标包能被接受。
        if state.enable_output() {
            log::info!("servo output enabled; holding pose {:?}", state.current_deg);
        }
        return Events {
            enable: true,
            ..Events::default()
        };
    }
    if text.contains("\"type\":\"release\"") {
        return Events {
            release: true,
            ..Events::default()
        };
    }
    if text.contains("\"type\":\"stop\"") {
        return Events {
            stop: true,
            ..Events::default()
        };
    }

    if text.contains("\"type\":\"set_startup_pose\"") {
        if let Some(radians) = extract_positions(text) {
            let values = radians.map(f32::to_degrees);
            if store_startup_pose(nvs, state, values) {
                log::info!("saved startup arm pose: {:?}", values);
            }
        }
        return Events::default();
    }
    if text.contains("\"type\":\"set_joint_limits\"") {
        let Some(minimum) = extract_array(text, "min_deg") else {
            return Events::default();
        };
        let Some(maximum) = extract_array(text, "max_deg") else {
            return Events::default();
        };
        if minimum
            .iter()
            .zip(maximum.iter())
            .any(|(min, max)| min >= max)
        {
            return Events::default();
        }
        let mut bytes = [0_u8; JOINT_COUNT * 8];
        for i in 0..JOINT_COUNT {
            bytes[i * 4..i * 4 + 4].copy_from_slice(&minimum[i].to_le_bytes());
            let offset = JOINT_COUNT * 4 + i * 4;
            bytes[offset..offset + 4].copy_from_slice(&maximum[i].to_le_bytes());
        }
        if let Err(error) = nvs.set_blob("joint_limits", &bytes) {
            log::error!("failed to save joint limits: {error}");
            return Events::default();
        }
        if state.set_joint_limits(minimum, maximum) {
            log::info!("saved joint limits min={minimum:?} max={maximum:?}");
        }
        return Events::default();
    }
    if !text.contains("\"type\":\"joint_goal\"") {
        return Events::default();
    }
    let Some(start) = text.find("\"position\":[") else {
        return Events::default();
    };
    // `"position":[` is 12 bytes; keep the first value (including its sign).
    let rest = &text[start + 12..];
    let Some(end) = rest.find(']') else {
        return Events::default();
    };
    let values: Vec<f32> = rest[..end]
        .split(',')
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    if values.len() != JOINT_COUNT {
        return Events::default();
    }
    let mut positions_deg = [0.0; JOINT_COUNT];
    for (index, value) in values.into_iter().enumerate() {
        positions_deg[index] = value.to_degrees();
    }
    let speed_scale = extract_number(text, "speed_scale");

    state.set_last_peer(peer);
    if state.apply_goal(positions_deg, speed_scale, None) {
        Events {
            goal: true,
            ..Events::default()
        }
    } else {
        log::warn!("joint_goal from {peer} rejected: servo output is not enabled");
        Events::default()
    }
}

/// 把一份姿态写进 NVS 并同步到内存里的记忆姿态。
fn store_startup_pose(
    nvs: &mut EspNvs<esp_idf_svc::nvs::NvsDefault>,
    state: &mut SharedArmState,
    pose_deg: [f32; JOINT_COUNT],
) -> bool {
    let mut bytes = [0_u8; JOINT_COUNT * 4];
    for (index, value) in pose_deg.iter().enumerate() {
        bytes[index * 4..index * 4 + 4].copy_from_slice(&value.to_le_bytes());
    }
    if let Err(error) = nvs.set_blob("startup", &bytes) {
        log::error!("failed to save startup pose: {error}");
        return false;
    }
    state.set_startup_pose(pose_deg);
    true
}

fn extract_positions(text: &str) -> Option<[f32; JOINT_COUNT]> {
    let start = text.find("\"position\":[")? + 12;
    let rest = &text[start..];
    let end = rest.find(']')?;
    let values: Vec<f32> = rest[..end]
        .split(',')
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    if values.len() != JOINT_COUNT || values.iter().any(|value| !value.is_finite()) {
        return None;
    }
    let mut result = [0.0; JOINT_COUNT];
    result.copy_from_slice(&values);
    Some(result)
}

fn extract_array(text: &str, key: &str) -> Option<[f32; JOINT_COUNT]> {
    let marker = format!("\"{key}\":[");
    let start = text.find(&marker)? + marker.len();
    let rest = &text[start..];
    let end = rest.find(']')?;
    let values: Vec<f32> = rest[..end]
        .split(',')
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    if values.len() != JOINT_COUNT || values.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let mut result = [0.0; JOINT_COUNT];
    result.copy_from_slice(&values);
    Some(result)
}

fn extract_number(text: &str, key: &str) -> Option<f32> {
    let marker = format!("\"{key}\":");
    let start = text.find(&marker)? + marker.len();
    let value = text[start..]
        .split(|character| character == ',' || character == '}' || character == ']')
        .next()?
        .trim();
    value.parse().ok()
}

async fn control_loop(
    mut pwm: pca9685::Pca9685<'_>,
    socket: UdpSocket,
    mut state: SharedArmState,
    mut nvs: EspNvs<esp_idf_svc::nvs::NvsDefault>,
) -> ! {
    // 上电静默：PCA9685 初始化后所有通道已关闭，这里再确认一次。
    // 在收到显式 enable 之前不向任何舵机写角度，避免把处于未知机械位置的
    // 机械臂突然拉向记忆姿态。
    if let Err(error) = pwm.set_all_off() {
        log::error!("failed to keep servos silent at boot: {error:?}");
    }
    log::info!("servo output is silent until an explicit enable command arrives");

    let mut last_telemetry = Instant::now();
    let mut last_discovery = Instant::now();
    let mut last_goal: Option<Instant> = None;
    // 最近一次实际产生位移的时刻；自动记忆的 60 s 从这里开始算。
    let mut last_motion = Instant::now();
    // 只有在接受过目标之后才允许自动记忆：上电刚 enable 的那一帧不算新姿态。
    let mut auto_save_armed = false;
    let telemetry_multicast: SocketAddr = TELEMETRY_MULTICAST
        .parse()
        .expect("valid telemetry multicast address");

    loop {
        let cycle_started = Instant::now();
        let events = receive_pending_commands(&socket, &mut state, &mut nvs);
        let mut apply = false;

        if events.release {
            let cancelled = state.release_output();
            last_goal = None;
            // 松轴后机械臂可能因重力下沉，此时的位置不是操作员想要的姿态。
            auto_save_armed = false;
            if let Err(error) = pwm.set_all_off() {
                log::error!("failed to release servo output: {error:?}");
            }
            log::warn!("servo output released (pulse off); cancelled_in_flight={cancelled}");
        }

        if events.enable {
            last_goal = None;
            apply = state.output_enabled();
        }

        if events.stop {
            let cancelled = state.hold();
            last_goal = None;
            apply = state.output_enabled();
            log::warn!(
                "stop request: holding at {:?}; cancelled_in_flight={cancelled}",
                state.current_deg
            );
        }

        if events.goal {
            last_goal = Some(Instant::now());
            auto_save_armed = true;
        }

        // 目标超时：取消在途轨迹并原地冻结，继续输出同一角度保持力矩。
        if let Some(at) = last_goal {
            if at.elapsed() >= GOAL_TIMEOUT {
                last_goal = None;
                let cancelled = state.hold();
                if cancelled {
                    log::warn!(
                        "no new goal for {} ms; holding at {:?}",
                        GOAL_TIMEOUT.as_millis(),
                        state.current_deg
                    );
                }
                apply = state.output_enabled();
            }
        }

        if state.step() {
            last_motion = cycle_started;
            if state.output_enabled() {
                apply = true;
            }
        }

        // 静止满 AUTO_SAVE_IDLE 就把当前姿态记成下次上电姿态：断电重启后收到
        // enable 会回到这个角度。姿态没变就不写 flash，避免反复擦写。
        if auto_save_armed
            && state.output_enabled()
            && state.settled()
            && last_motion.elapsed() >= AUTO_SAVE_IDLE
        {
            auto_save_armed = false;
            let pose = state.current_deg;
            if !state.startup_calibrated()
                || state.pose_differs_from_startup(AUTO_SAVE_EPSILON_DEG)
            {
                if store_startup_pose(&mut nvs, &mut state, pose) {
                    log::info!(
                        "arm still for {} s; remembered pose as power-on pose: {:?}",
                        AUTO_SAVE_IDLE.as_secs(),
                        pose
                    );
                }
            }
        }

        let mut telemetry_packet = None;
        let mut telemetry_peer = None;

        if last_telemetry.elapsed() >= TELEMETRY_INTERVAL {
            telemetry_packet = Some(JointStatePacket::from(state.telemetry()));
            telemetry_peer = state.last_peer;
        }
        if last_discovery.elapsed() >= DISCOVERY_INTERVAL {
            let hello = b"{\"type\":\"hello\",\"device\":\"arm\",\"name\":\"arm-esp32\",\"control_port\":8888}";
            let _ = socket.send_to(hello, "239.255.42.99:4209");
            // Match chassis discovery: advertise on the telemetry multicast stream.
            let _ = socket.send_to(hello, "239.255.42.99:4211");
            last_discovery = Instant::now();
        }

        if apply {
            if let Err(error) = apply_joint_positions(&mut pwm, &state.current_deg) {
                log::error!("failed to apply arm pose: {error:?}");
            }
        }

        if let Some(packet) = telemetry_packet {
            // The control center listens on the telemetry multicast port. Keep
            // publishing even before the first command so a refreshed page can
            // immediately display the actual ESP32 pose.
            if let Err(error) = send_telemetry(&socket, telemetry_multicast, &packet) {
                log::warn!("failed to multicast arm telemetry: {error}");
            }
            if let Some(peer) = telemetry_peer {
                if let Err(error) = send_telemetry(&socket, peer, &packet) {
                    log::warn!("failed to send telemetry to {peer}: {error}");
                }
            }
            last_telemetry = Instant::now();
        }

        let elapsed = cycle_started.elapsed();
        state.note_cycle(elapsed.as_millis() as u32);
        if elapsed < CONTROL_LOOP_PERIOD {
            Timer::after(embassy_time::Duration::from_millis(
                (CONTROL_LOOP_PERIOD - elapsed).as_millis() as u64,
            ))
            .await;
        }
    }
}

fn apply_joint_positions(
    pwm: &mut pca9685::Pca9685<'_>,
    joint_positions_deg: &[f32; JOINT_COUNT],
) -> Result<()> {
    for (index, channel) in ARM_CONFIG.servo_channels.iter().enumerate() {
        let servo_angle = ARM_CONFIG.joint_to_servo_angle(index, joint_positions_deg[index]);
        pwm.set_servo_angle(
            *channel,
            servo_angle,
            ARM_CONFIG.servo_min_deg[index],
            ARM_CONFIG.servo_max_deg[index],
            ARM_CONFIG.servo_pulse_min_us[index],
            ARM_CONFIG.servo_pulse_max_us[index],
        )?;
    }

    for (channel, angle) in ARM_CONFIG
        .fixed_output_channels
        .iter()
        .zip(ARM_CONFIG.fixed_output_angles_deg.iter())
    {
        pwm.set_servo_angle(*channel, *angle, 0.0, 180.0, 500.0, 2500.0)?;
    }

    Ok(())
}

fn send_telemetry(socket: &UdpSocket, peer: SocketAddr, packet: &JointStatePacket) -> Result<()> {
    let payload = serde_json::to_vec(packet)?;
    socket.send_to(&payload, peer)?;
    Ok(())
}
