use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    collections::HashMap,
    env,
    io::{self, Read, Write},
    net::{Ipv4Addr, TcpStream, UdpSocket},
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tiny_http::{Header, Method, Response, Server, StatusCode};

const MULTICAST_GROUP: Ipv4Addr = Ipv4Addr::new(239, 255, 42, 99);
const CONTROL_DESTINATION: &str = "239.255.42.99:4210";
const TELEMETRY_BIND: &str = "0.0.0.0:4211";
const WEB_BIND: &str = "127.0.0.1:8080";
/// 任务 B 采集接收端的本机预览/命令代理目标；不接受网页传入的 host，避免任意 host 转发。
const CAPTURE_BASE: &str = "127.0.0.1:8897";
const DISCOVERY_BIND: &str = "0.0.0.0:4209";
/// 固件下载单独开一个对外端口：控制面继续只监听 127.0.0.1，局域网只能拿到镜像。
const FIRMWARE_BIND: &str = "0.0.0.0:8081";
/// 构建产物固定落在 A:/ct（三个 crate 的 target-dir 都是它），这里只读不写。
const FIRMWARE_IMAGE: &str = "A:/ct/tracked-chassis.bin";
const FIRMWARE_ELF: &str = "A:/ct/xtensa-esp32-espidf/release/tracked-chassis";
const OTA_COMMAND_PORT: u16 = 4220;
/// 与 arm/src/arm.rs 的 JOINT_COUNT 保持一致：第 6 轴是摄像头云台俯仰。
const ARM_JOINT_COUNT: usize = 6;
const PERIOD: Duration = Duration::from_millis(20);
const DEADMAN: Duration = Duration::from_millis(350);
const INDEX_HTML: &str = include_str!("../web/index.html");

#[derive(Clone, Copy)]
struct ControlState {
    left: i16,
    right: i16,
    armed: bool,
    updated: Instant,
}

impl Default for ControlState {
    fn default() -> Self {
        Self {
            left: 0,
            right: 0,
            armed: false,
            updated: Instant::now() - DEADMAN,
        }
    }
}

#[derive(Default)]
struct TelemetryState {
    peer: Option<String>,
    payload: Option<Value>,
    updated: Option<Instant>,
    /// 机械臂遥测按发包 IP 分槽：真机与孪生共用组播 4211 且字段相同，
    /// 单槽会被后到的包覆盖，页面于是显示另一台臂的状态。
    arms: HashMap<String, (Value, Instant)>,
    devices: Vec<Value>,
}

#[derive(Deserialize)]
struct ControlRequest {
    left: i16,
    right: i16,
    armed: bool,
}

fn packet(sequence: u16, left: i16, right: i16, armed: bool) -> [u8; 11] {
    let mut data = [0u8; 11];
    data[0..4].copy_from_slice(b"AUT1");
    data[4..6].copy_from_slice(&sequence.to_le_bytes());
    data[6..8].copy_from_slice(&left.clamp(-1000, 1000).to_le_bytes());
    data[8..10].copy_from_slice(&right.clamp(-1000, 1000).to_le_bytes());
    data[10] = armed as u8;
    data
}

fn sequence_seed() -> u16 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u16
}

fn monitor() -> io::Result<()> {
    let socket = UdpSocket::bind(TELEMETRY_BIND)?;
    socket.join_multicast_v4(&MULTICAST_GROUP, &Ipv4Addr::UNSPECIFIED)?;
    let mut buf = [0u8; 2048];
    println!("Telemetry on multicast {MULTICAST_GROUP}:4211 (Ctrl+C to stop)");
    loop {
        let (len, peer) = socket.recv_from(&mut buf)?;
        println!("{peer} {}", String::from_utf8_lossy(&buf[..len]));
    }
}

fn drive(left: i16, right: i16, seconds: f32) -> io::Result<()> {
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.set_multicast_ttl_v4(1)?;
    let mut sequence = sequence_seed();
    let until = Instant::now() + Duration::from_secs_f32(seconds.max(0.0));
    while Instant::now() < until {
        socket.send_to(&packet(sequence, left, right, true), CONTROL_DESTINATION)?;
        sequence = sequence.wrapping_add(1);
        thread::sleep(PERIOD);
    }
    for _ in 0..10 {
        socket.send_to(&packet(sequence, 0, 0, false), CONTROL_DESTINATION)?;
        sequence = sequence.wrapping_add(1);
        thread::sleep(PERIOD);
    }
    Ok(())
}

fn arm_goal(host: &str, positions_deg: &[f32]) -> io::Result<()> {
    if positions_deg.len() != ARM_JOINT_COUNT { return Err(io::Error::new(io::ErrorKind::InvalidInput, "arm requires 6 joint angles")); }
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    let names: Vec<String> = (1..=ARM_JOINT_COUNT).map(|i| format!("joint_{i}")).collect();
    let position: Vec<f32> = positions_deg.iter().map(|value| value.to_radians()).collect();
    let payload = json!({"type": "joint_goal", "name": names, "position": position});
    socket.send_to(payload.to_string().as_bytes(), format!("{host}:8888"))?;
    println!("sent JointState-compatible arm goal to {host}:8888");
    Ok(())
}

fn command_loop(control: Arc<Mutex<ControlState>>) -> io::Result<()> {
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.set_multicast_ttl_v4(1)?;
    let mut sequence = sequence_seed();
    loop {
        let state = *control.lock().unwrap();
        let active = state.armed && state.updated.elapsed() <= DEADMAN;
        let values = if active {
            (state.left, state.right, true)
        } else {
            (0, 0, false)
        };
        socket.send_to(
            &packet(sequence, values.0, values.1, values.2),
            CONTROL_DESTINATION,
        )?;
        sequence = sequence.wrapping_add(1);
        thread::sleep(PERIOD);
    }
}

fn telemetry_loop(telemetry: Arc<Mutex<TelemetryState>>) -> io::Result<()> {
    let socket = UdpSocket::bind(TELEMETRY_BIND)?;
    socket.join_multicast_v4(&MULTICAST_GROUP, &Ipv4Addr::UNSPECIFIED)?;
    let mut buf = [0u8; 2048];
    loop {
        let (len, peer) = socket.recv_from(&mut buf)?;
        if let Ok(payload) = serde_json::from_slice::<Value>(&buf[..len]) {
            let mut state = telemetry.lock().unwrap();
            let packet_type = payload.get("type").and_then(Value::as_str);
            let is_arm_state = packet_type == Some("joint_state");
            if payload.get("device").and_then(Value::as_str) == Some("arm") {
                let mut device = payload.clone();
                if let Some(object) = device.as_object_mut() { object.insert("peer".into(), json!(peer.ip().to_string())); }
                state.devices.retain(|item| item.get("peer") != Some(&json!(peer.ip().to_string())));
                state.devices.push(device);
            }
            // Discovery hello packets share this multicast port with arm
            // telemetry. Keep the last actual telemetry packet available to
            // the web page instead of replacing it with a packet without pose.
            if packet_type != Some("hello") {
                if is_arm_state {
                    state.arms.insert(peer.ip().to_string(), (payload, Instant::now()));
                } else {
                    state.peer = Some(peer.to_string());
                    state.payload = Some(payload);
                    state.updated = Some(Instant::now());
                }
            }
        }
    }
}

/// 镜像比 ELF 旧说明改完代码没重新 save-image，此时发出去的是上一个版本的固件。
fn image_is_stale() -> bool {
    let bin = std::fs::metadata(FIRMWARE_IMAGE).and_then(|meta| meta.modified()).ok();
    let elf = std::fs::metadata(FIRMWARE_ELF).and_then(|meta| meta.modified()).ok();
    matches!((bin, elf), (Some(bin), Some(elf)) if elf > bin)
}

/// 只对外提供固件镜像的下载端口。设备 OTA 时从这台机器拉 `tracked-chassis.bin`。
fn firmware_loop() -> io::Result<()> {
    let server = Server::http(FIRMWARE_BIND).map_err(|error| io::Error::other(error.to_string()))?;
    println!("Firmware for OTA: http://0.0.0.0:8081/firmware/latest.bin  <- {FIRMWARE_IMAGE}");
    for request in server.incoming_requests() {
        let path = request.url().split('?').next().unwrap_or("");
        if request.method() == &Method::Get && path == "/firmware/latest.bin" {
            if image_is_stale() {
                eprintln!(
                    "Refusing stale firmware image: {FIRMWARE_ELF} is newer than {FIRMWARE_IMAGE}; run espflash save-image"
                );
                let _ = request.respond(
                    Response::from_string("firmware image is older than the build; run espflash save-image")
                        .with_status_code(StatusCode(503)),
                );
                continue;
            }
            match std::fs::read(FIRMWARE_IMAGE) {
                Ok(bytes) => {
                    let size = bytes.len();
                    let header =
                        Header::from_bytes(&b"Content-Type"[..], &b"application/octet-stream"[..])
                            .unwrap();
                    let _ = request.respond(Response::from_data(bytes).with_header(header));
                    println!("Served firmware image ({size} bytes)");
                }
                Err(error) => {
                    eprintln!("Firmware image unavailable ({FIRMWARE_IMAGE}): {error}");
                    let _ = request.respond(
                        Response::from_string("firmware image not built")
                            .with_status_code(StatusCode(404)),
                    );
                }
            }
        } else {
            let _ = request.respond(Response::empty(StatusCode(404)));
        }
    }
    Ok(())
}

/// 取本机在通往设备那条路由上的地址。UDP connect 不发包，只让内核选出口网卡。
fn local_ip_towards(host: &str) -> io::Result<String> {
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.connect(format!("{host}:{OTA_COMMAND_PORT}"))?;
    Ok(socket.local_addr()?.ip().to_string())
}

/// 让设备去 `http://<本机>:8081/firmware/latest.bin` 取镜像。返回实际下发的 URL。
fn request_ota(host: &str) -> io::Result<String> {
    let url = format!("http://{}:{}/firmware/latest.bin", local_ip_towards(host)?, 8081);
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    let payload = json!({"type": "ota", "url": url}).to_string();
    socket.send_to(payload.as_bytes(), format!("{host}:{OTA_COMMAND_PORT}"))?;
    Ok(url)
}

fn discovery_loop(telemetry: Arc<Mutex<TelemetryState>>) -> io::Result<()> {
    let socket = UdpSocket::bind(DISCOVERY_BIND)?;
    socket.set_broadcast(true)?;
    socket.join_multicast_v4(&MULTICAST_GROUP, &Ipv4Addr::UNSPECIFIED)?;
    let mut buf = [0u8; 2048];
    loop {
        let (len, peer) = socket.recv_from(&mut buf)?;
        if let Ok(mut payload) = serde_json::from_slice::<Value>(&buf[..len]) {
            if let Some(object) = payload.as_object_mut() { object.insert("peer".into(), json!(peer.ip().to_string())); }
            let mut state = telemetry.lock().unwrap();
            state.devices.retain(|item| item.get("peer") != Some(&json!(peer.ip().to_string())));
            state.devices.push(payload);
        }
    }
}

fn header(name: &str, value: &str) -> Header {
    Header::from_bytes(name, value).unwrap()
}

/// 单播一条机械臂命令。返回值只代表「整包已交给本机网络栈」，
/// 设备接受与执行到位必须另由遥测确认。
fn send_arm_command(host: &str, payload: Value) -> io::Result<()> {
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.send_to(payload.to_string().as_bytes(), format!("{host}:8888"))?;
    Ok(())
}

fn arm_action(action: &str) -> Option<Value> {
    match action {
        "enable" => Some(json!({"type": "enable"})),
        "stop" => Some(json!({"type": "stop"})),
        "release" => Some(json!({"type": "release"})),
        _ => None,
    }
}

fn json_response(value: Value) -> Response<std::io::Cursor<Vec<u8>>> {
    Response::from_string(value.to_string())
        .with_header(header("Content-Type", "application/json; charset=utf-8"))
}

fn capture_proxy(method: &str, path: &str, body: Option<&[u8]>) -> io::Result<(u16, String, Vec<u8>)> {
    let mut stream = TcpStream::connect(CAPTURE_BASE)?;
    stream.set_read_timeout(Some(Duration::from_secs(2)))?;
    stream.set_write_timeout(Some(Duration::from_secs(2)))?;
    let mut head = format!(
        "{method} {path} HTTP/1.1\r\nHost: {CAPTURE_BASE}\r\nConnection: close\r\n"
    );
    if let Some(bytes) = body {
        head.push_str(&format!(
            "Content-Type: application/json\r\nContent-Length: {}\r\n",
            bytes.len()
        ));
    }
    head.push_str("\r\n");
    stream.write_all(head.as_bytes())?;
    if let Some(bytes) = body {
        stream.write_all(bytes)?;
    }
    let mut raw = Vec::new();
    stream.read_to_end(&mut raw)?;
    let sep = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "bad HTTP response"))?;
    let text = String::from_utf8_lossy(&raw[..sep]);
    let status = text
        .lines()
        .next()
        .and_then(|line| line.split_whitespace().nth(1))
        .and_then(|code| code.parse().ok())
        .unwrap_or(502);
    let content_type = text
        .lines()
        .find(|line| line.to_ascii_lowercase().starts_with("content-type:"))
        .map(|line| line.split_once(':').unwrap().1.trim().to_string())
        .unwrap_or_default();
    Ok((status, content_type, raw[sep + 4..].to_vec()))
}

fn raw_response(status: u16, content_type: &str, body: Vec<u8>) -> Response<std::io::Cursor<Vec<u8>>> {
    let mut response = Response::from_data(body).with_status_code(StatusCode(status));
    if !content_type.is_empty() {
        if let Ok(h) = Header::from_bytes("Content-Type", content_type) {
            response = response.with_header(h);
        }
    }
    response.with_header(header("Cache-Control", "no-store"))
}

/// 网页指明目标 IP 时只回那台臂的遥测；未指明时沿用旧行为回最新一份。
fn selected_arm(state: &TelemetryState, host: Option<&str>) -> (Option<Value>, Option<u64>) {
    let entry = match host.filter(|host| !host.is_empty()) {
        Some(host) => state
            .arms
            .get(host)
            .or_else(|| state.arms.get(host.split(':').next().unwrap_or(host))),
        None => state
            .arms
            .iter()
            .max_by_key(|(_, (_, updated))| *updated)
            .map(|(_, entry)| entry),
    };
    match entry {
        Some((payload, updated)) => (
            Some(payload.clone()),
            Some(updated.elapsed().as_millis() as u64),
        ),
        None => (None, None),
    }
}

fn web() -> io::Result<()> {
    let control = Arc::new(Mutex::new(ControlState::default()));
    let telemetry = Arc::new(Mutex::new(TelemetryState::default()));
    {
        let state = Arc::clone(&control);
        thread::spawn(move || {
            if let Err(error) = command_loop(state) {
                eprintln!("Command UDP error: {error}")
            }
        });
    }
    {
        let state = Arc::clone(&telemetry);
        thread::spawn(move || { let _ = discovery_loop(state); });
    }
    {
        let state = Arc::clone(&telemetry);
        thread::spawn(move || {
            if let Err(error) = telemetry_loop(state) {
                eprintln!("Telemetry UDP error: {error}")
            }
        });
    }
    thread::spawn(move || {
        if let Err(error) = firmware_loop() {
            eprintln!("Firmware HTTP error: {error}")
        }
    });

    let server = Server::http(WEB_BIND).map_err(|error| io::Error::other(error.to_string()))?;
    println!("Tracked chassis control: http://{WEB_BIND}");
    println!("Keep this process running; Ctrl+C stops the controller.");
    for mut request in server.incoming_requests() {
        let path = request
            .url()
            .split('?')
            .next()
            .unwrap_or(request.url())
            .to_owned();
        match (request.method(), path.as_str()) {
            (&Method::Get, "/") => {
                let response = Response::from_string(INDEX_HTML)
                    .with_header(header("Content-Type", "text/html; charset=utf-8"))
                    .with_header(header("Cache-Control", "no-store"));
                let _ = request.respond(response);
            }
            (&Method::Get, "/api/state") => {
                let command = *control.lock().unwrap();
                let telemetry = telemetry.lock().unwrap();
                let age = telemetry
                    .updated
                    .map(|time| time.elapsed().as_millis() as u64);
                let requested_host = request.url().split_once('?').and_then(|(_, query)| {
                    query.split('&').find_map(|pair| {
                        let (key, value) = pair.split_once('=')?;
                        (key == "host").then_some(value)
                    })
                });
                let (arm, arm_age) = selected_arm(&telemetry, requested_host);
                let _ = request.respond(json_response(json!({
                    "command": {"left":command.left,"right":command.right,"armed":command.armed && command.updated.elapsed() <= DEADMAN},
                    "telemetry":telemetry.payload,"peer":telemetry.peer,"telemetry_age_ms":age,
                    "arm":arm,"arm_age_ms":arm_age,
                    "online": age.map(|value| value < 1000).unwrap_or(false) || !telemetry.devices.is_empty(),
                    "devices": telemetry.devices
                })));
            }
            // 任务 B 采集预览与远程启停：只读代理到固定本机 8897，不转发任意 host。
            (&Method::Get, "/api/capture/status") => match capture_proxy("GET", "/api/status", None) {
                Ok((200, ct, body)) => {
                    let _ = request.respond(raw_response(200, &ct, body));
                }
                _ => {
                    let _ = request.respond(json_response(json!({
                        "available": false, "connected": false, "remote_control": false,
                        "capture_active": false, "frames": 0, "preview_available": false
                    })));
                }
            },
            (&Method::Get, "/api/capture/preview.jpg") => match capture_proxy("GET", "/api/preview.jpg", None) {
                Ok((200, ct, body)) => {
                    let _ = request.respond(raw_response(200, &ct, body));
                }
                _ => {
                    let _ = request.respond(Response::empty(StatusCode(204)));
                }
            },
            (&Method::Post, "/api/capture/control") => {
                let mut body = Vec::new();
                if request.as_reader().take(4096).read_to_end(&mut body).is_err() {
                    let _ = request.respond(json_response(json!({"ok":false,"error":"read failed"})).with_status_code(StatusCode(400)));
                    continue;
                }
                match capture_proxy("POST", "/api/control", Some(&body)) {
                    Ok((status, ct, resp)) => {
                        let _ = request.respond(raw_response(status, &ct, resp));
                    }
                    Err(error) => {
                        eprintln!("Capture proxy error: {error}");
                        let _ = request.respond(json_response(json!({"ok":false,"error":"采集接收端未就绪"})).with_status_code(StatusCode(502)));
                    }
                }
            }
            (&Method::Post, "/api/control") => {
                let mut body = String::new();
                let parsed = request
                    .as_reader()
                    .take(4096)
                    .read_to_string(&mut body)
                    .ok()
                    .and_then(|_| serde_json::from_str::<ControlRequest>(&body).ok());
                if let Some(input) = parsed {
                    let mut state = control.lock().unwrap();
                    state.left = input.left.clamp(-1000, 1000);
                    state.right = input.right.clamp(-1000, 1000);
                    state.armed = input.armed;
                    state.updated = Instant::now();
                    let _ = request.respond(json_response(json!({"ok":true})));
                } else {
                    let _ = request.respond(
                        json_response(json!({"error":"invalid request"}))
                            .with_status_code(StatusCode(400)),
                    );
                }
            }
            (&Method::Post, "/api/stop") => {
                let mut state = control.lock().unwrap();
                state.left = 0;
                state.right = 0;
                state.armed = false;
                state.updated = Instant::now();
                let _ = request.respond(json_response(json!({"ok":true})));
            }
            // 整机停止：底盘立即清零，机械臂取消在途轨迹并原地保持。
            // 机械臂侧只回报「已发送」，到位与否由遥测的 holding 字段确认。
            (&Method::Post, "/api/estop") => {
                let mut body = String::new();
                let parsed = request
                    .as_reader()
                    .take(4096)
                    .read_to_string(&mut body)
                    .ok()
                    .and_then(|_| serde_json::from_str::<Value>(&body).ok());
                let host = parsed
                    .as_ref()
                    .and_then(|value| value.get("host"))
                    .and_then(Value::as_str)
                    .map(|value| value.to_owned());

                {
                    let mut state = control.lock().unwrap();
                    state.left = 0;
                    state.right = 0;
                    state.armed = false;
                    state.updated = Instant::now();
                }

                let arm = match host.as_deref() {
                    Some(host) => match send_arm_command(host, json!({"type": "stop"})) {
                        Ok(()) => "sent",
                        Err(error) => {
                            eprintln!("Arm stop to {host} failed: {error}");
                            "error"
                        }
                    },
                    None => "no-host",
                };

                let _ = request.respond(json_response(json!({
                    "ok": true,
                    "chassis": "stopped",
                    "arm": arm,
                })));
            }
            (&Method::Post, "/api/arm/control") => {
                let mut body = String::new();
                let parsed = request
                    .as_reader()
                    .take(4096)
                    .read_to_string(&mut body)
                    .ok()
                    .and_then(|_| serde_json::from_str::<Value>(&body).ok());
                let host = parsed
                    .as_ref()
                    .and_then(|value| value.get("host"))
                    .and_then(Value::as_str)
                    .map(|value| value.to_owned());
                let action = parsed
                    .as_ref()
                    .and_then(|value| value.get("action"))
                    .and_then(Value::as_str)
                    .map(|value| value.to_owned());

                let (Some(host), Some(action)) = (host, action) else {
                    let _ = request.respond(
                        json_response(json!({"ok":false,"error":"host and action required"}))
                            .with_status_code(StatusCode(400)),
                    );
                    continue;
                };
                let Some(message) = arm_action(&action) else {
                    let _ = request.respond(
                        json_response(
                            json!({"ok":false,"error":"action must be enable, stop or release"}),
                        )
                        .with_status_code(StatusCode(400)),
                    );
                    continue;
                };
                match send_arm_command(&host, message) {
                    Ok(()) => {
                        let _ = request.respond(json_response(json!({"ok":true,"sent":action})));
                    }
                    Err(error) => {
                        let _ = request.respond(
                            json_response(json!({"ok":false,"error":error.to_string()}))
                                .with_status_code(StatusCode(502)),
                        );
                    }
                }
            }
            (&Method::Post, "/api/arm/startup") => {
                let mut body = String::new();
                let parsed = request.as_reader().take(4096).read_to_string(&mut body).ok().and_then(|_| serde_json::from_str::<Value>(&body).ok());
                if let Some(value) = parsed { if let (Some(host), Some(position)) = (value.get("host").and_then(Value::as_str), value.get("position").and_then(Value::as_array)) {
                    let valid = position.len() == ARM_JOINT_COUNT && position.iter().all(|v| v.as_f64().map(|n| n.is_finite()).unwrap_or(false));
                    if !valid { let _ = request.respond(json_response(json!({"ok":false,"error":"position must contain six finite numbers"})).with_status_code(StatusCode(400))); continue; }
                    let payload = json!({"type":"set_startup_pose","position":position});
                    match UdpSocket::bind("0.0.0.0:0").and_then(|socket| socket.send_to(payload.to_string().as_bytes(), format!("{host}:8888"))) {
                        Ok(_) => { let _ = request.respond(json_response(json!({"ok":true}))); }
                        Err(error) => { let _ = request.respond(json_response(json!({"ok":false,"error":error.to_string()})).with_status_code(StatusCode(502))); }
                    }
                } else { let _ = request.respond(json_response(json!({"ok":false})).with_status_code(StatusCode(400))); } } else { let _ = request.respond(json_response(json!({"ok":false})).with_status_code(StatusCode(400))); }
            }
            (&Method::Post, "/api/arm/limits") => {
                let mut body = String::new();
                let parsed = request.as_reader().take(4096).read_to_string(&mut body).ok().and_then(|_| serde_json::from_str::<Value>(&body).ok());
                if let Some(value) = parsed { if let (Some(host), Some(minimum), Some(maximum)) = (value.get("host").and_then(Value::as_str), value.get("min_deg").and_then(Value::as_array), value.get("max_deg").and_then(Value::as_array)) {
                    let valid = minimum.len() == ARM_JOINT_COUNT && maximum.len() == ARM_JOINT_COUNT && minimum.iter().zip(maximum.iter()).all(|(a,b)| a.as_f64().zip(b.as_f64()).map(|(a,b)| a.is_finite() && b.is_finite() && a < b).unwrap_or(false));
                    if !valid { let _ = request.respond(json_response(json!({"ok":false,"error":"six valid min/max pairs required"})).with_status_code(StatusCode(400))); continue; }
                    let payload = json!({"type":"set_joint_limits","min_deg":minimum,"max_deg":maximum});
                    match UdpSocket::bind("0.0.0.0:0").and_then(|socket| socket.send_to(payload.to_string().as_bytes(), format!("{host}:8888"))) {
                        Ok(_) => { let _ = request.respond(json_response(json!({"ok":true}))); }
                        Err(error) => { let _ = request.respond(json_response(json!({"ok":false,"error":error.to_string()})).with_status_code(StatusCode(502))); }
                    }
                } else { let _ = request.respond(json_response(json!({"ok":false})).with_status_code(StatusCode(400))); } } else { let _ = request.respond(json_response(json!({"ok":false})).with_status_code(StatusCode(400))); }
            }
            (&Method::Post, "/api/arm") => {
                let mut body = String::new();
                let parsed = request
                    .as_reader()
                    .take(4096)
                    .read_to_string(&mut body)
                    .ok()
                    .and_then(|_| serde_json::from_str::<Value>(&body).ok());
                let host = parsed
                    .as_ref()
                    .and_then(|value| value.get("host"))
                    .and_then(Value::as_str)
                    .map(|value| value.to_owned());
                let position = parsed
                    .as_ref()
                    .and_then(|value| value.get("position"))
                    .and_then(Value::as_array)
                    .cloned();
                let speed_scale = parsed
                    .as_ref()
                    .and_then(|value| value.get("speed_scale"))
                    .and_then(Value::as_f64)
                    .unwrap_or(1.0);

                let (Some(host), Some(position)) = (host, position) else {
                    let _ = request.respond(
                        json_response(json!({"ok":false,"error":"host and position required"}))
                            .with_status_code(StatusCode(400)),
                    );
                    continue;
                };
                let valid = position.len() == ARM_JOINT_COUNT
                    && position
                        .iter()
                        .all(|value| value.as_f64().map(f64::is_finite).unwrap_or(false));
                if !valid {
                    let _ = request.respond(
                        json_response(
                            json!({"ok":false,"error":"position must contain six finite numbers"}),
                        )
                        .with_status_code(StatusCode(400)),
                    );
                    continue;
                }

                let names: Vec<String> = (1..=ARM_JOINT_COUNT).map(|i| format!("joint_{i}")).collect();
                let payload = json!({
                    "type": "joint_goal",
                    "name": names,
                    "position": position,
                    "speed_scale": speed_scale,
                });
                match send_arm_command(&host, payload) {
                    Ok(()) => {
                        let _ = request.respond(json_response(json!({"ok":true,"sent":true})));
                    }
                    Err(error) => {
                        let _ = request.respond(
                            json_response(json!({"ok":false,"error":error.to_string()}))
                                .with_status_code(StatusCode(502)),
                        );
                    }
                }
            }
            (&Method::Post, "/api/ota") => {
                let mut body = String::new();
                let host = request
                    .as_reader()
                    .take(1024)
                    .read_to_string(&mut body)
                    .ok()
                    .and_then(|_| serde_json::from_str::<Value>(&body).ok())
                    .and_then(|value| {
                        value
                            .get("host")
                            .and_then(Value::as_str)
                            .map(|host| host.to_owned())
                    });

                let Some(host) = host.filter(|host| !host.is_empty()) else {
                    let _ = request.respond(
                        json_response(json!({"ok":false,"error":"host required"}))
                            .with_status_code(StatusCode(400)),
                    );
                    continue;
                };

                match request_ota(&host) {
                    Ok(url) => {
                        println!("OTA requested for {host}: {url}");
                        let _ = request.respond(json_response(json!({"ok":true,"url":url})));
                    }
                    Err(error) => {
                        let _ = request.respond(
                            json_response(json!({"ok":false,"error":error.to_string()}))
                                .with_status_code(StatusCode(502)),
                        );
                    }
                }
            }
            _ => {
                let _ = request.respond(Response::empty(StatusCode(404)));
            }
        }
    }
    Ok(())
}

fn main() -> io::Result<()> {
    let args: Vec<String> = env::args().collect();
    match args.get(1).map(String::as_str) {
        None | Some("web") => web(),
        Some("monitor") => monitor(),
        Some("drive") if args.len() == 5 => drive(
            args[2].parse().expect("left must be -1000..1000"),
            args[3].parse().expect("right must be -1000..1000"),
            args[4].parse().expect("seconds must be numeric"),
        ),
        Some("arm") if args.len() == 3 + ARM_JOINT_COUNT => arm_goal(&args[2], &args[3..].iter().map(|v| v.parse().expect("joint angle must be numeric")).collect::<Vec<f32>>()),
        _ => {
            eprintln!("Usage:\n  robot-control-center web\n  robot-control-center monitor\n  robot-control-center drive LEFT RIGHT SECONDS\n  robot-control-center arm HOST J1 J2 J3 J4 J5 J6");
            Ok(())
        }
    }
}
