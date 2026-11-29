//! Wi-Fi 固件升级（OTA）。
//!
//! 常驻监听 UDP 4220，收到 `{"type":"ota","url":"http://<pc>:8080/firmware/latest.bin"}`
//! 后把镜像写进**另一个** OTA 槽，写完切换 boot 分区并重启。分区表是双槽布局
//! （见 `partitions.csv`），升级期间正在跑的固件始终完好，写坏了还能退回去。
//!
//! 与停止语义的关系：升级全程不碰电机与舵机，重启后底盘仍是 disarmed、机械臂
//! 仍是静默，所以升级本身不会让车或臂产生意外动作。

use std::net::UdpSocket;
use std::time::Duration;

use embedded_svc::http::client::Client as HttpClient;
use embedded_svc::http::Method;
use esp_idf_svc::http::client::{Configuration, EspHttpConnection};
use esp_idf_svc::ota::EspOta;

/// 与底盘 4210、机械臂 8888、遥测 4211 分开，避免和实时控制抢包。
pub const COMMAND_PORT: u16 = 4220;

const CHUNK_SIZE: usize = 8 * 1024;
const REPORT_EVERY: usize = 256 * 1024;
const HTTP_TIMEOUT: Duration = Duration::from_secs(30);
/// 收到升级命令后先等两秒，给人松开摇杆/按键的时间。
const ARM_DELAY: Duration = Duration::from_secs(2);

/// Wi-Fi 与 UDP 都就绪后调用一次：确认本次启动的固件可用，取消 bootloader 的自动回滚。
///
/// 这一步是防变砖的关键。开了 `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` 之后，
/// 新固件如果没走到这里就重启，bootloader 会退回上一个可用槽。
pub fn confirm_running_slot() {
    match EspOta::new() {
        Ok(mut ota) => {
            if let Ok(slot) = ota.get_running_slot() {
                log::info!(
                    "running app partition: {} (state {:?})",
                    slot.label.as_str(),
                    slot.state
                );
            }
            match ota.mark_running_slot_valid() {
                Ok(()) => log::info!("app partition confirmed valid; auto-rollback cancelled"),
                Err(error) => log::error!("failed to confirm app partition: {error:?}"),
            }
        }
        Err(error) => log::error!("failed to open OTA handle: {error:?}"),
    }
}

pub fn start() {
    std::thread::Builder::new()
        .name("ota".into())
        .stack_size(16 * 1024)
        .spawn(|| {
            // 走到这里说明 Wi-Fi 已经连上，UDP 控制端口也基本绑好了：
            // 此时确认固件可用，取消 bootloader 的自动回滚。
            confirm_running_slot();

            let socket = match UdpSocket::bind(("0.0.0.0", COMMAND_PORT)) {
                Ok(socket) => socket,
                Err(error) => {
                    log::error!("failed to bind OTA command port {COMMAND_PORT}: {error}");
                    return;
                }
            };
            log::info!("OTA listener on udp://0.0.0.0:{COMMAND_PORT}");

            let mut buffer = [0u8; 512];
            loop {
                let (length, peer) = match socket.recv_from(&mut buffer) {
                    Ok(value) => value,
                    Err(error) => {
                        log::warn!("OTA command receive failed: {error}");
                        continue;
                    }
                };

                let text = String::from_utf8_lossy(&buffer[..length]);
                let Some(url) = extract_url(&text) else {
                    continue;
                };
                if !url.starts_with("http://") {
                    log::warn!("refusing OTA url, must be plain http: {url}");
                    continue;
                }

                log::warn!("OTA requested by {peer}: {url}");
                let _ = socket.send_to(b"{\"type\":\"ota\",\"accepted\":true}", peer);
                std::thread::sleep(ARM_DELAY);

                match install(&url) {
                    Ok(bytes) => {
                        log::info!("OTA image written ({bytes} bytes); switching slot and restarting");
                        unsafe { esp_idf_svc::sys::esp_restart() };
                    }
                    Err(error) => log::error!("OTA failed, keeping current firmware: {error}"),
                }
            }
        })
        .expect("failed to start OTA thread");
}

fn install(url: &str) -> Result<usize, String> {
    let configuration = Configuration {
        timeout: Some(HTTP_TIMEOUT),
        buffer_size: Some(4096),
        ..Default::default()
    };
    let mut client = HttpClient::wrap(
        EspHttpConnection::new(&configuration).map_err(|error| format!("http client: {error:?}"))?,
    );

    let request = client
        .request(Method::Get, url, &[("accept", "application/octet-stream")])
        .map_err(|error| format!("build request: {error:?}"))?;
    let mut response = request
        .submit()
        .map_err(|error| format!("submit request: {error:?}"))?;

    let status = response.status();
    if status != 200 {
        return Err(format!("server returned HTTP {status}"));
    }

    // EspOtaUpdate 借用了 EspOta 实例，所以这里必须把 EspOta 绑到变量上。
    let mut ota = EspOta::new().map_err(|error| format!("open ota: {error:?}"))?;
    let mut update = ota
        .initiate_update()
        .map_err(|error| format!("begin ota: {error:?}"))?;

    let mut buffer = vec![0u8; CHUNK_SIZE];
    let mut total = 0usize;
    let mut next_report = REPORT_EVERY;
    loop {
        let read = response
            .read(&mut buffer)
            .map_err(|error| format!("read body: {error:?}"))?;
        if read == 0 {
            break;
        }
        update
            .write(&buffer[..read])
            .map_err(|error| format!("write flash: {error:?}"))?;
        total += read;
        if total >= next_report {
            log::info!("OTA progress: {total} bytes");
            next_report += REPORT_EVERY;
        }
    }

    if total == 0 {
        return Err("server returned an empty body".to_string());
    }

    // complete() 会校验镜像头与 SHA256 并切换 boot 分区。校验失败返回 Err 时，
    // boot 分区仍是旧的，设备继续跑旧固件，不会变砖。
    update
        .complete()
        .map_err(|error| format!("finish ota: {error:?}"))?;

    Ok(total)
}

/// 从 `{"type":"ota","url":"..."}` 里取出 url，不为了一个字段引入 JSON 依赖。
fn extract_url(text: &str) -> Option<&str> {
    let after_key = &text[text.find("\"url\"")? + 5..];
    let after_colon = &after_key[after_key.find(':')? + 1..];
    let opened = &after_colon[after_colon.find('"')? + 1..];
    Some(&opened[..opened.find('"')?])
}
