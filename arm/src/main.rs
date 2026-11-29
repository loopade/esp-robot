mod arm;
mod control;
mod pca9685;
mod protocol;
mod setup;
mod wifi;

use anyhow::{Context, Result};
use embassy_executor::Executor;
use esp_idf_hal::peripherals::Peripherals;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use static_cell::StaticCell;

#[embassy_executor::task]
async fn arm_task() {
    if let Err(error) = arm_run().await {
        log::error!("arm task failed: {error:?}");
    }
}

async fn arm_run() -> Result<()> {
    setup::init();
    log::info!("starting esp32-arm firmware");

    let peripherals = Peripherals::take().expect("failed to take ESP32 peripherals");
    let nvs_partition = EspDefaultNvsPartition::take()?;
    let _wifi = wifi::connect(peripherals.modem, nvs_partition.clone())
        .await
        .context("failed to bring up Wi-Fi")?;

    // 控制循环、命令解析与失联冻结都在 control.rs 里，和合并固件共用同一份。
    control::run(
        nvs_partition,
        peripherals.i2c0,
        peripherals.pins.gpio21,
        peripherals.pins.gpio22,
    )
    .await
}

fn main() {
    static EXECUTOR: StaticCell<Executor> = StaticCell::new();
    std::thread::Builder::new()
        .name("arm-executor".into())
        .stack_size(16 * 1024)
        .spawn(|| {
            let executor = EXECUTOR.init(Executor::new());
            executor.run(|spawner| spawner.spawn(arm_task()).expect("failed to spawn arm task"));
        })
        .expect("failed to start arm executor thread");
}
