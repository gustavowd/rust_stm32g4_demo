use defmt::*;
use embassy_stm32::i2c::I2c;
use adxl345_async::{Adxl345Async, Range, DataRate, I2cBus};
use embassy_time::{Duration, Ticker};
use {defmt_rtt as _, panic_probe as _};

// Declare async tasks
#[embassy_executor::task]
pub async fn accel_task(mut accel: Adxl345Async<I2cBus<I2c<'static, embassy_stm32::mode::Async, embassy_stm32::i2c::mode::Master>>>) {
    if let Err(e) = accel.set_range(Range::G2).await {
        error!("ADXL345 set_range failed: {:?}", e);
        return;
    }
    if let Err(e) = accel.set_data_rate(DataRate::Rate100Hz).await {
        error!("ADXL345 set_data_rate failed: {:?}", e);
        return;
    }

    // Ticker keeps a fixed period, without drifting by the I2C transfer time
    let mut ticker = Ticker::every(Duration::from_millis(1000));
    loop {
        match accel.get_accel().await {
            // get_accel() returns values already converted to m/s²
            Ok((x, y, z)) => info!("ADXL345 Accel: x={} y={} z={} m/s²", x, y, z),
            Err(e) => error!("ADXL345 read failed: {:?}", e),
        }
        ticker.next().await;
    }
}