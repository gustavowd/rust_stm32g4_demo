use defmt::*;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::i2c::I2c;
use adxl345_async::{Adxl345Async, DataRate, Error, I2cBus, Range};
use {defmt_rtt as _, panic_probe as _};

type Accel = Adxl345Async<
    I2cBus<I2c<'static, embassy_stm32::mode::Async, embassy_stm32::i2c::mode::Master>>,
    ExtiInput<'static, embassy_stm32::mode::Async>,
>;

// At 100 Hz, this produces one average per second.
const SAMPLES_PER_AVERAGE: u32 = 100;

// Declare async tasks
#[embassy_executor::task]
pub async fn accel_task(mut accel: Accel) {
    if let Err(e) = accel.set_range(Range::G2).await {
        error!("ADXL345 set_range failed: {:?}", e);
        return;
    }
    if let Err(e) = accel.set_data_rate(DataRate::Rate100Hz).await {
        error!("ADXL345 set_data_rate failed: {:?}", e);
        return;
    }
    if let Err(e) = accel.enable_data_ready_int1().await {
        error!("ADXL345 enable_data_ready_int1 failed: {:?}", e);
        return;
    }

    let mut samples = 0u32;
    let mut sum_x = 0.0;
    let mut sum_y = 0.0;
    let mut sum_z = 0.0;
    loop {
        // Sleeps until the sensor raises INT1 (EXTI10), then reads the new sample
        match accel.get_accel_when_ready().await {
            // Values are already converted to m/s².
            Ok((x, y, z)) => {
                samples += 1;
                sum_x += x;
                sum_y += y;
                sum_z += z;
                if samples == SAMPLES_PER_AVERAGE {
                    let divisor = SAMPLES_PER_AVERAGE as f32;
                    info!(
                        "ADXL345 Accel average: x={} y={} z={} m/s²",
                        sum_x / divisor,
                        sum_y / divisor,
                        sum_z / divisor
                    );
                    samples = 0;
                    sum_x = 0.0;
                    sum_y = 0.0;
                    sum_z = 0.0;
                }
            }
            Err(Error::Bus(e)) => error!("ADXL345 read failed: {:?}", e),
            Err(Error::Pin(_)) => error!("ADXL345 INT1 pin failed"),
        }
    }
}
