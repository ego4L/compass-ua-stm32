#![no_std]
#![no_main]

use core::fmt::Write;
use cortex_m_rt::entry;
use lsm303agr::{Lsm303agr, MagMode, MagOutputDataRate};
use micromath::F32Ext;
use panic_halt as _;
use stm32f3xx_hal::{delay::Delay, i2c::I2c, pac, prelude::*, serial::Serial};

#[entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();

    let mut flash = dp.FLASH.constrain();
    let mut rcc = dp.RCC.constrain();

    let clocks = rcc
        .cfgr
        .use_hse(8.MHz())
        .sysclk(72.MHz())
        .pclk1(36.MHz())
        .freeze(&mut flash.acr);

    let mut gpiob = dp.GPIOB.split(&mut rcc.ahb);
    let mut gpioc = dp.GPIOC.split(&mut rcc.ahb);
    let mut gpioe = dp.GPIOE.split(&mut rcc.ahb);

    // --- Светодиоды (PE8 - PE15) ---
    let mut ld3 = gpioe
        .pe9
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper);
    let mut ld5 = gpioe
        .pe10
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper);
    let mut ld7 = gpioe
        .pe11
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper);
    let mut ld9 = gpioe
        .pe12
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper);
    let mut ld10 = gpioe
        .pe13
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper);
    let mut ld8 = gpioe
        .pe14
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper);
    let mut ld6 = gpioe
        .pe15
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper);
    let mut ld4 = gpioe
        .pe8
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper);

    // --- UART (PC4/PC5) ---
    let tx = gpioc
        .pc4
        .into_af7_push_pull(&mut gpioc.moder, &mut gpioc.otyper, &mut gpioc.afrl);
    let rx = gpioc
        .pc5
        .into_af7_push_pull(&mut gpioc.moder, &mut gpioc.otyper, &mut gpioc.afrl);
    let mut serial = Serial::new(dp.USART1, (tx, rx), 115200.Bd(), clocks, &mut rcc.apb2);

    // --- I2C1 (PB6/PB7) ---
    let scl = gpiob
        .pb6
        .into_af4_open_drain(&mut gpiob.moder, &mut gpiob.otyper, &mut gpiob.afrl);
    let sda = gpiob
        .pb7
        .into_af4_open_drain(&mut gpiob.moder, &mut gpiob.otyper, &mut gpiob.afrl);
    let i2c = I2c::new(dp.I2C1, (scl, sda), 100_000.Hz(), clocks, &mut rcc.apb1);

    let mut delay = Delay::new(cp.SYST, clocks);
    let mut sensor = Lsm303agr::new_with_i2c(i2c);
    let _ = sensor.init();
    let _ =
        sensor.set_mag_mode_and_odr(&mut delay, MagMode::HighResolution, MagOutputDataRate::Hz10);

    // Границы калибровки (сырые значения)
    let mut min_x = 32767.0;
    let mut max_x = -32768.0;
    let mut min_y = 32767.0;
    let mut max_y = -32768.0;

    writeln!(
        serial,
        "\r\n--- Final Compass: Calibration + Filtering ---\r"
    )
    .ok();

    loop {
        if let Ok(mag_field) = sensor.magnetic_field() {
            // ГАРАНТИРОВАННО существующие методы в v0.3.0
            let rx = mag_field.x_unscaled() as f32;
            let ry = mag_field.y_unscaled() as f32;

            // Обновляем границы (крути плату!)
            if rx < min_x {
                min_x = rx;
            }
            if rx > max_x {
                max_x = rx;
            }
            if ry < min_y {
                min_y = ry;
            }
            if ry > max_y {
                max_y = ry;
            }

            let dx = max_x - min_x;
            let dy = max_y - min_y;

            // Начинаем работу только когда размах превысит порог шума (200 единиц)
            if dx > 200.0 && dy > 200.0 {
                let off_x = (max_x + min_x) / 2.0;
                let off_y = (max_y + min_y) / 2.0;

                let x = rx - off_x;
                let y = ry - off_y;

                let mut heading = y.atan2(x) * (180.0 / core::f32::consts::PI);
                if heading < 0.0 {
                    heading += 360.0;
                }

                // Сброс светодиодов
                ld3.set_low().ok();
                ld5.set_low().ok();
                ld7.set_low().ok();
                ld9.set_low().ok();
                ld10.set_low().ok();
                ld8.set_low().ok();
                ld6.set_low().ok();
                ld4.set_low().ok();

                match heading {
                    h if h > 337.5 || h <= 22.5 => {
                        ld3.set_high().ok();
                    }
                    h if h > 22.5 && h <= 67.5 => {
                        ld5.set_high().ok();
                    }
                    h if h > 67.5 && h <= 112.5 => {
                        ld7.set_high().ok();
                    }
                    h if h > 112.5 && h <= 157.5 => {
                        ld9.set_high().ok();
                    }
                    h if h > 157.5 && h <= 202.5 => {
                        ld10.set_high().ok();
                    }
                    h if h > 202.5 && h <= 247.5 => {
                        ld8.set_high().ok();
                    }
                    h if h > 247.5 && h <= 292.5 => {
                        ld6.set_high().ok();
                    }
                    _ => {
                        ld4.set_high().ok();
                    }
                }
                writeln!(
                    serial,
                    "Heading: {:.1} | Deltas X:{:.0} Y:{:.0}\r",
                    heading, dx, dy
                )
                .ok();
            } else {
                writeln!(serial, "ROTATE 360 DEG! Deltas: X:{:.0} Y:{:.0}\r", dx, dy).ok();
            }
        }
        delay.delay_ms(150_u16);
    }
}
