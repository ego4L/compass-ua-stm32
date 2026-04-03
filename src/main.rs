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

    let mut ld3 = gpioe
        .pe9
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper); // N
    let mut ld5 = gpioe
        .pe10
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper); // NE
    let mut ld7 = gpioe
        .pe11
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper); // E
    let mut ld9 = gpioe
        .pe12
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper); // SE
    let mut ld10 = gpioe
        .pe13
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper); // S
    let mut ld8 = gpioe
        .pe14
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper); // SW
    let mut ld6 = gpioe
        .pe15
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper); // W
    let mut ld4 = gpioe
        .pe8
        .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper); // NW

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

    writeln!(serial, "\r\n--- Compass Debug Mode: Angle + LED ---\r").ok();

    let mut sensor = Lsm303agr::new_with_i2c(i2c);
    let _ = sensor.init();
    let _ =
        sensor.set_mag_mode_and_odr(&mut delay, MagMode::HighResolution, MagOutputDataRate::Hz10);

    loop {
        if let Ok(mag_field) = sensor.magnetic_field() {
            let x = mag_field.x_unscaled() as f32;
            let y = mag_field.y_unscaled() as f32;

            if x != 0.0 || y != 0.0 {
                let mut heading = y.atan2(x) * (180.0 / core::f32::consts::PI);
                if heading < 0.0 {
                    heading += 360.0;
                }

                ld3.set_low().ok();
                ld5.set_low().ok();
                ld7.set_low().ok();
                ld9.set_low().ok();
                ld10.set_low().ok();
                ld8.set_low().ok();
                ld6.set_low().ok();
                ld4.set_low().ok();

                let direction = match heading {
                    h if h > 337.5 || h <= 22.5 => {
                        ld3.set_high().ok();
                        "North (LD3)"
                    }
                    h if h > 22.5 && h <= 67.5 => {
                        ld5.set_high().ok();
                        "North-East (LD5)"
                    }
                    h if h > 67.5 && h <= 112.5 => {
                        ld7.set_high().ok();
                        "East (LD7)"
                    }
                    h if h > 112.5 && h <= 157.5 => {
                        ld9.set_high().ok();
                        "South-East (LD9)"
                    }
                    h if h > 157.5 && h <= 202.5 => {
                        ld10.set_high().ok();
                        "South (LD10)"
                    }
                    h if h > 202.5 && h <= 247.5 => {
                        ld8.set_high().ok();
                        "South-West (LD8)"
                    }
                    h if h > 247.5 && h <= 292.5 => {
                        ld6.set_high().ok();
                        "West (LD6)"
                    }
                    _ => {
                        ld4.set_high().ok();
                        "North-West (LD4)"
                    }
                };

                writeln!(
                    serial,
                    "Heading: {:.1} deg | Active LED: {}\r",
                    heading, direction
                )
                .ok();
            }
        }

        delay.delay_ms(150_u16);
    }
}
