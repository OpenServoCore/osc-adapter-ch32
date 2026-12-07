//! USART-baud provider - binds `UsartBaud` to USART3's BRR. Owns the
//! `BaudRate` -> BRR map; every divisor is integer and crystal-exact at
//! 144 MHz, and all sit above the V305's USARTDIV >= 1 floor (BRR >= 16).

use ch32_metapac::USART3;
use osc_adapter_protocol::bus::TB_RATES;
use osc_bus_controller::engine::MIN_BPS;
use osc_bus_controller::traits::RateRefused;
use osc_servo_abi::baud::BaudRate;

use crate::hal::rcc::PCLK1_HZ;
use crate::hal::usart;

/// Production binding to USART3's BRR register.
pub struct UsartBaud;

impl UsartBaud {
    /// Brings USART3 up at `boot`: break detection, both directions, both
    /// DMA requests. The TX wire and the RX ring arm on top of it.
    pub fn init(boot: BaudRate) {
        usart::init_bus(USART3, brr_for(boot));
    }
}

impl osc_bus_controller::traits::UsartBaud for UsartBaud {
    #[inline]
    fn apply(&mut self, baud: BaudRate) {
        usart::set_baud(USART3, brr_for(baud));
    }

    /// Refuses a rate over [`MAX_RAW_BPS`]. The engine asks for none under
    /// `MIN_BPS`, whose divisor fits BRR's 16 bits.
    fn apply_raw(&mut self, bps: u32) -> Result<(), RateRefused> {
        usart::set_baud(USART3, raw_brr(bps).ok_or(RateRefused)?);
        Ok(())
    }
}

pub const fn brr_for(baud: BaudRate) -> u32 {
    PCLK1_HZ / baud.as_hz()
}

/// The fastest raw rate: USARTDIV >= 1 is the silicon minimum (BRR >= 16 at
/// 16x oversampling).
pub const MAX_RAW_BPS: u32 = PCLK1_HZ / 16;

/// Rounded divisor, or `None` over [`MAX_RAW_BPS`].
pub const fn raw_brr(bps: u32) -> Option<u32> {
    if bps > MAX_RAW_BPS {
        return None;
    }
    Some((PCLK1_HZ + bps / 2) / bps)
}

// BRR is 16 bits: 12 of mantissa, 4 of fraction.
const _: () = assert!(matches!(raw_brr(MIN_BPS), Some(brr) if brr <= 0xFFFF));

// Every tinyboot rate within 2% (adapter-protocol sec 6): a clock change that
// breaks one fails the build.
const _: () = {
    let mut i = 0;
    while i < TB_RATES.len() {
        let bps = TB_RATES[i];
        let Some(brr) = raw_brr(bps) else {
            panic!("a tinyboot rate is over the divider's reach");
        };
        let err = (PCLK1_HZ / brr).abs_diff(bps) as u64;
        assert!(
            err * 50 <= bps as u64,
            "a tinyboot rate is off by more than 2%"
        );
        i += 1;
    }
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_divider_reaches_pclk1_over_16_and_no_further() {
        assert_eq!(raw_brr(MAX_RAW_BPS), Some(16));
        assert_eq!(raw_brr(MAX_RAW_BPS + 1), None);
    }

    #[test]
    fn the_slowest_raw_rate_fits_the_divisor_register() {
        assert!(raw_brr(MIN_BPS).is_some_and(|brr| brr <= 0xFFFF));
    }
}
