use std::fmt;

#[derive(Clone, Copy, Debug)]
pub enum Error {
    SymbTimeoutMsbOverflow(u8),
    OutputPowerOverflow(u8),
    MaxPowerOverflow(u8),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::SymbTimeoutMsbOverflow(v) => {
                write!(f, "SymbTimeoutMsb overflow (max: 3): {v:02X?})")
            }
            Error::OutputPowerOverflow(v) => {
                write!(f, "OutputPower overflow (max: 15): {v:02X?}")
            }
            Error::MaxPowerOverflow(v) => {
                write!(f, "MaxPower overflow (max: 7): {v:02X?}")
            }
        }
    }
}
