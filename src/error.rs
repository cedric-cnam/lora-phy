#[derive(Debug)]
pub enum Error {
    CliError(String),
    LoraError(lora::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::CliError(ref err) => write!(f, "CLI error: {err}"),
            Self::LoraError(ref err) => write!(f, "LoRa error: {err}"),
        }
    }
}

impl From<String> for Error {
    fn from(value: String) -> Self {
        Self::CliError(value)
    }
}

impl From<lora::Error> for Error {
    fn from(value: lora::Error) -> Self {
        Self::LoraError(value)
    }
}
