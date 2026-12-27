use super::Motor;

/// Trait for motors wired over RS-485.
#[allow(async_fn_in_trait)]
pub trait Rs485Motor: Motor {
    /// Read encoder position for the active tracking loop, in steps.
    async fn read_feedback_position(&mut self) -> Result<i32, Self::Error> {
        self.read_absolute_position().await
    }

    /// The position (steps) in the drive's answer to the last position
    /// command, once. Whether that is the measured one is up to the drive.
    fn take_position_reply(&mut self) -> Option<i32> {
        None
    }
    async fn read_current_amps(&mut self) -> Result<f32, Self::Error>;

    /// True when the motor has not restarted since it was last enabled, so
    /// its position still counts from the last homing. Default: unknown.
    async fn zero_kept(&mut self) -> Result<bool, Self::Error> {
        Ok(false)
    }
    async fn tracking_limits(&mut self, rpm_and_ramp: Option<(u16, u16)>) -> Result<(), Self::Error>;

    /// See [`Board::drive_gains`](crate::Board::drive_gains).
    async fn read_gains(&mut self) -> Result<Option<crate::tuning::Gains>, Self::Error> {
        Ok(None)
    }

    /// Change a gain without storing it: it lasts until a power cycle.
    async fn write_gain(&mut self, _gain: crate::tuning::Gain, _value: u16) -> Result<(), Self::Error> {
        Ok(())
    }

    /// Write the acceleration register used for normal tracking.
    async fn set_ramp(&mut self, _ramp: u16) -> Result<(), Self::Error> {
        Ok(())
    }

    /// Set the motor's direction polarity in its running register.
    ///
    /// Does not persist to EEPROM - the board rewrites this on every homing
    /// cycle from its own config, matching the reference OSSM firmware's
    /// pattern. When `reverse == true`, the motor's built-in homing seeks the
    /// opposite direction and positive step commands produce opposite physical
    /// motion. When coupled with a corresponding sign flip in
    /// `MechanicalConfig::mm_to_steps`, the net physical motion for a given
    /// mm command is consistent.
    ///
    /// Default no-op for motors without a configurable polarity register.
    async fn set_dir_polarity(&mut self, _reverse: bool) -> Result<(), Self::Error> {
        Ok(())
    }
}
