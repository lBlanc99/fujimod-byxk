//! The XP4 SPI and GPIO connection to an X-mount lens.
//!
//! The body supplies power over two GPIO outputs. The lens drives detect and
//! sense, and pulls ready low during startup and operations. The GPIO bank
//! applies the scheduled ready changes and routes the ready interrupt.
use crate::spi::Input;
use fujimod_emulator_devices::{checkpoint::Checkpoint, parts::gpio::InputIrq};
use fujimod_emulator_ip::socionext::gpio::{OutputWatcher, Pins, SharedPins, SharedWatcher};
use fujimod_emulator_parts_io::serial::{Frame, Wire};
use fujimod_emulator_parts_lens::x_mount::{
    ApertureStateLayout, Pins as LensPins, Port, Spec, UNDRIVEN_BYTE as UNDRIVEN, ZoomStateLayout,
};
pub use fujimod_emulator_parts_lens::x_mount::{Description, DescriptionTiming, Timing};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::sync::{Arc, Mutex};

const KIND: &str = "xp4-lens-link";

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pad {
    pub port: usize,
    pub pin: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Signal {
    pub port: usize,
    pub pin: usize,
    pub active_high: bool,
}

/// Explicit wiring and model inputs for one XP4 lens connector.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub base: u64,
    pub miso_high: bool,
    pub detect: Signal,
    pub ready: InputIrq,
    pub supplies: [Signal; 2],
    pub sense: Vec<Pad>,
    pub sense_unpowered: Vec<bool>,
    pub timing: Timing,
    /// Board ticks per second, for the lens description's microsecond timing.
    pub ticks_per_second: u64,
    pub lens: fujimod_emulator_parts_lens::x_mount::Description,
    pub mounted: bool,
    /// The supply follows the data register alone. Otherwise a pad set in
    /// either of the bank's first two registers counts as driven.
    #[serde(default)]
    pub supply_data_only: bool,
}

impl Config {
    fn validate(&self) -> Result<(), String> {
        let pads = [
            (self.detect.port, self.detect.pin),
            (self.ready.port, self.ready.pin),
        ]
        .into_iter()
        .chain(self.supplies.iter().map(|pad| (pad.port, pad.pin)))
        .chain(self.sense.iter().map(|pad| (pad.port, pad.pin)));
        let mut seen = std::collections::BTreeSet::new();
        for (port, pin) in pads {
            if port >= 16 || pin >= 16 || !seen.insert((port, pin)) {
                return Err("Invalid or repeated GPIO pad in XP4 lens wiring".into());
            }
        }
        if self.sense.is_empty() || self.sense.len() != self.sense_unpowered.len() {
            return Err("XP4 lens sense pads and levels must match".into());
        }
        if !(32..512).contains(&self.ready.line) {
            return Err("XP4 lens ready requires a shared GIC input".into());
        }
        Ok(())
    }
}

struct State {
    config: Config,
    lens: Port,
    pending_power_sync: bool,
}

impl State {
    fn supplies_on(&self, pins: &Pins) -> bool {
        self.config.supplies.iter().all(|pad| {
            let mut output = pins.register(pad.port, 0);
            if !self.config.supply_data_only {
                output |= pins.register(pad.port, 1);
            }
            (output & (1 << pad.pin) != 0) == pad.active_high
        })
    }

    fn apply_presence(&self, pins: &mut Pins) {
        let detect = self.config.detect;
        pins.set_input(
            detect.port,
            detect.pin,
            self.config.mounted == detect.active_high,
        );
        if self.config.mounted {
            for (pad, &high) in self.config.sense.iter().zip(&self.config.sense_unpowered) {
                pins.set_input(pad.port, pad.pin, high);
            }
        }
        let ready = self.config.ready;
        pins.set_input(ready.port, ready.pin, true);
    }
}

impl OutputWatcher for State {
    fn output_changed(&mut self, pins: &mut Pins, port: usize, pin: usize, _high: bool, now: u64) {
        if !self.config.mounted
            || !self
                .config
                .supplies
                .iter()
                .any(|pad| (pad.port, pad.pin) == (port, pin))
        {
            return;
        }
        let powered = self.supplies_on(pins);
        if powered == self.lens.powered() {
            return;
        }
        self.lens.tick(now, LensPins::supplied(powered));

        let ready = self.config.ready;
        pins.cancel_inputs(ready.port, ready.pin);
        if powered {
            let low = now.saturating_add(self.config.timing.startup_ticks);
            let high = low.saturating_add(self.config.timing.busy_ticks);
            pins.drive_input(low, ready.port, ready.pin, false).unwrap();
            pins.drive_input(high, ready.port, ready.pin, true).unwrap();
        } else {
            pins.drive_input(now, ready.port, ready.pin, true).unwrap();
        }
    }
}

/// The SPI input and the external aperture-ring input share the same lens.
#[derive(Clone)]
pub struct LensLink {
    pins: SharedPins,
    state: Arc<Mutex<State>>,
}

impl LensLink {
    pub fn new(pins: SharedPins, config: Config) -> Result<Self, String> {
        config.validate()?;
        let spec = Spec::invented(&config.lens)
            .map_err(|error| format!("XP4 lens {}: {error}", config.lens.id))?;
        // Every XP4 firmware decodes the APERTURE_STATE stop index from the
        // reply's high byte (ldrh, lsr #8, strb): X-T4 2.12 0x0132ab04,
        // X-E4 2.01 0x0132f4bc, X-T3 5.11 0x011df70c, X-T30 2.01 0x011c1f94.
        let lens = Port::with_timing(
            spec,
            config.timing,
            ApertureStateLayout::StopByte,
            ZoomStateLayout::StepLowByte,
            config.ticks_per_second,
        )?;
        let state = State {
            config,
            lens,
            pending_power_sync: false,
        };
        let mut bank = pins.lock().map_err(|_| "GPIO pins poisoned")?;
        state.apply_presence(&mut bank);
        let state = Arc::new(Mutex::new(state));
        let watcher: SharedWatcher = state.clone();
        bank.watch(0, watcher.clone());
        bank.watch(1, watcher);
        drop(bank);
        Ok(Self { pins, state })
    }

    fn lock(&self) -> Result<std::sync::MutexGuard<'_, State>, String> {
        self.state
            .lock()
            .map_err(|_| "XP4 lens link poisoned".into())
    }

    pub fn set_aperture_ring(&self, ring: u16) -> Result<(), String> {
        let state = self.lock()?;
        if !state.config.mounted {
            return Err("XP4 lens mount is empty".into());
        }
        state.lens.set_aperture_ring(ring)
    }
    /// Remove the mounted lens, dropping detect and cancelling pending ready edges.
    pub fn detach_lens(&self) -> Result<(), String> {
        // GPIO output watchers take these locks in the same order.
        let mut pins = self.pins.lock().map_err(|_| "GPIO pins poisoned")?;
        let mut state = self.lock()?;
        if !state.config.mounted {
            return Err("the XP4 X-mount is already empty".into());
        }
        state.lens.detach()?;
        state.config.mounted = false;
        state.pending_power_sync = false;
        let ready = state.config.ready;
        pins.cancel_inputs(ready.port, ready.pin);
        state.apply_presence(&mut pins);
        Ok(())
    }
    /// Fit a lens described by a catalog part document onto an empty mount.
    pub fn attach_lens(&self, part: &Value) -> Result<(), String> {
        // GPIO output watchers take these locks in the same order.
        let mut pins = self.pins.lock().map_err(|_| "GPIO pins poisoned")?;
        let mut state = self.lock()?;
        if state.config.mounted {
            return Err("remove the mounted lens before fitting another".into());
        }
        let description =
            fujimod_emulator_parts_lens::x_mount::description_from_document(part.clone())?;
        let spec = Spec::invented(&description)
            .map_err(|error| format!("XP4 lens {}: {error}", description.id))?;
        state.lens.replace(spec)?;
        state.config.lens = description;
        state.config.mounted = true;
        state.pending_power_sync = true;
        let ready = state.config.ready;
        pins.cancel_inputs(ready.port, ready.pin);
        state.apply_presence(&mut pins);
        Ok(())
    }
    /// The mounted lens (`None` for an empty mount). The board attaches its focus motor to the
    /// image models' virtual focus (`fujimod_emulator_imaging::focus::attach_lens`), as the XP5
    /// X-mount wire does, so the picture and the focus statistics follow the stock AF's moves.
    pub fn mounted_lens(&self) -> Result<Option<Port>, String> {
        let state = self.lock()?;
        Ok(state.config.mounted.then(|| state.lens.clone()))
    }
    fn sync_power(&self, tick: u64) -> Result<(), String> {
        // GPIO output watchers take these locks in the same order.
        let mut pins = self.pins.lock().map_err(|_| "GPIO pins poisoned")?;
        let mut state = self.lock()?;
        if state.pending_power_sync {
            state.pending_power_sync = false;
            if state.config.mounted && state.supplies_on(&pins) && !state.lens.powered() {
                state.lens.tick(tick, LensPins::supplied(true));
                let ready = state.config.ready;
                pins.cancel_inputs(ready.port, ready.pin);
                let low = tick.saturating_add(state.config.timing.startup_ticks);
                let high = low.saturating_add(state.config.timing.busy_ticks);
                pins.drive_input(low, ready.port, ready.pin, false)?;
                pins.drive_input(high, ready.port, ready.pin, true)?;
            }
        }
        Ok(())
    }
    /// Answer every undeclared request with zero, as discovery mode does.
    pub fn set_discovery(&self, discovery: bool) -> Result<(), String> {
        self.lock()?.lens.set_discovery(discovery);
        Ok(())
    }
}

impl Input for LensLink {
    fn exchange(&mut self, bits: u32, tx: u16, tick: u64) -> Result<u16, String> {
        self.exchange_in_mode(bits, 3, tx, tick)
    }

    fn next_deadline(&self) -> Option<u64> {
        self.state
            .lock()
            .is_ok_and(|state| state.pending_power_sync)
            .then_some(0)
    }

    fn advance(&mut self, tick: u64) {
        let _ = self.sync_power(tick);
    }

    fn exchange_in_mode(
        &mut self,
        bits: u32,
        mode: u32,
        tx: u16,
        tick: u64,
    ) -> Result<u16, String> {
        if bits != 8 || mode != 3 {
            return Err("X-mount lens requires 8-bit SPI mode 3 transfers".into());
        }

        self.sync_power(tick)?;
        // GPIO output watchers take these locks in the same order.
        let mut pins = self.pins.lock().map_err(|_| "GPIO pins poisoned")?;
        let mut state = self.lock()?;
        let powered = state.lens.powered();
        state.lens.tick(tick, LensPins::supplied(powered));
        if !state.lens.serving() {
            return Ok(if state.config.miso_high { UNDRIVEN } else { 0 });
        }

        let previous = state.lens.ready_release_tick();
        let frame = Frame {
            bits: 8,
            mode: 3,
            word: tx,
        };
        let token = state.lens.begin(frame)?;
        let rx = state.lens.finish(token, frame, tick)?;
        let release = state.lens.ready_release_tick();
        if release != previous
            && let Some(until) = release
        {
            let ready = state.config.ready;
            pins.cancel_inputs(ready.port, ready.pin);
            pins.drive_input(tick, ready.port, ready.pin, false)?;
            pins.drive_input(until, ready.port, ready.pin, true)?;
        }
        Ok(rx)
    }

    fn checkpoint(&self) -> Result<Checkpoint, String> {
        let state = self.lock()?;
        Ok(Checkpoint::encode(KIND, &state.config)?.with_children(vec![state.lens.checkpoint()?]))
    }

    fn validate_checkpoint(&self, data: &Checkpoint) -> Result<(), String> {
        let state = self.lock()?;
        let [lens] = data.children() else {
            return Err("XP4 lens link checkpoint requires one lens".into());
        };
        if data.decode::<Config>(KIND)? != state.config || !data.blobs().is_empty() {
            return Err("XP4 lens link checkpoint differs".into());
        }
        state.lens.validate_checkpoint(lens)
    }

    fn restore_checkpoint(&mut self, data: &Checkpoint) -> Result<(), String> {
        self.validate_checkpoint(data)?;
        self.lock()?.lens.restore_checkpoint(&data.children()[0])
    }

    fn save(&self) -> Value {
        let state = self.state.lock().unwrap();
        json!({"kind": KIND, "config": state.config, "lens": state.lens.save()})
    }

    fn restore(&mut self, value: &Value) -> Result<(), String> {
        let mut state = self.lock()?;
        if value["kind"] != KIND || value["config"] != json!(state.config) {
            return Err("XP4 lens link saved state differs".into());
        }
        state.lens.restore(&value["lens"])
    }

    fn lens_aperture_ring(
        &self,
    ) -> Option<&(dyn fujimod_emulator_devices::capability::LensApertureRing + 'static)> {
        Some(self)
    }

    fn lens_aperture_ring_mut(
        &mut self,
    ) -> Option<&mut (dyn fujimod_emulator_devices::capability::LensApertureRing + 'static)> {
        Some(self)
    }

    fn lens_zoom_ring(
        &self,
    ) -> Option<&(dyn fujimod_emulator_devices::capability::LensZoomRing + 'static)> {
        Some(self)
    }

    fn lens_zoom_ring_mut(
        &mut self,
    ) -> Option<&mut (dyn fujimod_emulator_devices::capability::LensZoomRing + 'static)> {
        Some(self)
    }

    fn lens_mount(
        &self,
    ) -> Option<&(dyn fujimod_emulator_devices::capability::LensMount + 'static)> {
        Some(self)
    }

    fn lens_mount_mut(
        &mut self,
    ) -> Option<&mut (dyn fujimod_emulator_devices::capability::LensMount + 'static)> {
        Some(self)
    }
}

impl fujimod_emulator_devices::capability::LensApertureRing for LensLink {
    fn aperture_ring(&self) -> Result<u16, String> {
        let state = self.lock()?;
        if !state.config.mounted {
            return Ok(0);
        }
        Ok(state.lens.aperture_ring())
    }
    fn set_aperture_ring(&mut self, f_tenths: u16) -> Result<(), String> {
        let state = self.lock()?;
        if !state.config.mounted {
            return Ok(());
        }
        state.lens.set_aperture_ring(f_tenths)
    }
    fn aperture_ring_stops(&self) -> Option<Vec<u16>> {
        let state = self.lock().ok()?;
        state
            .config
            .mounted
            .then(|| state.lens.aperture_ring_stops())
    }
}

impl fujimod_emulator_devices::capability::LensZoomRing for LensLink {
    fn zoom_step(&self) -> Result<u8, String> {
        let state = self.lock()?;
        if !state.config.mounted {
            return Ok(0);
        }
        Ok(state.lens.zoom_step())
    }
    fn set_zoom_step(&mut self, step: u8) -> Result<(), String> {
        let state = self.lock()?;
        if !state.config.mounted {
            return if step == 0 {
                Ok(())
            } else {
                Err("the X-mount has no lens to zoom".into())
            };
        }
        state.lens.set_zoom_step(step)
    }
}

impl fujimod_emulator_devices::capability::LensMount for LensLink {
    fn detach_lens(&mut self) -> Result<(), String> {
        LensLink::detach_lens(self)
    }
    fn attach_lens(&mut self, part: &Value) -> Result<(), String> {
        LensLink::attach_lens(self, part)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fujimod_emulator_devices::capability::LensMount;

    fn sample_config(mounted: bool) -> Config {
        let part: Value = serde_json::from_str(include_str!(
            "../../../catalog/parts/xf16-80-lens/part.json"
        ))
        .unwrap();
        let lens = fujimod_emulator_parts_lens::x_mount::description_from_document(part).unwrap();
        Config {
            base: 0,
            miso_high: true,
            detect: Signal {
                port: 2,
                pin: 0,
                active_high: false,
            },
            ready: InputIrq {
                port: 3,
                pin: 0,
                line: 182,
                active_high: false,
            },
            supplies: [
                Signal {
                    port: 0,
                    pin: 0,
                    active_high: true,
                },
                Signal {
                    port: 1,
                    pin: 0,
                    active_high: true,
                },
            ],
            sense: vec![Pad { port: 2, pin: 1 }],
            sense_unpowered: vec![false],
            timing: Timing {
                startup_ticks: 100,
                busy_ticks: 100,
                operation_ticks: 100,
            },
            ticks_per_second: 1_000_000,
            lens,
            mounted,
            supply_data_only: false,
        }
    }

    #[test]
    fn lens_mount_detach_and_attach_toggle_presence_and_refuse_invalid_states() {
        let pins = Pins::new([0xffff; 16]);
        let mut link = LensLink::new(pins.clone(), sample_config(true)).unwrap();
        let alt_part: Value = serde_json::from_str(include_str!(
            "../../../catalog/parts/xf50mmf1.0-r-wr-lens/part.json"
        ))
        .unwrap();

        // Initially mounted: detect is asserted (active low -> 0).
        assert!(!pins.lock().unwrap().input(2, 0));
        assert!(LensMount::attach_lens(&mut link, &alt_part).is_err());

        // Detach clears mounted state and deasserts detect (high).
        LensMount::detach_lens(&mut link).unwrap();
        assert!(pins.lock().unwrap().input(2, 0));
        assert!(link.mounted_lens().unwrap().is_none());
        assert!(LensMount::detach_lens(&mut link).is_err());

        // Attach mounts the replacement lens and asserts detect again.
        LensMount::attach_lens(&mut link, &alt_part).unwrap();
        assert!(!pins.lock().unwrap().input(2, 0));
        assert!(link.mounted_lens().unwrap().is_some());
        assert!(LensMount::attach_lens(&mut link, &alt_part).is_err());
    }

    #[test]
    fn replacement_lens_syncs_power_when_supplies_stay_on() {
        let pins = Pins::new([0xffff; 16]);
        let mut link = LensLink::new(pins.clone(), sample_config(true)).unwrap();
        struct NoOpHost;
        impl fujimod_emulator_devices::bus::Host for NoOpHost {
            fn now(&self) -> u64 {
                0
            }
            fn schedule(&mut self, _: usize, _: u64, _: u64) {}
            fn set_irq(&mut self, _: u32, _: bool) {}
            fn raise_irq(&mut self, _: usize, _: u32) -> Result<(), String> {
                Ok(())
            }
            fn ram_read(&self, _: u64, _: &mut [u8]) -> Result<(), String> {
                Err("no ram".into())
            }
            fn ram_write(&mut self, _: u64, _: &[u8]) -> Result<(), String> {
                Err("no ram".into())
            }
            fn record(&mut self, _: fujimod_emulator_devices::Record) {}
        }
        // Drive both active-high supply pads on (ports 0 and 1, pin 0) via the GPIO device.
        let mut gpio = fujimod_emulator_ip::socionext::gpio::Gpio::new(0, pins.clone()).unwrap();
        let mut host = NoOpHost;
        let mut cx = fujimod_emulator_devices::bus::Cx::new(&mut host, 0, 0, 0);
        use fujimod_emulator_devices::bus::Device;
        gpio.write(&mut cx, 0x00, 4, 0x0001_0001);
        gpio.write(&mut cx, 0x40, 4, 0x0001_0001);
        assert!(link.mounted_lens().unwrap().unwrap().powered());
        assert_eq!(pins.lock().unwrap().pending_inputs().len(), 2);

        let alt_part: Value = serde_json::from_str(include_str!(
            "../../../catalog/parts/xf50mmf1.0-r-wr-lens/part.json"
        ))
        .unwrap();
        link.detach_lens().unwrap();
        link.attach_lens(&alt_part).unwrap();
        assert!(!link.mounted_lens().unwrap().unwrap().powered());
        assert_eq!(link.next_deadline(), Some(0));

        // The next device update powers the replacement lens and schedules its ready pulse.
        link.advance(1000);
        assert!(link.mounted_lens().unwrap().unwrap().powered());
        assert_eq!(link.next_deadline(), None);
        assert_eq!(pins.lock().unwrap().pending_inputs().len(), 2);
        assert_eq!(pins.lock().unwrap().pending_inputs()[0].at, 1100);
        assert!(!pins.lock().unwrap().pending_inputs()[0].high);
        assert_eq!(pins.lock().unwrap().pending_inputs()[1].at, 1200);
        assert!(pins.lock().unwrap().pending_inputs()[1].high);

        // Once past startup time, SPI exchanges reach the replacement lens.
        let _ = link.exchange(8, 0, 1_001_000).unwrap();
        assert!(link.mounted_lens().unwrap().unwrap().serving());
    }
}
