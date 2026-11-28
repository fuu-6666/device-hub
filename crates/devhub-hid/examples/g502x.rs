//! Checks the wired G502 X through the same driver entry point as Device HUB.
use devhub_core::backend::{DeviceDriver, HubError, HubResult};
use devhub_core::model::{ButtonAction, Change, KeyStroke, SettingValue};

fn main() -> HubResult<()> {
    let hub = devhub_hid::connect()?;
    let device = hub
        .scan()?
        .into_iter()
        .find(|device| device.vid == 0x046d && device.pid == 0xc099)
        .ok_or(HubError::Unsupported("有線 G502 X が接続されていません"))?;
    let driver = hub.driver(&device.id)?;
    let original = driver.read()?;
    let mouse = original.mouse.as_ref().unwrap();
    println!(
        "{}, FW {:?}, profile {}, stage {}, DPI {:?}, rate {:?}, {} bindings",
        device.name,
        driver.info().firmware,
        original.profile.active + 1,
        mouse.active_stage + 1,
        mouse.stages.iter().map(|stage| stage.x).collect::<Vec<_>>(),
        original.settings.get("polling_wired"),
        mouse.buttons.len()
    );
    if std::env::args().any(|arg| arg == "--stress-read") {
        for _ in 0..64 {
            driver.read()?;
        }
        println!("64 repeated reads completed on the same driver.");
        return Ok(());
    }
    if !std::env::args().any(|arg| arg == "--verify-write") {
        return Ok(());
    }

    let stage = Change::ActiveStage(mouse.active_stage);
    round_trip(
        driver.as_ref(),
        Change::ActiveStage((mouse.active_stage + 1) % mouse.stages.len()),
        stage.clone(),
        "active DPI stage",
    )?;
    if original.profile.names.len() > 1 {
        let next = (original.profile.active as usize + 1) % original.profile.names.len();
        round_trip(
            driver.as_ref(),
            Change::Profile(next as u8),
            Change::Profile(original.profile.active),
            "active profile",
        )?;
        driver.apply(&stage)?;
    }
    let polling = |value| Change::Setting {
        id: "polling_wired".into(),
        value,
    };
    let rate = original.settings["polling_wired"].clone();
    let next = if rate == SettingValue::Choice(500) {
        1000
    } else {
        500
    };
    round_trip(
        driver.as_ref(),
        polling(SettingValue::Choice(next)),
        polling(rate),
        "polling rate",
    )?;
    let caps = driver.caps().mouse.unwrap();
    let mut edited = mouse.stages.clone();
    let dpi = &mut edited[mouse.active_stage].x;
    *dpi = if *dpi == caps.dpi_max {
        *dpi - caps.dpi_step
    } else {
        *dpi + caps.dpi_step
    };
    let dpi_change = |stages| Change::DpiStages {
        stages,
        active: mouse.active_stage,
    };
    round_trip(
        driver.as_ref(),
        dpi_change(edited),
        dpi_change(mouse.stages.clone()),
        "saved DPI",
    )?;
    let button = |action| Change::Button { slot: 8, action };
    if !matches!(mouse.buttons[8], ButtonAction::Unsupported { .. }) {
        let mut key = KeyStroke {
            mods: 0,
            usage: 0x73,
        };
        if mouse.buttons[8] == ButtonAction::Key(key.clone()) {
            key.usage = 0x72;
        }
        round_trip(
            driver.as_ref(),
            button(ButtonAction::Key(key)),
            button(mouse.buttons[8].clone()),
            "button binding",
        )?;
    }
    if driver.read()? != original {
        return Err(HubError::Protocol(
            "最終状態が検証前の状態と一致しません".into(),
        ));
    }
    Ok(())
}

fn round_trip(
    driver: &dyn DeviceDriver,
    change: Change,
    original: Change,
    name: &str,
) -> HubResult<()> {
    let applied = driver
        .apply(&change)
        .and_then(|_| expect(driver, &change, name));
    let restored = driver
        .apply(&original)
        .and_then(|_| expect(driver, &original, name));
    restored?;
    applied?;
    println!("Verified and restored {name}");
    Ok(())
}

fn expect(driver: &dyn DeviceDriver, change: &Change, name: &str) -> HubResult<()> {
    let state = driver.read()?;
    let mouse = state.mouse.as_ref().unwrap();
    let expected = match change {
        Change::Profile(profile) => state.profile.active == *profile,
        Change::Setting { id, value } => state.settings.get(id) == Some(value),
        Change::ActiveStage(stage) => mouse.active_stage == *stage,
        Change::DpiStages { stages, active } => {
            mouse.stages == *stages && mouse.active_stage == *active
        }
        Change::Button { slot, action } => mouse.buttons[*slot] == *action,
        _ => false,
    };
    if expected {
        Ok(())
    } else {
        Err(HubError::Protocol(format!("{name}: readback mismatch")))
    }
}
