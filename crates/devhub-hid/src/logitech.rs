//! Wired G502 X, HID++ long reports and onboard profile format 4.
use crate::transport::Channel;
use crate::Watcher;
use devhub_core::backend::{DeviceDriver, HubError, HubEvent, HubResult};
use devhub_core::model::*;
use std::cell::Cell;
use std::ffi::CString;
use std::fs::OpenOptions;
use std::io::Write;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const TARGET: u8 = 0xff;
const LONG_REPORT: u8 = 0x11;
const SOFTWARE_ID: u8 = 0x06;
const ONBOARD: u8 = 1;
const SECTOR_SIZE: usize = 255;
const DPI_SLOTS: usize = 5;
const BUTTON_OFFSET: usize = 32;
const RATE_SETTING: &str = "polling_wired";
const BUTTON_NAMES: [&str; 11] = [
    "左クリック",
    "右クリック",
    "ホイールクリック",
    "戻る",
    "DPI シフト",
    "進む",
    "ホイール左",
    "ホイール右",
    "プロファイル",
    "DPI +",
    "DPI −",
];
const MOUSE_BINDINGS: [(MouseFn, [u8; 4]); 9] = [
    (MouseFn::Left, [0x80, 1, 0, 1]),
    (MouseFn::Right, [0x80, 1, 0, 2]),
    (MouseFn::Middle, [0x80, 1, 0, 4]),
    (MouseFn::Back, [0x80, 1, 0, 8]),
    (MouseFn::Forward, [0x80, 1, 0, 16]),
    (MouseFn::ScrollLeft, [0x90, 1, 0, 0]),
    (MouseFn::ScrollRight, [0x90, 2, 0, 0]),
    (MouseFn::ScrollDown, [0x90, 0x10, 0, 0]),
    (MouseFn::ScrollUp, [0x90, 0x11, 0, 0]),
];
const MEDIA_BINDINGS: [(MediaFn, u16); 14] = [
    (MediaFn::PlayPause, 0x00cd),
    (MediaFn::Stop, 0x00b7),
    (MediaFn::Next, 0x00b5),
    (MediaFn::Prev, 0x00b6),
    (MediaFn::VolumeUp, 0x00e9),
    (MediaFn::VolumeDown, 0x00ea),
    (MediaFn::Mute, 0x00e2),
    (MediaFn::Calculator, 0x0192),
    (MediaFn::MyComputer, 0x0194),
    (MediaFn::Browser, 0x0196),
    (MediaFn::Mail, 0x018a),
    (MediaFn::BrightnessUp, 0x006f),
    (MediaFn::BrightnessDown, 0x0070),
    (MediaFn::Refresh, 0x0227),
];

type Sector = [u8; SECTOR_SIZE];

struct Hidpp {
    channel: Channel,
    interrupted: Cell<bool>,
}

impl Hidpp {
    fn new(channel: Channel) -> Self {
        Self {
            channel,
            interrupted: Cell::new(false),
        }
    }

    fn call(&self, feature: u8, function: u8, params: &[u8]) -> HubResult<[u8; 16]> {
        let address = function << 4 | SOFTWARE_ID;
        let mut body = [0; 19];
        body[..3].copy_from_slice(&[TARGET, feature, address]);
        body[3..3 + params.len()].copy_from_slice(params);
        self.channel
            .send_report(LONG_REPORT, &body)
            .map_err(|error| {
                self.interrupted.set(true);
                match error {
                    HubError::Io(ref message)
                        if message.contains("hid_write/WaitForSingleObject")
                            && message.contains("0x000003E5") =>
                    {
                        HubError::Io("G502 X の HID 送信タイムアウト (0x000003E5)".into())
                    }
                    _ => error,
                }
            })?;
        let deadline = Instant::now() + Duration::from_millis(600);
        while Instant::now() < deadline {
            let remaining = deadline.saturating_duration_since(Instant::now());
            let response = self
                .channel
                .recv(remaining.as_millis().max(1) as i32)
                .inspect_err(|_| self.interrupted.set(true))?;
            if response.starts_with(&[LONG_REPORT, TARGET, feature, address]) {
                return response
                    .get(4..20)
                    .and_then(|bytes| bytes.try_into().ok())
                    .ok_or_else(|| protocol("HID++ 応答が短すぎます"));
            }
            if response.starts_with(&[LONG_REPORT, TARGET, 0xff, feature, address]) {
                let code = response.get(5).copied().unwrap_or(0);
                return Err(protocol(format!(
                    "HID++ {feature:02x}/{function:x}: {code:02x}"
                )));
            }
        }
        self.interrupted.set(true);
        Err(protocol("HID++ 応答タイムアウト"))
    }

    fn feature(&self, id: u16) -> HubResult<u8> {
        let found = self.call(0, 0, &id.to_be_bytes())?[0];
        if found == 0 {
            return Err(protocol(format!("HID++ 機能 {id:04x} がありません")));
        }
        Ok(found)
    }

    fn firmware(&self) -> HubResult<String> {
        let feature = self.feature(0x0003)?;
        let count = self.call(feature, 0, &[])?[0];
        for entity in 0..count.min(8) {
            let version = self.call(feature, 1, &[entity])?;
            if version[0] == 0 {
                let name = String::from_utf8_lossy(&version[1..4]);
                let build = u16::from_be_bytes([version[6], version[7]]);
                return Ok(format!(
                    "{} {:02x}.{:02x}.B{build:04x}",
                    name.trim(),
                    version[4],
                    version[5]
                ));
            }
        }
        Err(protocol("アプリケーションファームウェアの情報がありません"))
    }
}

struct Connection {
    path: CString,
    hid: Option<Hidpp>,
}

impl Connection {
    fn exchange<T>(&mut self, operation: impl FnOnce(&Hidpp) -> HubResult<T>) -> HubResult<T> {
        if self.hid.is_none() {
            let api = crate::transport::open()?;
            let device = api
                .open_path(&self.path)
                .map_err(|e| HubError::Io(format!("G502 X の再接続に失敗: {e}")))?;
            self.hid = Some(Hidpp::new(Channel::open(device, 20, 20)));
        }
        let hid = self.hid.as_ref().expect("HID handle was opened");
        let result = operation(hid);
        if hid.interrupted.get() {
            // The mouse may still have processed the report after the host timed out.
            // Invalidate the handle without retrying a possibly completed write.
            self.hid = None;
        }
        result
    }

    fn read<T>(&mut self, operation: impl Fn(&Hidpp) -> HubResult<T>) -> HubResult<T> {
        let result = self.exchange(&operation);
        if result.is_err() && self.hid.is_none() {
            self.exchange(operation)
        } else {
            result
        }
    }
}

struct G502x {
    connection: Mutex<Connection>,
    info: DeviceInfo,
    caps: Capabilities,
    onboard: u8,
    rates: Vec<u8>,
    profiles: Vec<u16>,
}

pub(crate) fn open(
    device: hidapi::HidDevice,
    path: CString,
    mut info: DeviceInfo,
    events: Option<Watcher>,
) -> HubResult<Arc<dyn DeviceDriver>> {
    let hid = Hidpp::new(Channel::open(device, 20, 20));
    let dpi = hid.feature(0x2201)?;
    let rate = hid.feature(0x8060)?;
    let onboard = hid.feature(0x8100)?;
    let desc = hid.call(onboard, 0, &[])?;
    if desc[0..3] != [1, 4, 1]
        || desc[3] != 5
        || desc[5] != 11
        || u16::from_be_bytes([desc[7], desc[8]]) as usize != SECTOR_SIZE
    {
        return Err(HubError::Unsupported("G502 X オンボードメモリ形式"));
    }
    if hid.call(onboard, 2, &[])?[0] != ONBOARD {
        return Err(HubError::Unsupported(
            "G502 X のオンボードメモリモードを有効にしてください",
        ));
    }
    let directory = hid.call(onboard, 5, &[0, 0, 0, 0])?;
    let last = hid.call(onboard, 5, &[0, 0, 0, 16])?;
    let profiles: Vec<_> = directory
        .chunks_exact(4)
        .chain(last.chunks_exact(4).take(1))
        .filter_map(|entry| {
            let address = u16::from_be_bytes([entry[0], entry[1]]);
            (entry[2] == 1 && (1..=5).contains(&address)).then_some(address)
        })
        .collect();
    if profiles.is_empty() {
        return Err(HubError::Unsupported(
            "有効な書き込み可能プロファイルがありません",
        ));
    }
    let limits = hid.call(dpi, 1, &[0])?;
    let min = u16::from_be_bytes([limits[1], limits[2]]) as u32;
    let step = u16::from_be_bytes([limits[3], limits[4]]);
    let max = u16::from_be_bytes([limits[5], limits[6]]) as u32;
    if step & 0xe000 != 0xe000 || step & 0x1fff == 0 || min >= max {
        return Err(protocol("DPI 範囲の形式が一致しません"));
    }
    let mask = hid.call(rate, 0, &[])?[0];
    let rates: Vec<u8> = (1..=8).filter(|ms| mask & (1 << (ms - 1)) != 0).collect();
    info.firmware = hid.firmware().ok();
    let mut caps = Capabilities::empty();
    caps.profiles = Some(ProfileCaps {
        count: profiles.len() as u8,
        renamable: false,
    });
    caps.mouse = Some(MouseCaps {
        dpi_min: min,
        dpi_max: max,
        dpi_step: (step & 0x1fff) as u32,
        dpi_commit_on_release: true,
        min_stages: 1,
        max_stages: DPI_SLOTS,
        xy_split: false,
        stage_colors: false,
        stage_toggle: false,
        buttons: BUTTON_NAMES
            .iter()
            .map(|name| ButtonSlot {
                name: (*name).into(),
            })
            .collect(),
        button_kinds: vec![
            ButtonActionKind::Disabled,
            ButtonActionKind::Mouse,
            ButtonActionKind::Dpi,
            ButtonActionKind::Key,
            ButtonActionKind::Media,
            ButtonActionKind::ProfileCycle,
        ],
        require_left_click: true,
        macros: None,
        live_buttons: vec![],
        adaptive_dpi: None,
    });
    caps.settings.push(SettingSpec::choice(
        RATE_SETTING,
        section::PERFORMANCE,
        "ポーリングレート",
        rates
            .iter()
            .map(|&ms| {
                let hz = 1000 / i64::from(ms);
                ChoiceOpt::new(hz, &format!("{hz} Hz"))
            })
            .collect(),
    ));
    let driver = Arc::new(G502x {
        connection: Mutex::new(Connection {
            path,
            hid: Some(hid),
        }),
        info,
        caps,
        onboard,
        rates,
        profiles,
    });
    if let Some(notify) = events {
        driver.watch(notify);
    }
    Ok(driver)
}

fn protocol(message: impl Into<String>) -> HubError {
    HubError::Protocol(message.into())
}

fn crc(bytes: &[u8]) -> u16 {
    let mut crc = 0xffffu16;
    for &byte in bytes {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
        }
    }
    crc
}

fn dpi_values(sector: &Sector) -> impl Iterator<Item = u32> + '_ {
    sector[3..13]
        .chunks_exact(2)
        .map(|bytes| u32::from(u16::from_le_bytes([bytes[0], bytes[1]])))
}

fn decode_button(raw: [u8; 4], shift: u32) -> ButtonAction {
    use ButtonAction::*;
    if let Some(&(button, _)) = MOUSE_BINDINGS.iter().find(|(_, bytes)| *bytes == raw) {
        return Mouse(button);
    }
    match raw {
        [0xff, ..] | [0x80, 0, 0, 0] | [0x90, 0, 0, 0] => Disabled,
        [0x80, 2, mods, usage] => Key(KeyStroke {
            mods,
            usage: u16::from(usage),
        }),
        [0x80, 3, a, b] => MEDIA_BINDINGS
            .iter()
            .find(|(_, code)| *code == u16::from_be_bytes([a, b]))
            .map(|(action, _)| Media(*action))
            .unwrap_or_else(|| unknown_button(raw)),
        [0x90, 3, 0, 0] => Dpi(DpiFn::Up),
        [0x90, 4, 0, 0] => Dpi(DpiFn::Down),
        [0x90, 5, 0, 0] => Dpi(DpiFn::Cycle),
        [0x90, 7, 0, 0] => Dpi(DpiFn::Shift(shift)),
        [0x90, 0x0a, 0, 0] => ProfileCycle,
        _ => unknown_button(raw),
    }
}

fn unknown_button(raw: [u8; 4]) -> ButtonAction {
    ButtonAction::Unsupported {
        ty: raw[0],
        params: raw[1..].to_vec(),
    }
}

fn encode_button(action: &ButtonAction, sector: &mut Sector) -> HubResult<[u8; 4]> {
    use ButtonAction::*;
    let invalid = || HubError::Invalid("このボタン割り当ては保存できません".into());
    match action {
        Disabled => Ok([0xff; 4]),
        Mouse(button) => MOUSE_BINDINGS
            .iter()
            .find(|(kind, _)| kind == button)
            .map(|(_, bytes)| *bytes)
            .ok_or_else(invalid),
        Key(key) => Ok([
            0x80,
            2,
            key.mods,
            u8::try_from(key.usage).map_err(|_| invalid())?,
        ]),
        Media(action) => {
            let code = MEDIA_BINDINGS
                .iter()
                .find(|(kind, _)| kind == action)
                .map(|(_, code)| *code)
                .ok_or_else(invalid)?;
            let [a, b] = code.to_be_bytes();
            Ok([0x80, 3, a, b])
        }
        Dpi(DpiFn::Up) => Ok([0x90, 3, 0, 0]),
        Dpi(DpiFn::Down) => Ok([0x90, 4, 0, 0]),
        Dpi(DpiFn::Cycle) => Ok([0x90, 5, 0, 0]),
        Dpi(DpiFn::Shift(dpi)) => {
            let stage = dpi_values(sector)
                .position(|value| value == *dpi && value > 0)
                .ok_or_else(|| {
                    HubError::Invalid(
                        "DPI シフトには登録済みの DPI ステージを指定してください".into(),
                    )
                })?;
            sector[2] = stage as u8;
            Ok([0x90, 7, 0, 0])
        }
        ProfileCycle => Ok([0x90, 0x0a, 0, 0]),
        _ => Err(invalid()),
    }
}

impl G502x {
    fn selected(&self, hid: &Hidpp) -> HubResult<(u16, u8)> {
        let active = hid.call(self.onboard, 4, &[])?;
        let stage = hid.call(self.onboard, 0x0b, &[])?[0];
        Ok((u16::from_be_bytes([active[0], active[1]]), stage))
    }

    fn watch(self: &Arc<Self>, notify: Watcher) {
        let weak = Arc::downgrade(self);
        let _ = std::thread::Builder::new()
            .name("g502x-state".into())
            .spawn(move || {
                let mut last = None;
                let mut disconnected = false;
                loop {
                    std::thread::sleep(Duration::from_secs(2));
                    let Some(driver) = weak.upgrade() else { break };
                    let current = {
                        let Ok(mut connection) = driver.connection.try_lock() else {
                            continue;
                        };
                        connection.exchange(|hid| driver.selected(hid))
                    };
                    let Ok(current) = current else {
                        disconnected = true;
                        continue;
                    };
                    let changed = last
                        .replace(current)
                        .is_some_and(|previous| previous != current);
                    if std::mem::take(&mut disconnected) || changed {
                        notify(HubEvent::StateChanged(driver.info.id.clone()));
                    }
                }
            });
    }

    fn read_sector(&self, hid: &Hidpp, address: u16) -> HubResult<Sector> {
        let mut bytes = [0; SECTOR_SIZE];
        let [a, b] = address.to_be_bytes();
        for offset in (0..SECTOR_SIZE)
            .step_by(16)
            .map(|n| n.min(SECTOR_SIZE - 16))
        {
            let block = hid.call(self.onboard, 5, &[a, b, 0, offset as u8])?;
            bytes[offset..offset + 16].copy_from_slice(&block);
        }
        let crc_at = SECTOR_SIZE - 2;
        if crc(&bytes[..crc_at]).to_be_bytes() != bytes[crc_at..] {
            return Err(protocol(format!(
                "プロファイル {address} の CRC が一致しません"
            )));
        }
        Ok(bytes)
    }

    fn set_stage(&self, hid: &Hidpp, stage: u8) -> HubResult<()> {
        hid.call(self.onboard, 0x0c, &[stage])?;
        if hid.call(self.onboard, 0x0b, &[])?[0] != stage {
            return Err(protocol("DPI ステージの読み戻しが一致しません"));
        }
        Ok(())
    }

    fn commit(
        &self,
        hid: &Hidpp,
        address: u16,
        before: &Sector,
        mut after: Sector,
        stage: u8,
    ) -> HubResult<()> {
        if before != &after {
            backup_profile(address, before)?;
            let crc_at = SECTOR_SIZE - 2;
            let checksum = crc(&after[..crc_at]).to_be_bytes();
            after[crc_at..].copy_from_slice(&checksum);
            let [a, b] = address.to_be_bytes();
            hid.call(self.onboard, 6, &[a, b, 0, 0, 0, SECTOR_SIZE as u8])?;
            for chunk in after.chunks(16) {
                let mut padded = [0; 16];
                padded[..chunk.len()].copy_from_slice(chunk);
                hid.call(self.onboard, 7, &padded)?;
            }
            hid.call(self.onboard, 8, &[])?;
            if self.read_sector(hid, address)? != after {
                return Err(protocol("オンボードプロファイルの読み戻しが一致しません"));
            }
            if self.selected(hid)?.0 != address {
                return Ok(());
            }
            hid.call(self.onboard, 3, &address.to_be_bytes())?;
        }
        self.set_stage(hid, stage)
    }
}

fn backup_profile(address: u16, bytes: &Sector) -> HubResult<()> {
    let folder = std::env::var_os("APPDATA")
        .map(PathBuf::from)
        .ok_or_else(|| HubError::Io("APPDATA が見つからず、プロファイルを退避できません".into()))?
        .join("DeviceHub")
        .join("g502x-backups");
    let timestamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let path = folder.join(format!("profile-{address:04x}-{timestamp}.bin"));
    std::fs::create_dir_all(&folder)
        .and_then(|_| {
            let mut file = OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&path)?;
            file.write_all(bytes)?;
            file.sync_all()
        })
        .map_err(|error| HubError::Io(format!("{}: {error}", path.display())))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn feature_query_ignores_other_clients() {
        let channel = Channel::mock();
        let mut reply = [0u8; 20];
        reply[..7].copy_from_slice(&[0x11, 0xff, 0, 0x0d, 0xa0, 0, 0]);
        channel.mock_reply(&reply);
        reply[3..7].copy_from_slice(&[SOFTWARE_ID, 0x12, 0, 2]);
        channel.mock_reply(&reply);

        let hid = Hidpp::new(channel);
        assert_eq!(hid.feature(0x2201).unwrap(), 0x12);
        assert_eq!(
            &hid.channel.mock_sent()[0][..6],
            &[0x11, 0xff, 0, SOFTWARE_ID, 0x22, 1]
        );
    }

    #[test]
    fn invalidates_handle_after_an_interrupted_command_without_replaying_it() {
        let channel = Channel::mock();
        let mut response = [0; 20];
        response[..6].copy_from_slice(&[0x11, 0xff, 0xff, 0x14, SOFTWARE_ID, 2]);
        channel.mock_reply(&response);
        let mut connection = Connection {
            path: CString::new("mock-g502x").unwrap(),
            hid: Some(Hidpp::new(channel)),
        };
        let mut attempted = 0;
        let result = connection.exchange(|hid| {
            attempted += 1;
            hid.call(0x14, 0, &[])
        });
        assert!(result.is_err());
        assert!(
            connection.hid.is_some(),
            "a HID++ error is still a valid reply"
        );
        let result = connection.exchange(|hid| {
            attempted += 1;
            hid.call(0x14, 7, &[0; 16])
        });
        assert!(result.is_err());
        assert!(
            connection.hid.is_none(),
            "a missing reply invalidates the handle"
        );
        assert_eq!(attempted, 2, "an interrupted write cannot be replayed");
    }

    #[test]
    fn parses_g502_x_profile_prefix() {
        let mut sector = [0xff; SECTOR_SIZE];
        sector[..13].copy_from_slice(&[1, 2, 0, 0x20, 3, 0xb0, 4, 0x40, 6, 0x60, 9, 0x80, 0x0c]);
        assert_eq!(
            dpi_values(&sector).collect::<Vec<_>>(),
            [800, 1200, 1600, 2400, 3200]
        );
        assert_eq!(
            decode_button([0x90, 7, 0, 0], 800),
            ButtonAction::Dpi(DpiFn::Shift(800))
        );
        assert_eq!(
            decode_button([0x80, 1, 0, 1], 800),
            ButtonAction::Mouse(MouseFn::Left)
        );
        assert_eq!(crc(b"123456789"), 0x29b1);

        let mut expected = sector;
        expected[2] = 1;
        let encoded = encode_button(&ButtonAction::Dpi(DpiFn::Shift(1200)), &mut sector).unwrap();
        assert_eq!(encoded, [0x90, 7, 0, 0]);
        assert_eq!(sector, expected);
    }
}

impl G502x {
    fn read_state(&self, hid: &Hidpp) -> HubResult<DeviceState> {
        let (address, stage) = self.selected(hid)?;
        let profile = self
            .profiles
            .iter()
            .position(|&value| value == address)
            .ok_or(HubError::Unsupported("現在のプロファイルは編集対象外です"))?;
        let sector = self.read_sector(hid, address)?;
        let stages: Vec<_> = dpi_values(&sector)
            .take_while(|&dpi| dpi > 0)
            .map(|x| DpiStage {
                x,
                y: None,
                color: Rgb::hex(0x539eff),
                enabled: true,
            })
            .collect();
        if stages.is_empty() {
            return Err(protocol("有効な DPI ステージがありません"));
        }
        let shift = stages
            .get(sector[2] as usize)
            .map_or(stages[0].x, |stage| stage.x);
        let buttons = sector[BUTTON_OFFSET..][..BUTTON_NAMES.len() * 4]
            .chunks_exact(4)
            .map(|bytes| decode_button(bytes.try_into().unwrap(), shift))
            .collect();
        let mut settings = std::collections::BTreeMap::new();
        if self.rates.contains(&sector[0]) {
            settings.insert(
                RATE_SETTING.into(),
                SettingValue::Choice(1000 / i64::from(sector[0])),
            );
        }
        Ok(DeviceState {
            profile: ProfileState {
                active: profile as u8,
                names: self
                    .profiles
                    .iter()
                    .map(|address| format!("プロファイル {address}"))
                    .collect(),
            },
            settings,
            mouse: Some(MouseState {
                active_stage: usize::from(stage).min(stages.len() - 1),
                stages,
                buttons,
                macros: vec![],
                adaptive: None,
            }),
            keyboard: None,
            lighting: Default::default(),
            peq: None,
        })
    }

    fn apply_change(&self, hid: &Hidpp, change: &Change) -> HubResult<()> {
        if hid.call(self.onboard, 2, &[])?[0] != ONBOARD {
            return Err(HubError::Unsupported("G502 X のオンボードメモリモード"));
        }
        let (address, stage) = self.selected(hid)?;
        if let Change::Profile(index) = change {
            let target = self
                .profiles
                .get(*index as usize)
                .ok_or_else(|| HubError::Invalid("プロファイル番号".into()))?;
            if *target != address {
                hid.call(self.onboard, 3, &target.to_be_bytes())?;
                if self.selected(hid)?.0 != *target {
                    return Err(protocol("オンボードプロファイルを切り替えられませんでした"));
                }
            }
            return Ok(());
        }
        if !self.profiles.contains(&address) {
            return Err(HubError::Unsupported("現在のプロファイルは編集対象外です"));
        }
        let before = self.read_sector(hid, address)?;
        let mut after = before;
        let mut active = stage;
        match change {
            Change::DpiStages {
                stages,
                active: index,
            } => {
                let caps = self.caps.mouse.as_ref().unwrap();
                if stages.is_empty()
                    || stages.len() > DPI_SLOTS
                    || *index >= stages.len()
                    || stages.iter().any(|stage| {
                        !stage.enabled
                            || stage.y.is_some()
                            || !(caps.dpi_min..=caps.dpi_max).contains(&stage.x)
                            || (stage.x - caps.dpi_min) % caps.dpi_step != 0
                    })
                {
                    return Err(HubError::Invalid("DPI ステージの値または数".into()));
                }
                after[3..13].fill(0);
                for (n, stage) in stages.iter().enumerate() {
                    let offset = 3 + n * 2;
                    after[offset..offset + 2].copy_from_slice(&(stage.x as u16).to_le_bytes());
                }
                active = *index as u8;
                after[1] = after[1].min(stages.len() as u8 - 1);
                after[2] = after[2].min(stages.len() as u8 - 1);
            }
            Change::ActiveStage(index) => {
                if *index >= dpi_values(&before).take_while(|&dpi| dpi > 0).count() {
                    return Err(HubError::Invalid("DPI ステージ番号".into()));
                }
                return self.set_stage(hid, *index as u8);
            }
            Change::Setting {
                id,
                value: SettingValue::Choice(hz),
            } if id == RATE_SETTING => {
                after[0] = self
                    .rates
                    .iter()
                    .copied()
                    .find(|&ms| 1000 / i64::from(ms) == *hz)
                    .ok_or_else(|| HubError::Invalid("ポーリングレート".into()))?;
            }
            Change::Button { slot, action } if *slot < BUTTON_NAMES.len() => {
                let offset = BUTTON_OFFSET + slot * 4;
                let shift = dpi_values(&before).nth(before[2] as usize).unwrap_or(0);
                if decode_button(before[offset..offset + 4].try_into().unwrap(), shift) == *action {
                    return Ok(());
                }
                let encoded = encode_button(action, &mut after)?;
                after[offset..offset + 4].copy_from_slice(&encoded);
                if !after[BUTTON_OFFSET..][..BUTTON_NAMES.len() * 4]
                    .chunks_exact(4)
                    .any(|binding| binding == [0x80, 1, 0, 1])
                {
                    return Err(HubError::Invalid(
                        "左クリックを最低 1 か所に割り当ててください".into(),
                    ));
                }
            }
            _ => return Err(HubError::Unsupported("G502 X の設定")),
        }
        if self.selected(hid)?.0 != address {
            return Err(HubError::Invalid(
                "編集中にプロファイルが切り替わりました".into(),
            ));
        }
        self.commit(hid, address, &before, after, active)
    }
}

impl DeviceDriver for G502x {
    fn info(&self) -> DeviceInfo {
        self.info.clone()
    }

    fn caps(&self) -> Capabilities {
        self.caps.clone()
    }

    fn read(&self) -> HubResult<DeviceState> {
        self.connection
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .read(|hid| self.read_state(hid))
    }

    fn apply(&self, change: &Change) -> HubResult<()> {
        self.connection
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .exchange(|hid| self.apply_change(hid, change))
    }
}
