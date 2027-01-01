//! The mission as a table: every command stored on the vehicle, with its parameters named
//! as MAVLink defines them, and when each was started.

use crate::map::plan_views;
use crate::state::AppState;
use egui::{Align, RichText};
use egui_extras::{Column, TableBuilder};
use logcore::{fmt_num, Log, Mission, MissionItem, PlanKind};
use tlog::Dialect;

#[derive(Default)]
pub struct MissionState {
    /// The version shown, or `None` to follow the cursor (per list, as the map keeps them;
    /// only the mission's is used), for the log in `pinned_for` only.
    pin: [Option<usize>; 3],
    pinned_for: Option<crate::state::LogId>,
    /// The version and item the table last scrolled to: it follows the item being flown.
    followed: Option<(usize, u32)>,
    selected: Option<Selected>,
    /// The selection is new: the map moves to it if it is out of view.
    pub(crate) reveal: bool,
}

/// The command selected in the table, which the map marks.
struct Selected {
    version: usize,
    item: MissionItem,
    /// Its params 5 to 7 are a position.
    placed: bool,
}

impl MissionState {
    /// The selected command of log `id`, if it has a location.
    pub(crate) fn selected_place(&self, id: crate::state::LogId) -> Option<MissionItem> {
        let s = self.selected.as_ref().filter(|s| self.pinned_for == Some(id) && s.placed && s.item.has_position())?;
        Some(s.item.clone())
    }

    /// Keep the selection when another version comes up that has the same command, and
    /// drop it otherwise.
    fn carry_selection(&mut self, version: usize, mission: &Mission) {
        if let Some(s) = self.selected.take_if(|s| s.version != version) {
            if mission.items.contains(&s.item) {
                self.selected = Some(Selected { version, ..s });
            }
        }
    }
}

/// A command's seven parameters. Params 5 to 7 are the item's position; for a command that
/// has other numbers there, 5 and 6 are given back as they were sent.
fn params(log: &Log, m: &MissionItem, placed: bool) -> [f64; 7] {
    // MISSION_ITEM_INT, which ArduPilot's CMD is logged from, carries them as integers that
    // are read as degrees × 1e7. The older MISSION_ITEM has plain numbers.
    let plain = log.messages.contains_key("MISSION_ITEM") && !log.messages.contains_key("MISSION_ITEM_INT");
    let raw = |v: f64| if placed || plain { v } else { (v * 1e7).round() };
    let [p1, p2, p3, p4] = m.params;
    [p1, p2, p3, p4, raw(m.lat), raw(m.lon), m.alt]
}

/// Whether `m`'s params 5 to 7 are a latitude, longitude and altitude.
fn is_placed(d: &Dialect, m: &MissionItem) -> bool {
    // DO_SET_ROI's are, but the definitions don't label them.
    const DO_SET_ROI: u32 = 201;
    match d.command_params(m.cmd) {
        Some(p) => p[4].label.starts_with("Latitude") || m.cmd == DO_SET_ROI,
        None => m.has_position(),
    }
}

/// The command's name without `MAV_CMD_`: `NAV_WAYPOINT`.
fn command_name(d: &Dialect, cmd: u32) -> String {
    d.enum_table("MAV_CMD")
        .and_then(|t| t.entry(cmd as f64))
        .map_or_else(|| logcore::vehicle::mav_cmd_name(cmd), |e| e.name.clone())
}

/// Param `i` (from 0) as `Hold 5 s`, or `P3 5` when the definitions don't name it.
fn param_text(d: &Dialect, cmd: u32, i: usize, v: f64) -> String {
    let p = d.command_params(cmd).map(|p| &p[i]).filter(|p| !p.label.is_empty());
    let Some(p) = p else { return format!("P{} {}", i + 1, fmt_num(v)) };
    let units = p.units.as_ref().map(|u| format!(" {u}")).unwrap_or_default();
    let name = p.enum_name.as_ref().and_then(|e| d.enum_table(e)).and_then(|t| t.label(v));
    let name = name.map(|n| format!(" ({n})")).unwrap_or_default();
    format!("{} {}{units}{name}", p.label, fmt_num(v))
}

/// The parameters to list in a row, other than a position. A zero is left out where it
/// means "not set": for a navigation command, and for a parameter without a name.
fn params_text(d: &Dialect, log: &Log, m: &MissionItem) -> String {
    let placed = is_placed(d, m);
    let labeled = |i: usize| d.command_params(m.cmd).is_some_and(|p| !p[i].label.is_empty());
    params(log, m, placed)
        .into_iter()
        .enumerate()
        .take(if placed { 4 } else { 7 })
        .filter(|&(i, v)| !v.is_nan() && (v != 0.0 || (labeled(i) && !m.is_nav())))
        .map(|(i, v)| param_text(d, m.cmd, i, v))
        .collect::<Vec<_>>()
        .join(" · ")
}

/// `100 m above home`.
fn altitude_text(m: &MissionItem) -> String {
    // MAV_FRAME: the _INT frames are the same heights.
    let above = match m.frame {
        0 | 5 => " AMSL".into(),
        3 | 6 => " above home".into(),
        10 | 11 => " above terrain".into(),
        f => format!(" (frame {f})"),
    };
    format!("{} m{above}", fmt_num((m.alt * 100.0).round() / 100.0))
}

/// When item `seq` was started while version `k` was in effect (the log's own time).
fn starts(log: &Log, k: usize, seq: u32) -> Vec<f64> {
    let versions = log.plans.get(PlanKind::Mission);
    let end = versions.get(k + 1).map_or(f64::INFINITY, |m| m.time);
    log.mission_seq.iter().filter(|&&(t, s)| s == seq && t >= versions[k].time && t < end).map(|s| s.0).collect()
}

/// Everything the log and the definitions say about an item, for its tooltip.
fn details(ui: &mut egui::Ui, d: &Dialect, log: &Log, m: &MissionItem) {
    ui.set_max_width(460.0);
    ui.strong(format!("{} (MAV_CMD {})", command_name(d, m.cmd), m.cmd));
    let about = d.enum_table("MAV_CMD").and_then(|t| t.entry(m.cmd as f64)).map_or("", |e| &e.description);
    if !about.is_empty() {
        ui.label(about);
    }
    for (i, v) in params(log, m, is_placed(d, m)).into_iter().enumerate() {
        let about = d.command_params(m.cmd).map(|p| &p[i]);
        let used = about.is_some_and(|p| !p.label.is_empty());
        if !used && (v == 0.0 || v.is_nan()) {
            continue;
        }
        ui.label(param_text(d, m.cmd, i, v));
        if let Some(p) = about.filter(|p| !p.description.is_empty()) {
            ui.label(RichText::new(&p.description).weak().small());
        }
    }
}

pub fn ui(ui: &mut egui::Ui, st: &mut AppState) {
    let Some(l) = st.current_log() else {
        crate::util::empty_pane(ui, crate::util::NO_LOG);
        return;
    };
    let (id, log, offset) = (l.id, l.log.clone(), l.offset());
    if log.plans.get(PlanKind::Mission).is_empty() {
        crate::util::empty_pane(ui, "This log has no mission");
        return;
    }
    let mut ms = std::mem::take(&mut st.mission);
    if ms.pinned_for != Some(id) {
        ms = MissionState { pinned_for: Some(id), ..Default::default() };
    }
    let cursor = st.shared.cursor_t.map(|t| st.to_log_time(t));
    let views = plan_views(&log, &mut ms.pin, cursor);
    let view = &views[PlanKind::Mission as usize];
    let k = view.shown.unwrap_or(0);
    let mission: &Mission = &log.plans.get(PlanKind::Mission)[k];

    ms.carry_selection(k, mission);

    ui.horizontal_wrapped(|ui| {
        if view.n > 1 {
            crate::plot::toolbar_menu(ui, true, "Version", |ui| {
                view.version_choices(ui, &log, &mut ms.pin[PlanKind::Mission as usize]);
            })
            .on_hover_text("Which version of the mission to list");
        }
        if ui.button("Export…").on_hover_text("Save mission, fence or rally versions as files").clicked() {
            st.export_plans = Some(crate::state::PlanExport::new(id, &log, &[(PlanKind::Mission, k)]));
        }
        let n = mission.items.len();
        let clear = ui.add_enabled(ms.selected.is_some(), egui::Button::new("Clear selection"));
        if clear.on_hover_text("Select no command, and take its mark off the map").clicked() {
            ms.selected = None;
        }
        ui.label(format!("{n} item{}", if n == 1 { "" } else { "s" }));
        if let Some((text, warn)) = view.status(&log) {
            let color = if warn { ui.visuals().warn_fg_color } else { ui.visuals().weak_text_color() };
            ui.colored_label(color, text);
        }
    });

    let flown = view.seq.filter(|_| view.is_active());
    let clock = st.clock();
    let d = st.dialect.clone();
    let mut jump = None;
    let mut select = None;
    egui::ScrollArea::horizontal().id_salt("mission-table").show(ui, |ui| {
        ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
        // Text that can be selected would take the row's clicks.
        ui.style_mut().interaction.selectable_labels = false;
        let mut table = TableBuilder::new(ui);
        let at = flown.map(|s| (k, s));
        if at != ms.followed {
            ms.followed = at;
            if let Some(i) = flown.and_then(|s| mission.items.iter().position(|m| m.seq == s)) {
                table = table.scroll_to_row(i, Some(Align::Center));
            }
        }
        table
            .striped(true)
            .sense(egui::Sense::click())
            .column(Column::exact(44.0))
            .column(Column::initial(190.0).resizable(true).clip(true))
            .column(Column::initial(140.0).resizable(true).clip(true))
            .column(Column::initial(175.0).resizable(true).clip(true))
            .column(Column::initial(if clock.is_wall() { 135.0 } else { 120.0 }).resizable(true).clip(true))
            .column(Column::remainder().at_least(220.0).clip(true))
            .header(18.0, |mut h| {
                for name in ["#", "Command", "Altitude", "Position", "Started", "Parameters"] {
                    h.col(|ui| {
                        ui.strong(name);
                    });
                }
            })
            .body(|body| {
                body.rows(18.0, mission.items.len(), |mut row| {
                    let m = &mission.items[row.index()];
                    let placed = is_placed(&d, m);
                    row.set_selected(ms.selected.as_ref().is_some_and(|s| s.item.seq == m.seq));
                    // The command being flown: an arrow and strong text, apart from the selection.
                    let flying = flown == Some(m.seq);
                    row.col(|ui| {
                        if flying {
                            ui.strong(format!("▶ {}", m.seq));
                        } else {
                            ui.label(m.seq.to_string());
                        }
                    });
                    row.col(|ui| {
                        // ArduPilot keeps home as item 0.
                        let home = if m.seq == 0 { " (home)" } else { "" };
                        let name = RichText::new(format!("{}{home}", command_name(&d, m.cmd)));
                        ui.label(if flying { name.strong() } else { name });
                    });
                    row.col(|ui| {
                        if placed && (m.alt != 0.0 || m.has_position()) {
                            ui.label(altitude_text(m));
                        }
                    });
                    row.col(|ui| {
                        if placed && m.has_position() {
                            ui.label(format!("{:.7}, {:.7}", m.lat, m.lon));
                        }
                    });
                    let times = starts(&log, k, m.seq);
                    row.col(|ui| {
                        if let Some(&t) = times.first() {
                            let more = if times.len() > 1 { format!(" ({}×)", times.len()) } else { String::new() };
                            ui.label(format!("{}{more}", clock.fmt(t + offset)));
                        }
                    });
                    row.col(|ui| {
                        ui.label(params_text(&d, &log, m));
                    });
                    let r = row.response();
                    if r.clicked() {
                        select = Some(Selected { version: k, item: m.clone(), placed });
                        // Its next start after the cursor, then the first again.
                        let next = times.iter().find(|&&t| cursor.is_some_and(|c| t > c + 1e-6));
                        jump = next.or(times.first()).copied();
                    }
                    r.on_hover_ui(|ui| details(ui, &d, &log, m));
                });
            });
    });
    if select.is_some() {
        ms.selected = select;
        ms.reveal = true;
    }
    if let Some(t) = jump {
        st.shared.center_on(st.to_timeline(t));
    }
    st.mission = ms;
}

#[cfg(test)]
mod tests {
    use super::*;
    use logcore::LogFormat;

    fn item(seq: u32, cmd: u32, params: [f64; 4], lat: f64, lon: f64, alt: f64) -> MissionItem {
        MissionItem { seq, cmd, params, lat, lon, alt, frame: 3 }
    }

    fn text(m: &MissionItem) -> String {
        params_text(Dialect::bundled(), &Log::new(LogFormat::DataFlashBin), m)
    }

    #[test]
    fn parameters_are_named_with_units_and_values() {
        assert_eq!(text(&item(1, 16, [5.0, 0.0, 0.0, 0.0], -35.0, 149.0, 20.0)), "Hold 5 s");
        assert_eq!(text(&item(1, 16, [f64::NAN; 4], -35.0, 149.0, 20.0)), "", "NaN: not set");
        assert_eq!(
            text(&item(2, 178, [1.0, 7.5, 0.0, 0.0], 0.0, 0.0, 0.0)),
            "Speed Type 1 (GROUNDSPEED) · Speed 7.5 m/s · Throttle 0 %"
        );
        assert_eq!(text(&item(3, 181, [2.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0)), "Instance 2 · Setting 0", "0 is off");
        // Without a label, by number.
        assert_eq!(text(&item(4, 205, [-90.0, 0.0, 0.0, 0.0], 0.0, 0.0, 2.0)), "P1 -90 · Mode 2 (MAVLINK_TARGETING)");
        assert_eq!(text(&item(5, 60000, [0.0, 3.0, 0.0, 0.0], 0.0, 0.0, 0.0)), "P2 3", "an unknown command");
    }

    /// Params 5 and 6 of a command without a position, which CMD logs as Lat and Lng.
    #[test]
    fn numbers_logged_as_a_position_read_as_sent() {
        let m = item(1, 42702, [1.0, 10.0, 0.5, 0.0], 3e-7, -4e-7, 0.0);
        assert!(!is_placed(Dialect::bundled(), &m));
        assert_eq!(text(&m), "command 1 · timeout 10 s · arg1 0.5 · arg2 0 · arg3 3 · arg4 -4");
        let mut log = Log::new(LogFormat::Tlog);
        let table = logcore::MsgTable {
            name: "MISSION_ITEM".into(),
            base: "MISSION_ITEM".into(),
            instance: None,
            fields: vec![],
            columns: vec![],
            time: vec![],
        };
        log.messages.insert("MISSION_ITEM".into(), table);
        let m = MissionItem { lat: 3.0, lon: -4.0, ..m };
        assert!(params_text(Dialect::bundled(), &log, &m).ends_with("arg3 3 · arg4 -4"));
        assert!(is_placed(Dialect::bundled(), &item(1, 201, [0.0; 4], -35.0, 149.0, 0.0)), "DO_SET_ROI");
    }

    #[test]
    fn starts_belong_to_the_version_in_effect() {
        let mut log = Log::new(LogFormat::DataFlashBin);
        let v = |time| Mission { time, items: vec![item(1, 16, [0.0; 4], -35.0, 149.0, 20.0)] };
        log.plans.set(PlanKind::Mission, vec![v(10.0), v(50.0)]);
        log.mission_seq = vec![(12.0, 1), (20.0, 2), (30.0, 1), (50.0, 1)];
        assert_eq!(starts(&log, 0, 1), [12.0, 30.0]);
        assert_eq!(starts(&log, 1, 1), [50.0]);
        assert!(starts(&log, 1, 2).is_empty());
    }

    #[test]
    fn a_selection_goes_to_the_next_version_only_with_its_command() {
        let (wp, moved) = (item(1, 16, [0.0; 4], -35.0, 149.0, 20.0), item(1, 16, [0.0; 4], -36.0, 149.0, 20.0));
        let of = |m: &MissionItem| Mission { time: 0.0, items: vec![m.clone()] };
        let id = crate::ui_test::Pane::new(Log::new(LogFormat::DataFlashBin), false, |_, _| ()).st.logs[0].id;
        let mut ms = MissionState { pinned_for: Some(id), ..Default::default() };
        ms.selected = Some(Selected { version: 0, item: wp.clone(), placed: true });
        ms.carry_selection(1, &of(&wp));
        assert_eq!(ms.selected_place(id), Some(wp.clone()));
        ms.carry_selection(2, &of(&moved));
        assert_eq!(ms.selected_place(id), None);
        // Numbers that aren't a position have no place on the map.
        ms.selected = Some(Selected { version: 2, item: wp, placed: false });
        assert_eq!(ms.selected_place(id), None);
    }

    /// The SITL copter log: every stored command is listed, the version follows the cursor.
    #[test]
    fn lists_every_command_of_a_log() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/logs/copter.bin");
        let log = dataflash::parse_file(&path).unwrap();
        let n = log.plans.get(PlanKind::Mission)[0].items.len();
        let mut p = crate::ui_test::Pane::new(log, false, ui);
        let shown = p.show(vec![]);
        for seq in 0..n {
            assert!(shown.contains(&seq.to_string()), "item {seq}: {shown:?}");
        }
        assert!(shown.iter().any(|t| t == "NAV_TAKEOFF"), "{shown:?}");
        p.st.shared.cursor_t = Some(75.0);
        let has = |shown: &[String], s: &str| shown.iter().any(|t| t.contains(s));
        assert!(has(&p.show(vec![]), "Mission 1 of 2 · active at cursor · flying item 3"));
        p.st.shared.cursor_t = Some(100.0);
        assert!(has(&p.show(vec![]), "Mission 2 of 2 · active at cursor · flying item 6"));
    }
}
