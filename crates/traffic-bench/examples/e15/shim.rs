//! E15's mock host (`e15_host.rs`): what differs between the step's versions it is run on.
//! This is the shim of the version with CONTRACT 23.27 and 23.28 built (E15 and later); the
//! drives of older versions put their own copy beside the example.

use traffic_contract::embedded::Handback;
use traffic_core::{Core, EmbStats};

pub const VERSION: &str = "E15 (23.27, 23.28)";

/// 23.28: the right bit of the hand-back.
pub fn right_bit(h: &Handback) -> Option<bool> {
    Some(h.released)
}

/// S11's count of holders before their line by the frames they held their grant (1, 2-4,
/// 5-16, 17+), all and standing.
pub fn line_frames(s: &EmbStats) -> Option<([u64; 4], [u64; 4])> {
    Some((s.holder_line_frames, s.holder_line_standing_frames))
}

/// E15's own counts, by name.
pub fn e15_counts(c: &Core) -> String {
    let s = c.emb_stats();
    format!(
        "import over the line {}, box to exit lane {}, plain node {}, moving into the box {}; relocate kept across a lane's end {}, of them put back before the line {}",
        s.import_over_line,
        s.import_box_to_exit,
        s.import_plain_node,
        s.import_moving_into_box,
        s.relocated_across_end,
        s.relocated_unentered
    )
}

/// 23.27 (d): how much short of the margin the law stops a vehicle for its line.
pub fn set_line_slack(p: &mut traffic_core::StepParams, m: f32) {
    p.emb_line_slack_m = m;
}
