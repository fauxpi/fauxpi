//! The file chooser on macOS: AppKit's open panel, shown on its own (not as a
//! sheet) so the window keeps being drawn while it is open. What is chosen is
//! taken by `poll`, as the portal's answer is on Linux (`portal.zig`).

const std = @import("std");
const kete = @import("kete");
const objc = kete.gfx.objc;
const portal = @import("portal.zig");

const Id = objc.Id;
const msg = objc.msg;

/// `NSModalResponseOK`: a file was chosen (anything else is cancelled).
const response_ok: isize = 1;

/// The open panel's answer, set by its completion block (on the main thread,
/// while kete handles events) and taken by `poll`. There is one panel at a time.
var answer: enum { waiting, chosen, cancelled } = .waiting;
var chosen_path: [std.fs.max_path_bytes]u8 = undefined;
var chosen_len: usize = 0;
var panel: Id = null;
var completion_block: objc.Block = undefined;

pub const MacFilePicker = struct {
    /// What the file is picked for, while the panel is open.
    purpose: ?portal.Purpose = null,

    /// Whether the panel is open, its answer still to come.
    pub fn waiting(self: *const MacFilePicker) bool {
        return self.purpose != null;
    }

    /// Opens the panel, to pick a file for `purpose`; or tells `win` why it couldn't
    /// (`win.fileChooserFailed(title, text, details)`).
    pub fn open(self: *MacFilePicker, win: anytype, environ: std.process.Environ, purpose: portal.Purpose) void {
        _ = environ;
        if (self.purpose != null) {
            // Already open: bring it to the front.
            msg(void, panel, "makeKeyAndOrderFront:", .{@as(Id, null)});
            return;
        }
        objc.load() catch |err| return failed(win, @errorName(err));
        const block = objc.globalBlock(&completion_block, &completed) orelse return failed(win, "There is no Objective-C blocks runtime");

        const pool = objc.push();
        defer objc.pop(pool);
        const p = objc.retain(msg(Id, objc.class("NSOpenPanel"), "openPanel", .{})) orelse return failed(win, "NSOpenPanel gave no panel");
        msg(void, p, "setCanChooseFiles:", .{objc.yes});
        msg(void, p, "setCanChooseDirectories:", .{objc.no});
        msg(void, p, "setAllowsMultipleSelection:", .{objc.no});
        msg(void, p, "setTitle:", .{objc.nsString(purpose.title())});
        msg(void, p, "setMessage:", .{objc.nsString(purpose.title())});
        // The extensions of the files it is for (`.img.xz` is an `.xz`). This is the
        // older API, but the newer one (`allowedContentTypes`) needs a type for each.
        const exts = extensions(purpose);
        var strs: [8]Id = undefined;
        for (exts, 0..) |e, i| strs[i] = objc.nsString(e);
        const types = msg(Id, objc.class("NSArray"), "arrayWithObjects:count:", .{ &strs, exts.len });
        msg(void, p, "setAllowedFileTypes:", .{types});

        panel = p;
        answer = .waiting;
        self.purpose = purpose;
        // FauxPi may not be the active app (when started from a terminal).
        const app = msg(Id, objc.class("NSApplication"), "sharedApplication", .{});
        msg(void, app, "activateIgnoringOtherApps:", .{objc.yes});
        msg(void, p, "beginWithCompletionHandler:", .{block});
    }

    /// Gives `win` the file chosen, once the panel has closed.
    pub fn poll(self: *MacFilePicker, win: anytype) void {
        const purpose = self.purpose orelse return;
        if (answer == .waiting) return;
        const chosen = answer == .chosen;
        self.close();
        if (!chosen) return;
        const path = chosen_path[0..chosen_len];
        switch (purpose) {
            .sd_image => win.setChosenSdPath(path),
            .firmware => win.setChosenFirmwarePath(path),
        }
    }

    pub fn close(self: *MacFilePicker) void {
        if (self.purpose == null) return;
        self.purpose = null;
        // Closing an open panel ends it as cancelled, which is then ignored.
        if (answer == .waiting) msg(void, panel, "cancel:", .{@as(Id, null)});
        objc.release(panel);
        panel = null;
        answer = .waiting;
    }
};

/// The panel's completion block: `void (^)(NSModalResponse)`.
fn completed(_: *const objc.Block, response: isize) callconv(.c) void {
    if (panel == null) return;
    answer = .cancelled;
    if (response != response_ok) return;
    const url = msg(Id, msg(Id, panel, "URLs", .{}), "firstObject", .{}) orelse return;
    const path = objc.utf8(msg(Id, url, "path", .{}));
    if (path.len == 0 or path.len > chosen_path.len) return;
    @memcpy(chosen_path[0..path.len], path);
    chosen_len = path.len;
    answer = .chosen;
}

fn extensions(purpose: portal.Purpose) []const []const u8 {
    return switch (purpose) {
        .sd_image => &.{ "img", "xz", "iso", "bin", "raw" },
        .firmware => &.{"uf2"},
    };
}

fn failed(win: anytype, details: []const u8) void {
    win.fileChooserFailed(
        "Couldn't open the file chooser",
        "FauxPi couldn't show the file chooser.",
        details,
    );
}
