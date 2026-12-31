//! The report, on a monitor, for a board that cannot be reached over the wire.
//!
//! The oracle's way home is Ethernet, and when Ethernet is the thing being debugged that is no way
//! home at all: a silent board tells you nothing about which of a dozen things went wrong, and a
//! Pi 400 has no serial console anybody can get at. HDMI is the one channel that depends on
//! nothing we wrote. The firmware has already brought the display up by the time a kernel runs, so
//! all this needs is to ask for a framebuffer and put pixels in it.
//!
//! It writes hexadecimal and nothing else. A font for prose would be forty glyphs of hand-authored
//! bitmap, and the thing worth saying is a register value; sixteen glyphs and a tag per row says
//! everything a register dump has to say, and `integration/oracle/boot.zig` lists what each tag
//! means. Each row reads `tttt vvvvvvvv`: a four-digit tag and the word that was read.
//!
//! The rows are drawn large -- each glyph a block of pixels -- because the way this gets read is
//! somebody looking at a television from the other side of a room, or photographing it.
//!
//! Every row has a fixed place on the screen and is rewritten where it stands, rather than being
//! appended as it is found. A report that scrolls cannot be read: eleven rows where fifteen were
//! expected means either that the board stopped at the eleventh or that the last four are below
//! what the monitor shows, and nothing on the screen says which. With a row to a fact the count
//! never changes, so what changes is only ever the readings.

const mailbox = @import("mailbox.zig");

/// Where the message to the firmware goes: 16-byte aligned, in RAM nothing else uses. The
//// mailbox's own buffer is just below the image; this sits below that.
const message_at: u32 = 0x8_0000 - 0x2000;

/// The size asked for. A size the display cannot do is refused and nothing is allocated, so this
/// is deliberately one that every HDMI monitor since 1995 will take.
const width: u32 = 640;
const height: u32 = 480;
const depth: u32 = 32;

/// Each glyph is eight by eight, drawn at this many pixels to the dot.
const scale: u32 = 4;
const glyph_w: u32 = 8 * scale;
const glyph_h: u32 = 8 * scale;

/// A margin, because a television that overscans crops the edges of the picture and says nothing
/// about having done it. `disable_overscan=1` is in the card's config.txt as well; this is the
/// belt to that brace, and costs a row nobody needed.
const margin: u32 = 16;

/// How many rows there is room for, which is also how many facts this can carry.
pub const slots: u32 = (height - margin) / glyph_h;

/// The colours, in the order the firmware was asked to store them.
///
/// With `set_pixel_order = 1` a 32-bit pixel is R, G, B, A in memory, so a little-endian store of
/// a `u32` puts the low byte in the red channel: these read as 0xAABBGGRR, not the 0xAARRGGBB that
/// a colour constant usually is. Green sits in the middle byte and is the same either way, which is
/// how the first board to draw a red row showed it in blue and nothing before that looked wrong.
const black: u32 = 0xff00_0000;
const tag_colour: u32 = 0xffff_8080; // a soft blue
const good_colour: u32 = 0xff00_ff00;
const bad_colour: u32 = 0xff4040_ff;

var frame_at: u32 = 0;
var pitch: u32 = 0;
var beats: u32 = 0;

fn word(i: u32) *volatile u32 {
    return @ptrFromInt(message_at + i * 4);
}

/// Asks the firmware for a framebuffer, in the one message the firmware wants it asked in: the
/// sizes, the depth and the pixel order have to be in the same message as the allocation, because
/// an allocation on its own is made against whatever size the firmware had before.
///
/// Returns whether there is now somewhere to draw.
pub fn init() bool {
    var i: u32 = 2;
    // set physical size
    word(i).* = 0x0004_8003;
    word(i + 1).* = 8;
    word(i + 2).* = 8;
    word(i + 3).* = width;
    word(i + 4).* = height;
    i += 5;
    // set virtual size, which is the one the buffer is actually shaped by
    word(i).* = 0x0004_8004;
    word(i + 1).* = 8;
    word(i + 2).* = 8;
    word(i + 3).* = width;
    word(i + 4).* = height;
    i += 5;
    // set the offset into it, in case the firmware was left looking elsewhere
    word(i).* = 0x0004_8009;
    word(i + 1).* = 8;
    word(i + 2).* = 8;
    word(i + 3).* = 0;
    word(i + 4).* = 0;
    i += 5;
    word(i).* = 0x0004_8005; // depth
    word(i + 1).* = 4;
    word(i + 2).* = 4;
    word(i + 3).* = depth;
    i += 4;
    word(i).* = 0x0004_8006; // pixel order: 1 is RGB
    word(i + 1).* = 4;
    word(i + 2).* = 4;
    word(i + 3).* = 1;
    i += 4;
    const allocate = i;
    word(i).* = 0x0004_0001; // allocate, whose request argument is the alignment
    word(i + 1).* = 8;
    word(i + 2).* = 4;
    word(i + 3).* = 16;
    word(i + 4).* = 0;
    i += 5;
    const get_pitch = i;
    word(i).* = 0x0004_0008; // pitch, which is not width times four if the firmware pads rows
    word(i + 1).* = 4;
    word(i + 2).* = 0;
    word(i + 3).* = 0;
    i += 4;
    word(i).* = 0; // end of tags
    i += 1;

    word(0).* = i * 4;
    word(1).* = 0; // a request

    if (!mailbox.postAt(message_at)) return false;

    // The address comes back as a bus address, which is the same memory seen from the VideoCore
    // side: the top bits say how it is cached there and mean nothing to a load from the ARM.
    const bus = word(allocate + 3).*;
    const size = word(allocate + 4).*;
    if (bus == 0 or size == 0) return false;
    frame_at = bus & 0x3fff_ffff;
    pitch = word(get_pitch + 3).*;
    if (pitch == 0) pitch = width * 4;

    clear();
    return true;
}

pub fn ready() bool {
    return frame_at != 0;
}

fn pixel(x: u32, y: u32, colour: u32) void {
    const at: *volatile u32 = @ptrFromInt(frame_at + y * pitch + x * 4);
    at.* = colour;
}

pub fn clear() void {
    var y: u32 = 0;
    while (y < height) : (y += 1) {
        var x: u32 = 0;
        while (x < width) : (x += 1) pixel(x, y, black);
    }
}

/// Blanks one row, so that what is written over it does not read as a mixture of the two.
fn clearRow(slot: u32) void {
    const at_y = margin + slot * glyph_h;
    var y: u32 = at_y;
    while (y < at_y + glyph_h and y < height) : (y += 1) {
        var x: u32 = margin;
        while (x < width) : (x += 1) pixel(x, y, black);
    }
}

/// The sixteen glyphs, eight by eight, a byte to a scanline with the high bit at the left. Written
/// out rather than taken from a font file: sixteen is few enough to author, and a font nobody can
/// read the licence of has no business in a repository.
const glyphs = [16][8]u8{
    .{ 0b00111100, 0b01100110, 0b01101110, 0b01110110, 0b01100110, 0b01100110, 0b00111100, 0 }, // 0
    .{ 0b00011000, 0b00111000, 0b00011000, 0b00011000, 0b00011000, 0b00011000, 0b01111110, 0 }, // 1
    .{ 0b00111100, 0b01100110, 0b00000110, 0b00001100, 0b00110000, 0b01100000, 0b01111110, 0 }, // 2
    .{ 0b00111100, 0b01100110, 0b00000110, 0b00011100, 0b00000110, 0b01100110, 0b00111100, 0 }, // 3
    .{ 0b00001100, 0b00011100, 0b00111100, 0b01101100, 0b01111110, 0b00001100, 0b00001100, 0 }, // 4
    .{ 0b01111110, 0b01100000, 0b01111100, 0b00000110, 0b00000110, 0b01100110, 0b00111100, 0 }, // 5
    .{ 0b00011100, 0b00110000, 0b01100000, 0b01111100, 0b01100110, 0b01100110, 0b00111100, 0 }, // 6
    .{ 0b01111110, 0b00000110, 0b00001100, 0b00011000, 0b00110000, 0b00110000, 0b00110000, 0 }, // 7
    .{ 0b00111100, 0b01100110, 0b01100110, 0b00111100, 0b01100110, 0b01100110, 0b00111100, 0 }, // 8
    .{ 0b00111100, 0b01100110, 0b01100110, 0b00111110, 0b00000110, 0b00001100, 0b00111000, 0 }, // 9
    .{ 0b00011000, 0b00111100, 0b01100110, 0b01100110, 0b01111110, 0b01100110, 0b01100110, 0 }, // a
    .{ 0b01111100, 0b01100110, 0b01100110, 0b01111100, 0b01100110, 0b01100110, 0b01111100, 0 }, // b
    .{ 0b00111100, 0b01100110, 0b01100000, 0b01100000, 0b01100000, 0b01100110, 0b00111100, 0 }, // c
    .{ 0b01111000, 0b01101100, 0b01100110, 0b01100110, 0b01100110, 0b01101100, 0b01111000, 0 }, // d
    .{ 0b01111110, 0b01100000, 0b01100000, 0b01111100, 0b01100000, 0b01100000, 0b01111110, 0 }, // e
    .{ 0b01111110, 0b01100000, 0b01100000, 0b01111100, 0b01100000, 0b01100000, 0b01100000, 0 }, // f
};

fn drawGlyph(nibble: u4, at_x: u32, at_y: u32, colour: u32) void {
    const rows = glyphs[nibble];
    for (rows, 0..) |bits, dy| {
        var dx: u32 = 0;
        while (dx < 8) : (dx += 1) {
            if (bits & (@as(u8, 0x80) >> @intCast(dx)) == 0) continue;
            var sy: u32 = 0;
            while (sy < scale) : (sy += 1) {
                var sx: u32 = 0;
                while (sx < scale) : (sx += 1) {
                    const x = at_x + dx * scale + sx;
                    const y = at_y + @as(u32, @intCast(dy)) * scale + sy;
                    if (x < width and y < height) pixel(x, y, colour);
                }
            }
        }
    }
}

fn drawHex(value: u32, digits: u32, at_x: u32, at_y: u32, colour: u32) void {
    var i: u32 = 0;
    while (i < digits) : (i += 1) {
        const shift: u5 = @intCast((digits - 1 - i) * 4);
        drawGlyph(@truncate(value >> shift), at_x + i * glyph_w, at_y, colour);
    }
}

/// One line of the report, in the place that line always occupies: a tag saying which reading this
/// is, and the reading. Green unless the caller says otherwise -- a value that is wrong on its
/// face is worth seeing from the door.
pub fn report(slot: u32, tag: u16, value: u32, good: bool) void {
    if (!ready() or slot >= slots) return;
    const at_y = margin + slot * glyph_h;
    clearRow(slot);
    drawHex(tag, 4, margin, at_y, tag_colour);
    drawHex(value, 8, margin + 5 * glyph_w, at_y, if (good) good_colour else bad_colour);
}

/// How far the image has got. A row of registers says what the chip is doing; this says whether
/// anybody is still asking it, which is the question a board that has stopped cannot answer.
pub fn phase(which: u32) void {
    report(0, 0x0000, which, true);
}

/// A number that goes up. A frozen heartbeat beside a phase is the difference between a board that
/// is waiting for something and a board that has stopped, and no still picture shows that
/// otherwise -- which is why eleven rows of perfectly good registers settled nothing.
pub fn beat() void {
    beats +%= 1;
    report(1, 0x00ff, beats, true);
}
