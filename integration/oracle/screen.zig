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

/// The size, which is whatever the firmware has already put on the monitor.
///
/// The image used to ask for 640x480 and got a monitor that was awake and blank. Asking for a size
/// is asking for a mode, and a mode change made after the firmware has already brought the display
/// up can leave a buffer allocated that nothing is scanning out -- which looks from the sofa
/// exactly like a board that never started. The firmware has a working mode by the time a kernel
/// runs, so the right move is to take it rather than name one, and a request that sets no size is
/// served against the size already in force.
var width: u32 = 0;
var height: u32 = 0;
const depth: u32 = 32;

/// The size to fall back on, asked for explicitly, if adopting the firmware's own does not work.
const fallback_width: u32 = 640;
const fallback_height: u32 = 480;

/// The picture this asks for before it will settle for what is already up.
///
/// A board was adopting 640 by 480, which at a readable dot is seventeen rows, and seventeen rows
/// was all there was room for: a new fact could only go on the screen by pushing an old one off,
/// and one was. Asking for more pixels is the way out of that, but only with `max_scale` below,
/// because without it the dot grows with the picture and the row count does not move.
const preferred_width: u32 = 1280;
const preferred_height: u32 = 720;

/// Each glyph is eight by eight, drawn at this many pixels to the dot, which the picture decides.
///
/// What matters is not how many pixels a glyph is but how much of the screen it covers: this gets
/// read by somebody looking at a television from the other side of a room. A fixed dot is a
/// different size on every display, and the difference is the whole screen. The first card to be
/// readable asked for 640 by 480 and the firmware scaled that small picture up to fill the glass,
/// so a glyph four pixels to the dot was an inch tall; the first card to take the firmware's own
/// mode drew exactly the same glyphs into three times as many pixels, where an inch of television
/// became a smudge a few millimetres across, and the board that drew them looked from the sofa
/// like a board that had drawn nothing. So the dot is sized from the picture: enough rows to carry
/// the report, as large as that allows.
var scale: u32 = min_scale;
var glyph_w: u32 = 8 * min_scale;
var glyph_h: u32 = 8 * min_scale;

/// The smallest dot worth drawing, and so the smallest picture worth accepting. Below two pixels
/// to the dot a glyph is eight pixels of hairline and the gap inside a `0` closes up.
const min_scale: u32 = 2;

/// The largest dot worth drawing, which is what turns a bigger picture into more rows instead of
/// bigger digits. Without a cap the dot is whatever fills the picture, so 1280 by 720 draws the
/// same sixteen rows at five pixels to the dot that 640 by 480 draws at three, and asking for more
/// pixels buys nothing. Four keeps a digit about the size it was on a 480-tall board -- a
/// thirtieth of the picture either way -- which is the size it has been read at in photographs.
const max_scale: u32 = 4;

/// How many of those rows belong to the blocks rather than to digits.
const pip_rows: u32 = 2;

/// How many rows of digits the picture is divided into, and how many glyphs wide a row is: a tag,
/// a space and eight digits, with one to spare so the last digit is not against the margin.
const rows_wanted: u32 = 16;
const cols_wanted: u32 = 14;

/// A margin, because a television that overscans crops the edges of the picture and says nothing
/// about having done it. Nothing in the card's config.txt touches the display mode, so this and
/// the white band across the top of the picture are what show cropping. A share of the picture
/// rather than a fixed count, because what overscan takes is a share of it: the firmware's own
/// default, when it crops at all, is a fortieth of the width at each edge.
var margin: u32 = 16;

/// How many rows there is room for, which is also how many facts this can carry. Known only once
/// the firmware has said how tall its picture is.
var slots: u32 = 0;

/// The colours, in the order the firmware was asked to store them.
///
/// With `set_pixel_order = 1` a 32-bit pixel is R, G, B, A in memory, so a little-endian store of
/// a `u32` puts the low byte in the red channel: these read as 0xAABBGGRR, not the 0xAARRGGBB that
/// a colour constant usually is. Green sits in the middle byte and is the same either way, which is
/// how the first board to draw a red row showed it in blue and nothing before that looked wrong.
/// The background, which is deliberately not black.
///
/// A black background is indistinguishable from a monitor with no signal, and that is the one
/// distinction the screen exists to make: a board that got a framebuffer and drew nothing looks
/// exactly like a board that never started. Any colour at all on the monitor means the firmware
/// granted a framebuffer and this image wrote to it, whatever else has gone wrong.
const background: u32 = 0xff30_0000; // a dark blue
const tag_colour: u32 = 0xffff_8080; // a soft blue
const good_colour: u32 = 0xff00_ff00;
const bad_colour: u32 = 0xff4040_ff;

var frame_at: u32 = 0;
var pitch: u32 = 0;
var beats: u32 = 0;

fn word(i: u32) *volatile u32 {
    return @ptrFromInt(message_at + i * 4);
}

/// Asks the firmware for a framebuffer and works out what it gave us.
///
/// Tried three times. The first asks for a picture big enough to carry every row this has to say,
/// since what the firmware brings up on its own is a good deal smaller than what a monitor can
/// show. The second names no size at all: a request that sets no size is served against the size
/// already in force, so whatever the firmware has brought up is taken as it stands and no mode is
/// changed -- which is where a board lands if it cannot do the first. The third names the smallest
/// size worth having, for a firmware that has brought nothing up to adopt.
///
/// Asking first and adopting second is the other way round from how this started. Adopting is the
/// safer of the two, because it changes no mode and so cannot ask a monitor for something it
/// cannot show, and when the screen is the only way the board can say anything that matters. It is
/// second now because a size the firmware chose by itself turned out to be the thing deciding how
/// much the board was allowed to report, and 1280 by 720 is a mode no monitor with an HDMI socket
/// refuses. If one does, the attempt fails on the size it reads back and the old behaviour is
/// still underneath it.
///
/// Returns whether there is now somewhere to draw.
pub fn init() bool {
    if (request(preferred_width, preferred_height)) return true;
    if (request(0, 0)) return true;
    return request(fallback_width, fallback_height);
}

/// One attempt. A size of zero means do not ask for a size, which leaves the display alone.
///
/// Depth and pixel order are set either way. Neither changes the timing the monitor is locked to --
/// they say how a pixel is stored, not how many there are or how fast they go out -- and this can
/// only draw into 32-bit pixels, so a firmware left in 16 has to be moved.
fn request(want_w: u32, want_h: u32) bool {
    var i: u32 = 2;
    if (want_w != 0 and want_h != 0) {
        word(i).* = 0x0004_8003; // physical size
        word(i + 1).* = 8;
        word(i + 2).* = 8;
        word(i + 3).* = want_w;
        word(i + 4).* = want_h;
        i += 5;
        word(i).* = 0x0004_8004; // virtual size, which is the one the buffer is shaped by
        word(i + 1).* = 8;
        word(i + 2).* = 8;
        word(i + 3).* = want_w;
        word(i + 4).* = want_h;
        i += 5;
    }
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
    // What we actually got, which is the question the whole first attempt turns on. Asked in the
    // same message as the allocation: a size read afterwards is a size that may have moved.
    const get_size = i;
    word(i).* = 0x0004_0003; // physical size
    word(i + 1).* = 8;
    word(i + 2).* = 0;
    word(i + 3).* = 0;
    word(i + 4).* = 0;
    i += 5;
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

    width = word(get_size + 3).*;
    height = word(get_size + 4).*;
    if (width == 0 or height == 0) return false;
    // A picture too small to carry a row of eight hex digits is no use, and a size far larger than
    // any display is the firmware answering with something other than a size. Measured against the
    // smallest dot, since how large a dot this picture gets is not known until it is accepted.
    if (width < cols_wanted * 8 * min_scale or height < rows_wanted * 8 * min_scale) return false;
    if (width > 4096 or height > 2160) return false;

    frame_at = bus & 0x3fff_ffff;
    pitch = word(get_pitch + 3).*;
    if (pitch == 0) pitch = width * 4;
    // Every pixel is a 32-bit store at a multiple of the pitch, and with the MMU off a store that
    // is not four-byte aligned is a fault rather than a slow store.
    if (pitch % 4 != 0) return false;
    // The buffer has to actually hold the picture it describes. A pitch and a height that do not
    // fit in what was allocated would have this writing past the end of it, over whatever the
    // firmware keeps there.
    if (pitch * height > size) return false;

    layOut();
    // Two rows at the bottom are the blocks', so that the two cannot be drawn over each other.
    slots = (height - margin) / glyph_h;
    slots = if (slots > pip_rows) slots - pip_rows else 0;

    clear();
    return true;
}

/// Works out how large to draw in the picture the firmware gave us.
///
/// The margin comes first because it is what the rows have to fit inside, and then the dot is
/// whichever of the two dimensions runs out first: a row has to fit across the picture and the
/// report has to fit down it.
fn layOut() void {
    margin = width / 40;
    if (margin < 8) margin = 8;
    if (margin > 64) margin = 64;
    const across = (width - 2 * margin) / (cols_wanted * 8);
    const down = (height - 2 * margin) / (rows_wanted * 8);
    scale = if (across < down) across else down;
    if (scale > max_scale) scale = max_scale;
    if (scale < min_scale) scale = min_scale;
    glyph_w = 8 * scale;
    glyph_h = 8 * scale;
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
        while (x < width) : (x += 1) pixel(x, y, background);
    }
    // A white band along the top, so that a picture which is present but scrolled, cropped or
    // offset says so. Colour alone cannot show that the top of the framebuffer is where the top
    // of the picture is.
    var band_y: u32 = 0;
    while (band_y < scale) : (band_y += 1) {
        var x: u32 = 0;
        while (x < width) : (x += 1) pixel(x, band_y, 0xffff_ffff);
    }
}

/// Blanks one row, so that what is written over it does not read as a mixture of the two.
fn clearRow(slot: u32) void {
    const at_y = margin + slot * glyph_h;
    var y: u32 = at_y;
    while (y < at_y + glyph_h and y < height) : (y += 1) {
        var x: u32 = margin;
        while (x < width) : (x += 1) pixel(x, y, background);
    }
}

/// The sixteen glyphs, eight by eight, a byte to a scanline with the high bit at the left. Written
/// out rather than taken from a font file: sixteen is few enough to author, and a font nobody can
/// read the licence of has no business in a repository.
/// A row of this is eight bytes, which a compiler will happily fetch in one instruction, and with
/// the MMU off an eight-byte load from an address that is not a multiple of eight is a fault and
/// not a slow load. Asking for the table to be aligned does not work -- LLVM emits it as a
/// mergeable constant and drops the request, and it has landed six bytes off a multiple of eight
/// in every build since the first. What keeps it safe is `strict_align`, which `boot.zig` refuses
/// to build without: the compiler then splits every access it cannot prove aligned into bytes.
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

/// A count drawn as blocks instead of digits, in a row along the bottom of the picture.
///
/// Everything else here goes through the font, and a font has two ways to say nothing: a glyph
/// that draws wrong, and a glyph too small to make out. Neither can be told apart from a board
/// that stopped before it drew anything. A block is the same fill that painted the background, so
/// any screen with a background on it can draw these, and they are sized from the picture like
/// everything else. Rows count up from the bottom edge.
pub fn pips(row: u32, n: u32, colour: u32) void {
    if (!ready() or row >= pip_rows) return;
    const step = glyph_h;
    const side = step - step / 4;
    // On the same grid as the rows of digits, in the places kept back from them: anchoring these
    // to the bottom edge instead would have them land on the last row on some pictures and not
    // others, which is the kind of thing that is only ever found on the hardware.
    if (height < margin + (slots + row + 1) * step) return;
    const at_y = margin + (slots + row) * step;
    // Blanked first, so that a count which has gone down does not read as the count before it.
    var y: u32 = at_y;
    while (y < at_y + step and y < height) : (y += 1) {
        var x: u32 = margin;
        while (x < width) : (x += 1) pixel(x, y, background);
    }
    var i: u32 = 0;
    while (i < n) : (i += 1) {
        const at_x = margin + i * step;
        if (at_x + side > width) return;
        y = at_y;
        while (y < at_y + side) : (y += 1) {
            var x: u32 = at_x;
            while (x < at_x + side) : (x += 1) pixel(x, y, colour);
        }
    }
}

/// How far the image has got. A row of registers says what the chip is doing; this says whether
/// anybody is still asking it, which is the question a board that has stopped cannot answer.
///
/// Drawn twice, as digits and as blocks. The blocks are what answers when the digits cannot be
/// read, which is the case the phase matters most in.
pub fn phase(which: u32) void {
    pips(0, which, 0xffff_ffff);
    report(0, 0x0000, which, true);
}

/// What the firmware's picture turned out to be: its size, and the bytes between one scanline and
/// the next.
///
/// This is the oracle reporting on itself. The size here is the firmware's own, adopted rather
/// than asked for, so until the board says what it adopted nobody knows what it drew into -- and
/// a report that cannot be read is exactly what a picture of an unexpected size produces.
///
/// A pitch that is not four times the width says the firmware padded the rows, which is the other
/// thing that quietly ruins a drawing.
pub fn describe() void {
    report(13, 0x000d, (width << 16) | height, true);
    report(14, 0x000e, pitch, pitch >= width * 4);
}

/// A number that goes up. A frozen heartbeat beside a phase is the difference between a board that
/// is waiting for something and a board that has stopped, and no still picture shows that
/// otherwise -- which is why eleven rows of perfectly good registers settled nothing.
pub fn beat() void {
    beats +%= 1;
    // One block or two, changing every beat. A still picture cannot say whether a board is waiting
    // or has stopped, and a number that only a reader of the font can see does not say it either;
    // something that visibly moves does. White, like the phase below it, so that nothing counts as
    // a row of the report.
    pips(1, 1 + (beats & 1), 0xffff_ffff);
    report(1, 0x00ff, beats, true);
}
