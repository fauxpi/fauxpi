//! The other half of the oracle: the machine that tells the board what to read.
//!
//! The board holds no script. It beacons where it is and answers `agent.zig`'s command language,
//! so everything that knows what a V3D is lives here -- which means a new question about the GPU
//! is a few lines in this file and a rerun, not a rebuild and a walk to the board with a card.
//!
//! Three things to do with a board:
//!
//!     fauxpi-oracle-client discover            wait for beacons and say which boards answered
//!     fauxpi-oracle-client gpu [--board <ip>]  power the GPU up and read its identity
//!     fauxpi-oracle-client send <cmd>...       send commands verbatim, for anything else
//!
//! With no `--board`, the client waits for a beacon and talks to whoever sent the first one, which
//! is what you want when there is one board on the desk and nobody knows its address.
//!
//! Replies are matched by the sequence number the board echoes, and a request that is not answered
//! is sent again: this is UDP on a network with a switch in it, and a lost datagram should cost a
//! retry rather than a confusing silence.

const std = @import("std");
const agent = @import("agent.zig");

const port: u16 = 9000;
const beacon_prefix = "fauxpi-oracle ";

/// How long to wait for one reply, and how many times to ask. A board on the same segment answers
/// in well under a millisecond; this is sized for the datagram that never arrives.
const reply_timeout_ms: u64 = 500;
const attempts: u32 = 4;

/// A board that said where it is.
const Board = struct {
    address: std.Io.net.IpAddress,
    /// What it said, which names the board and its address, so that two boards on one desk are
    /// told apart by what they are rather than by which answered first.
    said: []const u8,
};

const Client = struct {
    io: std.Io,
    socket: std.Io.net.Socket,
    seq: u16 = 1,

    fn open(io: std.Io) !Client {
        // Bound to the board's own port, because that is where beacons arrive, and broadcast is
        // allowed because discovery has to reach a board whose address is not yet known.
        const any: std.Io.net.IpAddress = .{ .ip4 = .unspecified(port) };
        return .{
            .io = io,
            .socket = try any.bind(io, .{ .mode = .dgram, .allow_broadcast = true }),
        };
    }

    fn close(self: *Client) void {
        self.socket.close(self.io);
    }

    /// Waits for a board to announce itself.
    fn discover(self: *Client, buf: []u8, timeout_ms: u64) !?Board {
        const until: std.Io.Timeout = .{ .deadline = .fromNow(self.io, .{
            .raw = .fromMilliseconds(@intCast(timeout_ms)),
            .clock = .awake,
        }) };
        while (true) {
            const message = self.socket.receiveTimeout(self.io, buf, until) catch |err| switch (err) {
                error.Timeout => return null,
                else => return err,
            };
            if (std.mem.startsWith(u8, message.data, beacon_prefix)) {
                return .{ .address = message.from, .said = message.data };
            }
        }
    }

    /// Sends one batch and returns the reply, retrying a datagram that does not come back. The
    /// sequence number is what makes a retry safe to match: a late answer to the previous attempt
    /// carries the previous number and is ignored.
    fn ask(self: *Client, board: std.Io.net.IpAddress, commands: []const []const u8, request_buf: []u8, reply_buf: []u8) ![]u8 {
        const seq = self.seq;
        self.seq +%= 1;

        var w: std.Io.Writer = .fixed(request_buf);
        try w.print("{s}{x}\n", .{ agent.request_prefix, seq });
        for (commands) |c| try w.print("{s}\n", .{c});
        const request = w.buffered();

        var expected_buf: [32]u8 = undefined;
        const expected = try std.fmt.bufPrint(&expected_buf, "{s}{x}\n", .{ agent.reply_prefix, seq });

        var tries: u32 = 0;
        while (tries < attempts) : (tries += 1) {
            var to = board;
            to.setPort(port);
            try self.socket.send(self.io, &to, request);

            const until: std.Io.Timeout = .{ .deadline = .fromNow(self.io, .{
                .raw = .fromMilliseconds(reply_timeout_ms),
                .clock = .awake,
            }) };
            while (true) {
                const message = self.socket.receiveTimeout(self.io, reply_buf, until) catch |err| switch (err) {
                    error.Timeout => break,
                    else => return err,
                };
                // Our own broadcast comes back to us on this socket, and so do the board's
                // beacons; neither is the reply, and only the echoed sequence says which is.
                if (std.mem.startsWith(u8, message.data, expected)) return message.data;
            }
        }
        return error.NoReply;
    }
};

/// The addresses a VideoCore VI answers at, which is what used to be compiled into the board.
const vi = struct {
    const hub: u32 = 0xfec0_0000;
    const core0: u32 = hub + 0x4000;
    const grafx: u32 = 0xfe10_010c;
    const asb: u32 = 0xfe00_a000;
    const asb_v3d: u32 = 0xfec1_1000;
    const password: u32 = 0x5a00_0000;
};

pub fn main(init: std.process.Init) !u8 {
    const arena = init.arena.allocator();
    const io = init.io;
    const args = try init.minimal.args.toSlice(arena);

    var board_text: ?[]const u8 = null;
    var command: []const u8 = "discover";
    var send_from: usize = 0;
    for (args[1..], 1..) |a, i| {
        if (std.mem.startsWith(u8, a, "--board=")) {
            board_text = a["--board=".len..];
        } else if (send_from == 0 and (std.mem.eql(u8, a, "discover") or std.mem.eql(u8, a, "gpu") or std.mem.eql(u8, a, "send"))) {
            command = a;
            send_from = i + 1;
        }
    }

    var client = try Client.open(io);
    defer client.close();

    var buf: [2048]u8 = undefined;
    var request_buf: [2048]u8 = undefined;
    var reply_buf: [2048]u8 = undefined;

    // Which board. Given one, use it; otherwise wait for whoever speaks first, which is the usual
    // case: a board on the desk whose address its own DHCP server chose.
    var address: std.Io.net.IpAddress = undefined;
    if (board_text) |text| {
        address = try .parse(text, port);
    } else {
        std.debug.print("waiting for a board to announce itself on UDP {d}...\n", .{port});
        const found = try client.discover(&buf, 30_000) orelse {
            std.debug.print("nothing announced itself. The board beacons every second once its link is up,\n" ++
                "so silence means it has not got that far: no power, no card, or no link.\n", .{});
            return 1;
        };
        std.debug.print("found: {s}", .{found.said});
        address = found.address;
        // A board that was granted no address beacons from 0.0.0.0, which is not somewhere a
        // datagram can be sent. Commands go to everyone instead; the board answers whoever asked,
        // by our address, so the exchange works with no lease at either end.
        if (address == .ip4 and std.mem.eql(u8, &address.ip4.bytes, &[4]u8{ 0, 0, 0, 0 })) {
            std.debug.print("it has no address of its own, so commands go out as broadcast\n", .{});
            address = .{ .ip4 = try .parse("255.255.255.255", port) };
        }
    }

    if (std.mem.eql(u8, command, "discover")) {
        std.debug.print("at {f}\n", .{address});
        return 0;
    }

    if (std.mem.eql(u8, command, "send")) {
        const reply = try client.ask(address, args[send_from..], &request_buf, &reply_buf);
        std.debug.print("{s}", .{reply});
        return 0;
    }

    // `gpu`: what the board used to do by itself, now driven from here.
    const before = try client.ask(address, &.{
        "r fe00a020",
        "r fec11020",
        "r fe10010c",
    }, &request_buf, &reply_buf);
    std.debug.print("before power-up:\n{s}", .{before});

    const up = try client.ask(address, &.{
        "w fec11008 5a000000",
        "d 100",
        "w fec1100c 5a000000",
        "d 100",
        "w fe10010c 5a000001",
        "d 100",
        "w fe10010c 5a00000d",
        "d 100",
        "w fe10010c 5a0000fd",
        "d 100",
        "r fe10010c",
    }, &request_buf, &reply_buf);
    std.debug.print("power-up:\n{s}", .{up});

    const idents = try client.ask(address, &.{
        "r fec04000",
        "r fec04004",
        "r fec04008",
        "r fec00008",
        "r fec0000c",
        "r fec00010",
        "r fec00014",
    }, &request_buf, &reply_buf);
    std.debug.print("identity:\n{s}", .{idents});
    return 0;
}
