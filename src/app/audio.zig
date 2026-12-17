const std = @import("std");
const builtin = @import("builtin");
const host_posix = @import("../host/posix.zig");
const audio_mod = @import("../bcm283x/audio.zig");

/// Non-blocking host audio output player for Linux, macOS, and Windows.
/// - On Linux: spawns a background playback thread that drains 48 kHz stereo S16_LE PCM frames
///   from `AudioFifo` and streams them to PulseAudio/PipeWire (`libpulse-simple.so.0`)
///   or ALSA (`libasound.so.2`).
/// - On macOS: opens an `AudioToolbox` `AudioQueueNewOutput` stream (4x 512-frame buffers at 48 kHz)
///   that pulls stereo S16_LE frames directly from `AudioFifo`.
/// - On Windows: opens a `WinMM` (`winmm.dll` `waveOutOpen`) 48 kHz stereo S16_LE stream driven by
///   4 ring-buffered `WAVEHDR` blocks from the background worker thread.
pub const HostAudioOutput = struct {
    const PaSimple = opaque {};
    const PaSampleSpec = extern struct {
        format: c_int, // PA_SAMPLE_S16LE = 3
        rate: u32,
        channels: u8,
    };
    const PaBufferAttr = extern struct {
        maxlength: u32,
        tlength: u32,
        prebuf: u32,
        minreq: u32,
        fragsize: u32,
    };

    const SndPcm = opaque {};

    const AudioQueueOpaque = opaque {};
    const AudioStreamBasicDescription = extern struct {
        mSampleRate: f64,
        mFormatID: u32,
        mFormatFlags: u32,
        mBytesPerPacket: u32,
        mFramesPerPacket: u32,
        mBytesPerFrame: u32,
        mChannelsPerFrame: u32,
        mBitsPerChannel: u32,
        mReserved: u32,
    };
    const AudioQueueBuffer = extern struct {
        mAudioDataBytesCapacity: u32,
        mAudioData: [*]u8,
        mAudioDataByteSize: u32,
        mUserData: ?*anyopaque,
        mPacketDescriptionCapacity: u32,
        mPacketDescriptions: ?*anyopaque,
        mPacketDescriptionCount: u32,
    };
    const AudioQueueCallback = *const fn (?*anyopaque, *AudioQueueOpaque, *AudioQueueBuffer) callconv(.c) void;
    const AQ_BUFFER_FRAMES: usize = 512;
    const AQ_BUFFER_BYTES: u32 = AQ_BUFFER_FRAMES * 4;
    const AQ_NUM_BUFFERS: usize = 4;

    const HWAVEOUT = ?*anyopaque;
    const WAVEFORMATEX = extern struct {
        wFormatTag: u16 = 1, // WAVE_FORMAT_PCM
        nChannels: u16 = 2,
        nSamplesPerSec: u32 = audio_mod.AudioFifo.HOST_SAMPLE_RATE,
        nAvgBytesPerSec: u32 = audio_mod.AudioFifo.HOST_SAMPLE_RATE * 4,
        nBlockAlign: u16 = 4,
        wBitsPerSample: u16 = 16,
        cbSize: u16 = 0,
    };
    const WAVEHDR = extern struct {
        lpData: [*]u8,
        dwBufferLength: u32,
        dwBytesRecorded: u32 = 0,
        dwUser: usize = 0,
        dwFlags: u32 = 0,
        dwLoops: u32 = 0,
        lpNext: ?*WAVEHDR = null,
        reserved: usize = 0,
    };
    const WHDR_DONE: u32 = 0x00000001;

    fifo: *audio_mod.AudioFifo,
    running: std.atomic.Value(bool) = std.atomic.Value(bool).init(false),
    paused: std.atomic.Value(bool) = std.atomic.Value(bool).init(false),
    thread: ?std.Thread = null,

    // PulseAudio simple API state (Linux)
    pa_lib: ?host_posix.DynLib = null,
    pa_handle: ?*PaSimple = null,
    pa_simple_write: ?*const fn (*PaSimple, *const anyopaque, usize, *c_int) callconv(.c) c_int = null,
    pa_simple_free: ?*const fn (*PaSimple) callconv(.c) void = null,

    // ALSA API fallback state (Linux)
    alsa_lib: ?host_posix.DynLib = null,
    alsa_handle: ?*SndPcm = null,
    snd_pcm_writei: ?*const fn (*SndPcm, *const anyopaque, c_ulong) callconv(.c) c_long = null,
    snd_pcm_recover: ?*const fn (*SndPcm, c_int, c_int) callconv(.c) c_int = null,
    snd_pcm_prepare: ?*const fn (*SndPcm) callconv(.c) c_int = null,
    snd_pcm_close: ?*const fn (*SndPcm) callconv(.c) c_int = null,

    // AudioToolbox AudioQueue state (macOS)
    aq_lib: ?host_posix.DynLib = null,
    aq_handle: ?*AudioQueueOpaque = null,
    aq_enqueue: ?*const fn (*AudioQueueOpaque, *AudioQueueBuffer, u32, ?*const anyopaque) callconv(.c) i32 = null,
    aq_stop: ?*const fn (*AudioQueueOpaque, u8) callconv(.c) i32 = null,
    aq_dispose: ?*const fn (*AudioQueueOpaque, u8) callconv(.c) i32 = null,

    // WinMM waveOut state (Windows)
    winmm_lib: ?host_posix.DynLib = null,
    winmm_handle: HWAVEOUT = null,
    winmm_write: ?*const fn (HWAVEOUT, *WAVEHDR, u32) callconv(.c) u32 = null,
    winmm_unprepare: ?*const fn (HWAVEOUT, *WAVEHDR, u32) callconv(.c) u32 = null,
    winmm_reset: ?*const fn (HWAVEOUT) callconv(.c) u32 = null,
    winmm_close: ?*const fn (HWAVEOUT) callconv(.c) u32 = null,
    winmm_headers: [AQ_NUM_BUFFERS]WAVEHDR = undefined,
    winmm_buffers: [AQ_NUM_BUFFERS][AQ_BUFFER_FRAMES * 2]i16 = undefined,
    winmm_cur_idx: usize = 0,

    pub fn create(allocator: std.mem.Allocator, fifo: *audio_mod.AudioFifo) !*HostAudioOutput {
        const self = try allocator.create(HostAudioOutput);
        self.* = .{ .fifo = fifo };

        self.running.store(true, .release);
        if (builtin.os.tag == .macos) {
            _ = self.tryOpenAudioToolbox();
        } else {
            self.thread = std.Thread.spawn(.{}, workerMain, .{self}) catch null;
        }
        return self;
    }

    pub fn destroy(self: *HostAudioOutput, allocator: std.mem.Allocator) void {
        self.running.store(false, .release);
        _ = self.fifo.write_idx.fetchAdd(1, .seq_cst);
        self.fifo.wakeConsumer();
        if (self.thread) |t| {
            t.join();
            self.thread = null;
        }
        self.closeBackend();
        allocator.destroy(self);
    }

    pub fn setPaused(self: *HostAudioOutput, p: bool) void {
        const prev = self.paused.swap(p, .acq_rel);
        if (prev and !p) {
            self.fifo.wakeConsumer();
        }
    }

    fn audioQueueCallback(user_data: ?*anyopaque, aq: *AudioQueueOpaque, buf: *AudioQueueBuffer) callconv(.c) void {
        const self: *HostAudioOutput = @ptrCast(@alignCast(user_data orelse return));
        if (!self.running.load(.acquire)) return;

        const out_i16: [*]i16 = @ptrCast(@alignCast(buf.mAudioData));
        const total_samples = AQ_BUFFER_FRAMES * 2;
        var filled_frames: usize = 0;

        if (!self.paused.load(.acquire)) {
            filled_frames = self.fifo.popFrames(out_i16[0..total_samples]);
        }
        if (filled_frames < AQ_BUFFER_FRAMES) {
            @memset(out_i16[filled_frames * 2 .. total_samples], 0);
        }
        buf.mAudioDataByteSize = AQ_BUFFER_BYTES;
        if (self.aq_enqueue) |enqueue_fn| {
            _ = enqueue_fn(aq, buf, 0, null);
        }
    }

    fn tryOpenAudioToolbox(self: *HostAudioOutput) bool {
        var lib = host_posix.DynLib.open("/System/Library/Frameworks/AudioToolbox.framework/AudioToolbox") catch return false;
        const aq_new = lib.lookup(
            *const fn (
                *const AudioStreamBasicDescription,
                AudioQueueCallback,
                ?*anyopaque,
                ?*anyopaque,
                ?*anyopaque,
                u32,
                *?*AudioQueueOpaque,
            ) callconv(.c) i32,
            "AudioQueueNewOutput",
        ) orelse {
            lib.close();
            return false;
        };
        const aq_alloc_buf = lib.lookup(
            *const fn (*AudioQueueOpaque, u32, *?*AudioQueueBuffer) callconv(.c) i32,
            "AudioQueueAllocateBuffer",
        ) orelse {
            lib.close();
            return false;
        };
        const aq_enqueue = lib.lookup(
            *const fn (*AudioQueueOpaque, *AudioQueueBuffer, u32, ?*const anyopaque) callconv(.c) i32,
            "AudioQueueEnqueueBuffer",
        ) orelse {
            lib.close();
            return false;
        };
        const aq_start = lib.lookup(
            *const fn (*AudioQueueOpaque, ?*const anyopaque) callconv(.c) i32,
            "AudioQueueStart",
        ) orelse {
            lib.close();
            return false;
        };
        const aq_stop = lib.lookup(
            *const fn (*AudioQueueOpaque, u8) callconv(.c) i32,
            "AudioQueueStop",
        ) orelse {
            lib.close();
            return false;
        };
        const aq_dispose = lib.lookup(
            *const fn (*AudioQueueOpaque, u8) callconv(.c) i32,
            "AudioQueueDispose",
        ) orelse {
            lib.close();
            return false;
        };

        const desc = AudioStreamBasicDescription{
            .mSampleRate = @floatFromInt(audio_mod.AudioFifo.HOST_SAMPLE_RATE),
            .mFormatID = 0x6C70636D, // 'lpcm' (kAudioFormatLinearPCM)
            .mFormatFlags = 0x0C, // kLinearPCMFormatFlagIsSignedInteger | kLinearPCMFormatFlagIsPacked
            .mBytesPerPacket = 4,
            .mFramesPerPacket = 1,
            .mBytesPerFrame = 4,
            .mChannelsPerFrame = 2,
            .mBitsPerChannel = 16,
            .mReserved = 0,
        };

        var queue: ?*AudioQueueOpaque = null;
        if (aq_new(&desc, audioQueueCallback, self, null, null, 0, &queue) != 0 or queue == null) {
            lib.close();
            return false;
        }

        self.aq_lib = lib;
        self.aq_handle = queue;
        self.aq_enqueue = aq_enqueue;
        self.aq_stop = aq_stop;
        self.aq_dispose = aq_dispose;

        for (0..AQ_NUM_BUFFERS) |_| {
            var buf: ?*AudioQueueBuffer = null;
            if (aq_alloc_buf(queue.?, AQ_BUFFER_BYTES, &buf) == 0 and buf != null) {
                @memset(buf.?.mAudioData[0..AQ_BUFFER_BYTES], 0);
                buf.?.mAudioDataByteSize = AQ_BUFFER_BYTES;
                _ = aq_enqueue(queue.?, buf.?, 0, null);
            }
        }

        if (aq_start(queue.?, null) != 0) {
            _ = aq_dispose(queue.?, 1);
            self.aq_handle = null;
            lib.close();
            self.aq_lib = null;
            return false;
        }
        return true;
    }

    fn tryOpenWinMm(self: *HostAudioOutput) bool {
        var lib = host_posix.DynLib.open("winmm.dll") catch return false;
        const wave_open = lib.lookup(
            *const fn (*HWAVEOUT, u32, *const WAVEFORMATEX, usize, usize, u32) callconv(.c) u32,
            "waveOutOpen",
        ) orelse {
            lib.close();
            return false;
        };
        const wave_prep = lib.lookup(
            *const fn (HWAVEOUT, *WAVEHDR, u32) callconv(.c) u32,
            "waveOutPrepareHeader",
        ) orelse {
            lib.close();
            return false;
        };
        const wave_write = lib.lookup(
            *const fn (HWAVEOUT, *WAVEHDR, u32) callconv(.c) u32,
            "waveOutWrite",
        ) orelse {
            lib.close();
            return false;
        };
        const wave_unprep = lib.lookup(
            *const fn (HWAVEOUT, *WAVEHDR, u32) callconv(.c) u32,
            "waveOutUnprepareHeader",
        ) orelse {
            lib.close();
            return false;
        };
        const wave_reset = lib.lookup(
            *const fn (HWAVEOUT) callconv(.c) u32,
            "waveOutReset",
        ) orelse {
            lib.close();
            return false;
        };
        const wave_close = lib.lookup(
            *const fn (HWAVEOUT) callconv(.c) u32,
            "waveOutClose",
        ) orelse {
            lib.close();
            return false;
        };

        const fmt: WAVEFORMATEX = .{};
        var hwo: HWAVEOUT = null;
        // WAVE_MAPPER = 0xFFFFFFFF
        if (wave_open(&hwo, 0xFFFF_FFFF, &fmt, 0, 0, 0) != 0 or hwo == null) {
            lib.close();
            return false;
        }

        self.winmm_lib = lib;
        self.winmm_handle = hwo;
        self.winmm_write = wave_write;
        self.winmm_unprepare = wave_unprep;
        self.winmm_reset = wave_reset;
        self.winmm_close = wave_close;
        self.winmm_cur_idx = 0;

        for (0..AQ_NUM_BUFFERS) |i| {
            @memset(&self.winmm_buffers[i], 0);
            self.winmm_headers[i] = .{
                .lpData = @ptrCast(&self.winmm_buffers[i]),
                .dwBufferLength = AQ_BUFFER_BYTES,
                .dwFlags = 0,
            };
            _ = wave_prep(hwo, &self.winmm_headers[i], @sizeOf(WAVEHDR));
            self.winmm_headers[i].dwFlags |= WHDR_DONE;
        }
        return true;
    }

    fn tryOpenPulse(self: *HostAudioOutput) bool {
        var lib = host_posix.DynLib.open("libpulse-simple.so.0") catch return false;
        const pa_simple_new = lib.lookup(
            *const fn (
                ?[*:0]const u8,
                [*:0]const u8,
                c_int,
                ?[*:0]const u8,
                [*:0]const u8,
                *const PaSampleSpec,
                ?*const anyopaque,
                ?*const PaBufferAttr,
                *c_int,
            ) callconv(.c) ?*PaSimple,
            "pa_simple_new",
        ) orelse {
            lib.close();
            return false;
        };
        const pa_write = lib.lookup(
            *const fn (*PaSimple, *const anyopaque, usize, *c_int) callconv(.c) c_int,
            "pa_simple_write",
        ) orelse {
            lib.close();
            return false;
        };
        const pa_free = lib.lookup(
            *const fn (*PaSimple) callconv(.c) void,
            "pa_simple_free",
        ) orelse {
            lib.close();
            return false;
        };

        const spec = PaSampleSpec{
            .format = 3, // PA_SAMPLE_S16LE
            .rate = audio_mod.AudioFifo.HOST_SAMPLE_RATE,
            .channels = 2,
        };
        const attr = PaBufferAttr{
            .maxlength = 9600 * 4,
            .tlength = 2400 * 4, // ~50 ms target playback buffer
            .prebuf = 0xffffffff,
            .minreq = 0xffffffff,
            .fragsize = 0xffffffff,
        };
        var err: c_int = 0;
        const handle = pa_simple_new(
            null,
            "fauxpi",
            1, // PA_STREAM_PLAYBACK
            null,
            "Raspberry Pi Audio",
            &spec,
            null,
            &attr,
            &err,
        ) orelse {
            lib.close();
            return false;
        };

        self.pa_lib = lib;
        self.pa_handle = handle;
        self.pa_simple_write = pa_write;
        self.pa_simple_free = pa_free;
        return true;
    }

    fn tryOpenAlsa(self: *HostAudioOutput) bool {
        var lib = host_posix.DynLib.open("libasound.so.2") catch return false;
        const snd_pcm_open = lib.lookup(
            *const fn (*?*SndPcm, [*:0]const u8, c_int, c_int) callconv(.c) c_int,
            "snd_pcm_open",
        ) orelse {
            lib.close();
            return false;
        };
        const snd_pcm_set_params = lib.lookup(
            *const fn (*SndPcm, c_int, c_int, c_uint, c_uint, c_int, c_uint) callconv(.c) c_int,
            "snd_pcm_set_params",
        ) orelse {
            lib.close();
            return false;
        };
        const pcm_writei = lib.lookup(
            *const fn (*SndPcm, *const anyopaque, c_ulong) callconv(.c) c_long,
            "snd_pcm_writei",
        ) orelse {
            lib.close();
            return false;
        };
        const pcm_recover = lib.lookup(
            *const fn (*SndPcm, c_int, c_int) callconv(.c) c_int,
            "snd_pcm_recover",
        );
        const pcm_prepare = lib.lookup(
            *const fn (*SndPcm) callconv(.c) c_int,
            "snd_pcm_prepare",
        );
        const pcm_close = lib.lookup(
            *const fn (*SndPcm) callconv(.c) c_int,
            "snd_pcm_close",
        ) orelse {
            lib.close();
            return false;
        };

        var handle: ?*SndPcm = null;
        if (snd_pcm_open(&handle, "default", 0, 0) < 0 or handle == null) {
            lib.close();
            return false;
        }
        // SND_PCM_FORMAT_S16_LE = 2, SND_PCM_ACCESS_RW_INTERLEAVED = 3, 2 channels, 48000 Hz, soft_resample=1, latency=50000us
        if (snd_pcm_set_params(handle.?, 2, 3, 2, audio_mod.AudioFifo.HOST_SAMPLE_RATE, 1, 50_000) < 0) {
            _ = pcm_close(handle.?);
            lib.close();
            return false;
        }

        self.alsa_lib = lib;
        self.alsa_handle = handle;
        self.snd_pcm_writei = pcm_writei;
        self.snd_pcm_recover = pcm_recover;
        self.snd_pcm_prepare = pcm_prepare;
        self.snd_pcm_close = pcm_close;
        return true;
    }

    fn closeBackend(self: *HostAudioOutput) void {
        if (self.winmm_handle) |hwo| {
            if (self.winmm_reset) |reset_fn| _ = reset_fn(hwo);
            if (self.winmm_unprepare) |unprep_fn| {
                for (0..AQ_NUM_BUFFERS) |i| {
                    _ = unprep_fn(hwo, &self.winmm_headers[i], @sizeOf(WAVEHDR));
                }
            }
            if (self.winmm_close) |close_fn| _ = close_fn(hwo);
            self.winmm_handle = null;
        }
        if (self.winmm_lib) |*lib| {
            lib.close();
            self.winmm_lib = null;
        }
        if (self.aq_handle) |q| {
            if (self.aq_stop) |stop_fn| _ = stop_fn(q, 1);
            if (self.aq_dispose) |disp_fn| _ = disp_fn(q, 1);
            self.aq_handle = null;
        }
        if (self.aq_lib) |*lib| {
            lib.close();
            self.aq_lib = null;
        }
        if (self.pa_handle) |h| {
            if (self.pa_simple_free) |free_fn| free_fn(h);
            self.pa_handle = null;
        }
        if (self.pa_lib) |*lib| {
            lib.close();
            self.pa_lib = null;
        }
        if (self.alsa_handle) |h| {
            if (self.snd_pcm_close) |close_fn| _ = close_fn(h);
            self.alsa_handle = null;
        }
        if (self.alsa_lib) |*lib| {
            lib.close();
            self.alsa_lib = null;
        }
    }

    fn workerMain(self: *HostAudioOutput) void {
        var backend_initialized = false;
        var buf: [512 * 2]i16 = undefined;

        while (self.running.load(.acquire)) {
            if (self.paused.load(.acquire)) {
                self.fifo.waitForFrames(&self.running, &self.paused);
                continue;
            }

            const frames = self.fifo.popFrames(&buf);
            if (frames == 0) {
                self.fifo.waitForFrames(&self.running, &self.paused);
                continue;
            }

            if (!backend_initialized) {
                backend_initialized = true;
                if (builtin.os.tag == .windows) {
                    _ = self.tryOpenWinMm();
                } else if (!self.tryOpenPulse()) {
                    _ = self.tryOpenAlsa();
                }
            }

            if (builtin.os.tag == .windows) {
                if (self.winmm_handle) |hwo| {
                    if (self.winmm_write) |write_fn| {
                        const idx = self.winmm_cur_idx;
                        self.winmm_cur_idx = (idx + 1) % AQ_NUM_BUFFERS;
                        const hdr = &self.winmm_headers[idx];
                        if ((hdr.dwFlags & WHDR_DONE) != 0) {
                            const sample_count = frames * 2;
                            @memcpy(self.winmm_buffers[idx][0..sample_count], buf[0..sample_count]);
                            hdr.dwBufferLength = @intCast(frames * 4);
                            hdr.dwFlags &= ~WHDR_DONE;
                            _ = write_fn(hwo, hdr, @sizeOf(WAVEHDR));
                        }
                    }
                }
            } else if (self.pa_handle) |pa| {
                if (self.pa_simple_write) |write_fn| {
                    var err: c_int = 0;
                    _ = write_fn(pa, @ptrCast(&buf), frames * 4, &err);
                }
            } else if (self.alsa_handle) |pcm| {
                if (self.snd_pcm_writei) |writei_fn| {
                    const rc = writei_fn(pcm, @ptrCast(&buf), @intCast(frames));
                    if (rc < 0) {
                        if (self.snd_pcm_recover) |rec_fn| {
                            _ = rec_fn(pcm, @intCast(rc), 1);
                        } else if (self.snd_pcm_prepare) |prep_fn| {
                            _ = prep_fn(pcm);
                        }
                    }
                }
            }
        }
    }
};
