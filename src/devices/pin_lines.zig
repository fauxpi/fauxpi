//! Where a device's own pins — the ones besides its bus's — are wired, as it is handed them.

/// The GPIO each of a device's own pins is on. A device takes the whole set and keeps the ones
/// it has.
pub const Lines = struct {
    /// A display's data or command pin, which the chip drives.
    dc: u6 = 0,
    /// A display's BUSY pin, which the device drives (high while busy).
    busy: u6 = 0,
    /// A sensor's interrupt pin, which the device drives (low when it has something to say).
    int: u6 = 0,
    /// A device's data pin, where it has no bus: a LED strip's DIN, a 1-Wire device's DQ.
    data: u6 = 0,
    /// The clock the chip drives it by, where that is not a bus's either.
    clk: u6 = 0,
    /// The chip select of a device the firmware drives itself, rather than a bus's.
    cs: u6 = 0,
    /// The first and second of a pair a device drives: an encoder's two channels, a LED
    /// matrix's rows.
    a: u6 = 0,
    b: u6 = 0,
};
