//! What can be attached to a microcontroller's buses: devices (as sensors), each on one of its
//! buses (I2C, SPI or UART). A device is on whichever pins the firmware has
//! its bus on, as it runs. What each is, what can be set on it (its inputs) and what it shows (its
//! outputs). The window and the command line attach them the same way.
const std = @import("std");
const Bmp280 = @import("bmp280.zig").Bmp280;
const Mpu = @import("mpu.zig").Mpu;
const Ina = @import("ina.zig").Ina;
const Accel = @import("accel.zig").Accel;
const clock = @import("clock.zig");
const Mcp9808 = @import("mcp9808.zig").Mcp9808;
const Pcf8523 = @import("pcf8523.zig").Pcf8523;
const Gps = @import("gps.zig").Gps;
const ht16k33 = @import("ht16k33.zig");
const Mpl3115a2 = @import("mpl3115a2.zig").Mpl3115a2;
const ssd13xx = @import("ssd13xx.zig");
const lcd1602 = @import("lcd1602.zig");
const max7219 = @import("max7219.zig");
const ssd1680 = @import("ssd1680.zig");
const bt_peer = @import("bt_peer.zig");
const Joystick = @import("joystick.zig").Joystick;
const Microphone = @import("microphone.zig").Microphone;
const Encoder = @import("encoder.zig").Encoder;
const led_strip = @import("led_strip.zig");
const IrReceiver = @import("ir_receiver.zig").IrReceiver;
const Ds18b20 = @import("ds18b20.zig").Ds18b20;
const Dht = @import("dht.zig").Dht;
const seven_segment = @import("seven_segment.zig");
const SevenSegment = seven_segment.SevenSegment;
const led_mod = @import("led.zig");
const Led = led_mod.Led;
const servo_mod = @import("servo.zig");
const Servo = servo_mod.Servo;
const button_mod = @import("button.zig");
const Button = button_mod.Button;
const pot_mod = @import("potentiometer.zig");
const Potentiometer = pot_mod.Potentiometer;
const buzzer_mod = @import("buzzer.zig");
const Buzzer = buzzer_mod.Buzzer;
const range_mod = @import("range_finder.zig");
const RangeFinder = range_mod.RangeFinder;
const stepper_mod = @import("stepper.zig");
const Stepper = stepper_mod.Stepper;
const st7789 = @import("st7789.zig");
const hub75 = @import("hub75.zig");
const dvi = @import("dvi.zig");
const serial_flash = @import("serial_flash.zig");
const analog_pin = @import("analog_pin.zig");
const pin_watch = @import("pin_watch.zig");
const i2c_pins = @import("i2c_pins.zig");
const spi_pins = @import("spi_pins.zig");

pub const Bus = enum {
    i2c,
    spi,
    uart,
    /// No bus: the device is wired to GPIOs of its own, which the firmware drives (or reads, or
    /// the chip's converter measures) however it likes.
    gpio,
    /// Not a bus of the chip's at all: the board's Bluetooth radio, which devices are in
    /// range of rather than wired to.
    bluetooth,

    /// Whether it is a bus on the chip's pins. A device that is not on one has no wiring to
    /// set: no pins, no chip select and no address.
    pub fn onPins(b: Bus) bool {
        return b != .bluetooth;
    }
};

/// The chip whose buses devices are on: a Pico's (an RP2040 or RP2350), or a Raspberry Pi's
/// (a BCM283x, on its 40-pin header). Each has two of each bus, wired to its pins its own way.
pub const Chip = enum {
    rp2,
    bcm283x,

    /// Its GPIO `pin`'s name: "GP4" on a Pico, "GPIO4" on a Raspberry Pi.
    pub fn pinName(c: Chip, pin: u6, buf: []u8) []const u8 {
        return std.fmt.bufPrint(buf, "{s}{d}", .{ if (c == .rp2) "GP" else "GPIO", pin }) catch "";
    }

    /// The GPIO that selects an SPI device on `bus` when it isn't given one: on a Raspberry Pi,
    /// the bus's CE0 (GPIO8 or GPIO18). (A Pico's has none: its chip select is wherever the
    /// firmware has it.)
    pub fn defaultCs(c: Chip, bus: BusId) ?u6 {
        return switch (c) {
            .rp2 => null,
            .bcm283x => if (bus == .spi0) 8 else if (bus == .spi1) 18 else null,
        };
    }

    /// The GPIO a device's `line` is wired to when it isn't given one: as Waveshare's e-paper
    /// boards for each have it.
    pub fn defaultLine(c: Chip, line: Line) u6 {
        return switch (c) {
            .rp2 => switch (line) {
                .dc => 8,
                .busy => 13,
                .int => 16,
                .data => 2,
                .clk => 3,
                .cs => 9,
                .a => 26,
                .b => 27,
            },
            .bcm283x => switch (line) {
                .dc => 25,
                .busy => 24,
                .int => 17,
                .data => 18,
                .clk => 21,
                .cs => 8,
                .a => 5,
                .b => 6,
            },
        };
    }

    /// What `bus`'s line on `pin` is (its SDA, SCK, TX...).
    pub fn lineLabel(c: Chip, bus: BusId, pin: u6) []const u8 {
        if (c == .rp2) return bus.lineLabel(pin);
        return switch (bus.bus()) {
            .bluetooth, .gpio => "",
            .i2c => if (pin % 2 == 0) "SDA" else "SCL",
            .spi => switch (pin) {
                9, 19 => "RX",
                10, 20 => "TX",
                11, 21 => "SCK",
                else => "CS",
            },
            .uart => if (pin == 14) "TX" else "RX",
        };
    }
};

/// One of the RP2040's and RP2350's buses: their two UARTs, I2Cs and SPIs. (A Raspberry Pi's
/// BCM283x has the same: its PL011 UART0 and mini UART1, its BSC0 and BSC1, and its SPI0 and
/// auxiliary SPI1.)
pub const BusId = enum {
    uart0,
    uart1,
    i2c0,
    i2c1,
    spi0,
    spi1,
    /// The chip's GPIOs themselves, for a device on no bus.
    gpio,
    /// The board's Bluetooth radio, and the same radio's low energy side. A device is on one
    /// or the other: the two are found and paired differently.
    bluetooth,
    bluetooth_le,

    pub const all = std.enums.values(BusId);

    pub fn bus(b: BusId) Bus {
        return switch (b) {
            .uart0, .uart1 => .uart,
            .i2c0, .i2c1 => .i2c,
            .spi0, .spi1 => .spi,
            .gpio => .gpio,
            .bluetooth, .bluetooth_le => .bluetooth,
        };
    }

    pub fn instance(b: BusId) u1 {
        return switch (b) {
            .uart0, .i2c0, .spi0, .gpio, .bluetooth => 0,
            .uart1, .i2c1, .spi1, .bluetooth_le => 1,
        };
    }

    pub fn label(b: BusId) []const u8 {
        return switch (b) {
            .uart0 => "UART0",
            .uart1 => "UART1",
            .i2c0 => "I2C0",
            .i2c1 => "I2C1",
            .spi0 => "SPI0",
            .spi1 => "SPI1",
            .gpio => "GPIO",
            .bluetooth => "Bluetooth",
            .bluetooth_le => "Bluetooth LE",
        };
    }

    pub fn fromName(text: []const u8) ?BusId {
        for (all) |b| if (std.ascii.eqlIgnoreCase(text, @tagName(b))) return b;
        return null;
    }

    /// What its line on `pin` is (its SDA, SCK, TX...), as the chip names them.
    pub fn lineLabel(b: BusId, pin: u6) []const u8 {
        return switch (b.bus()) {
            // It is on no pin, so no pin of it has a name; a device on the GPIOs has its own
            // names for them (its lines), not a bus's.
            .bluetooth, .gpio => "",
            .i2c => if (pin % 2 == 0) "SDA" else "SCL",
            .spi => switch (pin % 4) {
                0 => "RX",
                1 => "CS",
                2 => "SCK",
                else => "TX",
            },
            // (And on the RP2350, a UART's TX and RX by its CTS and RTS)
            .uart => if (pin % 2 == 0) "TX" else "RX",
        };
    }
};

/// A pin of a device's own, besides its bus's, wired to a GPIO.
pub const Line = enum {
    /// A display's data or command pin, which the chip drives.
    dc,
    /// A display's BUSY pin, which it drives (high while busy).
    busy,
    /// A sensor's interrupt pin, which it drives (low when it has something to say).
    int,
    /// A device's data pin, where it has no bus of its own: a LED strip's DIN, a 1-Wire
    /// device's DQ, a microphone's output.
    data,
    /// The clock the chip drives it by, where that is not a bus's.
    clk,
    /// Its chip select, where the firmware drives that itself rather than a bus.
    cs,
    /// The first and second of a pair: an encoder's two channels, a joystick's two axes.
    a,
    b,

    pub fn label(l: Line) []const u8 {
        return switch (l) {
            .dc => "DC",
            .busy => "BUSY",
            .int => "INT",
            .data => "Data",
            .clk => "CLK",
            .cs => "CS",
            .a => "A",
            .b => "B",
        };
    }
};

pub const Lines = @import("pin_lines.zig").Lines;

/// A kind of device there is to attach to a bus.
/// What sort of thing a device is: how a list of them is grouped, so that one is easier to find
/// among the many there are.
pub const Group = enum {
    sensor,
    display,
    light,
    control,
    other,
    wireless,

    pub const all = [_]Group{ .sensor, .display, .light, .control, .other, .wireless };

    pub fn label(g: Group) []const u8 {
        return switch (g) {
            .sensor => "Sensors",
            .display => "Displays",
            .light => "Lights and Motors",
            .control => "Controls",
            .other => "Memory and Clocks",
            .wireless => "Bluetooth",
        };
    }
};

pub const Kind = enum {
    bmp280,
    bme280,
    mpu6050,
    mpu9250,
    ina219,
    ina228,
    ina237,
    ina260,
    lis3dh,
    mma8451,
    mcp9808,
    pcf8523,
    pa1010d,
    neo6m,
    ht16k33,
    mpl3115a2,
    joystick,
    microphone,
    encoder,
    ws2812,
    apa102,
    ir_receiver,
    ds18b20,
    dht,
    seven_segment,
    led,
    rgb_led,
    servo,
    button,
    potentiometer,
    light_sensor,
    buzzer,
    range_finder,
    stepper,
    st7789,
    hub75,
    dvi,
    serial_flash,
    ssd1306,
    ssd1309,
    lcd1602,
    lcd_backpack,
    max7219,
    ssd1680,
    bt_mouse,
    bt_keyboard,
    ble_mouse,
    ble_keyboard,

    /// Which of them are in range of the radio rather than wired to a bus.
    pub fn wireless(k: Kind) bool {
        return k.buses()[0] == .bluetooth;
    }

    /// The radio a wireless device is on: a classic device and an LE one are not on the
    /// same one, even though the board has them in the one chip.
    pub fn btBus(k: Kind) ?BusId {
        const bt = k.btKind() orelse return null;
        return switch (bt.transport()) {
            .bredr => .bluetooth,
            .le => .bluetooth_le,
        };
    }

    /// Which Bluetooth device it is, if it is one.
    pub fn btKind(k: Kind) ?bt_peer.Kind {
        return switch (k) {
            .bt_mouse => .bt_mouse,
            .bt_keyboard => .bt_keyboard,
            .ble_mouse => .ble_mouse,
            .ble_keyboard => .ble_keyboard,
            else => null,
        };
    }

    pub fn name(k: Kind) []const u8 {
        return switch (k) {
            .bmp280 => "BMP280",
            .bme280 => "BME280",
            .mpu6050 => "MPU6050",
            .mpu9250 => "MPU9250",
            .ina219 => "INA219",
            .ina228 => "INA228",
            .ina237 => "INA237",
            .ina260 => "INA260",
            .lis3dh => "LIS3DH",
            .mma8451 => "MMA8451",
            .mcp9808 => "MCP9808",
            .pcf8523 => "PCF8523",
            .pa1010d => "PA1010D",
            .neo6m => "NEO-6M",
            .ht16k33 => "HT16K33",
            .mpl3115a2 => "MPL3115A2",
            .joystick => "Joystick",
            .microphone => "Microphone",
            .encoder => "Encoder",
            .ws2812 => "WS2812",
            .apa102 => "APA102",
            .ir_receiver => "IR receiver",
            .ds18b20 => "DS18B20",
            .dht => "DHT22",
            .seven_segment => "Seven-Segment",
            .led => "LED",
            .rgb_led => "RGB LED",
            .servo => "Servo",
            .button => "Button",
            .potentiometer => "Potentiometer",
            .light_sensor => "Light Sensor",
            .buzzer => "Buzzer",
            .range_finder => "HC-SR04",
            .stepper => "Stepper Motor",
            .st7789 => "ST7789",
            .hub75 => "HUB75",
            .dvi => "DVI Monitor",
            .serial_flash => "Serial Flash",
            .ssd1306 => "SSD1306",
            .ssd1309 => "SSD1309",
            .lcd1602 => "LCD1602",
            .lcd_backpack => "LCD Backpack",
            .max7219 => "MAX7219",
            .ssd1680 => "SSD1680",
            .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => k.btKind().?.name(),
        };
    }

    pub fn about(k: Kind) []const u8 {
        return switch (k) {
            .bmp280 => "Temperature and pressure sensor",
            .bme280 => "Temperature, pressure and humidity sensor",
            .mpu6050 => "Six-axis motion sensor",
            .mpu9250 => "Nine-axis motion sensor",
            .ina219, .ina237 => "Current and power monitor",
            .ina228 => "Current and power monitor, 20-bit",
            .ina260 => "Current and power monitor, with its own shunt",
            .lis3dh, .mma8451 => "Three-axis accelerometer",
            .mcp9808 => "Temperature sensor",
            .pcf8523 => "Real-time clock",
            .pa1010d => "GNSS receiver",
            .neo6m => "GPS receiver on a serial line",
            .ht16k33 => "Four-digit alphanumeric display",
            .mpl3115a2 => "Altimeter and barometer",
            .joystick => "Two-axis analogue thumbstick",
            .microphone => "Electret microphone and amplifier",
            .encoder => "Rotary quadrature encoder",
            .ws2812 => "Strip of 150 addressable LEDs",
            .apa102 => "Strip of 150 clocked addressable LEDs",
            .ir_receiver => "Infrared remote detector, and its LED",
            .ds18b20 => "Thermometer on a 1-Wire bus",
            .dht => "Temperature and humidity sensor",
            .seven_segment => "LED digit and a push button",
            .led => "A light on one pin",
            .rgb_led => "A light with a pin a colour",
            .servo => "An arm the pulse width turns",
            .button => "A button that holds a pin down",
            .potentiometer => "A knob on an analogue pin",
            .light_sensor => "A photoresistor on an analogue pin",
            .buzzer => "A piezo that sounds at the pin's rate",
            .range_finder => "An ultrasonic range finder",
            .stepper => "A geared motor on four coils",
            .st7789 => "240 \u{d7} 240 colour LCD",
            .hub75 => "128 \u{d7} 64 LED matrix panel",
            .dvi => "640 \u{d7} 480 monitor on a DVI link",
            .serial_flash => "512 Kbit flash memory",
            .ssd1306, .ssd1309 => "128 × 64 OLED display",
            .lcd1602 => "16 × 2 character LCD",
            .lcd_backpack => "16 × 2 LCD on a serial line",
            .max7219 => "32 × 8 LED matrix",
            .ssd1680 => "2.13-inch e-paper display",
            .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => k.btKind().?.about(),
        };
    }

    /// The buses it can be on.
    pub fn buses(k: Kind) []const Bus {
        return switch (k) {
            .bmp280, .bme280, .mpu9250 => &.{ .i2c, .spi, .gpio },
            .mpu6050, .ina219, .ina228, .ina237, .ina260, .lis3dh, .mma8451, .mcp9808, .pcf8523, .pa1010d, .ht16k33, .mpl3115a2 => &.{ .i2c, .gpio },
            .ssd1306, .lcd1602 => &.{ .i2c, .gpio },
            .neo6m, .lcd_backpack => &.{.uart},
            .ssd1309, .max7219, .ssd1680 => &.{.spi},
            .joystick, .microphone, .encoder, .ws2812, .apa102, .ir_receiver, .ds18b20, .dht, .seven_segment, .led, .rgb_led, .servo, .button, .potentiometer, .light_sensor, .buzzer, .range_finder, .stepper, .st7789, .hub75, .serial_flash, .dvi => &.{.gpio},
            .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => &.{.bluetooth},
        };
    }

    /// The size of the picture it shows, if it is a display (as `PinDevice.render` draws it).
    pub fn picture(k: Kind) ?[2]u16 {
        return switch (k) {
            .bmp280, .bme280, .mpu6050, .mpu9250, .ina219, .ina228, .ina237, .ina260, .lis3dh, .mma8451, .mcp9808, .pcf8523, .pa1010d, .neo6m, .mpl3115a2, .joystick, .microphone, .encoder, .ir_receiver, .ds18b20, .dht, .serial_flash, .button, .potentiometer, .light_sensor, .buzzer, .range_finder, .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => null,
            .ssd1306, .ssd1309 => .{ ssd13xx.width, ssd13xx.height },
            .ht16k33 => .{ ht16k33.width, ht16k33.height },
            .ws2812, .apa102 => .{ led_strip.width, led_strip.height },
            .st7789 => .{ st7789.width, st7789.height },
            .hub75 => .{ hub75.width, hub75.height },
            .seven_segment => .{ seven_segment.width, seven_segment.height },
            .led, .rgb_led => .{ led_mod.width, led_mod.height },
            .servo => .{ servo_mod.width, servo_mod.height },
            .stepper => .{ stepper_mod.width, stepper_mod.height },
            .dvi => .{ dvi.width, dvi.height },
            .lcd1602, .lcd_backpack => .{ lcd1602.width, lcd1602.height },
            .max7219 => .{ max7219.width, max7219.height },
            .ssd1680 => .{ ssd1680.width, ssd1680.height },
        };
    }

    /// What sort of thing it is, to list the devices by.
    pub fn group(k: Kind) Group {
        return switch (k) {
            .bmp280, .bme280, .mpu6050, .mpu9250, .ina219, .ina228, .ina237, .ina260, .lis3dh, .mma8451, .mcp9808, .mpl3115a2, .dht, .ds18b20, .pa1010d, .neo6m, .microphone, .light_sensor, .range_finder => .sensor,
            .ssd1306, .ssd1309, .ssd1680, .st7789, .lcd1602, .lcd_backpack, .max7219, .ht16k33, .hub75, .seven_segment, .dvi => .display,
            .led, .rgb_led, .ws2812, .apa102, .servo, .buzzer, .stepper => .light,
            .joystick, .encoder, .ir_receiver, .button, .potentiometer => .control,
            .pcf8523, .serial_flash => .other,
            .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => .wireless,
        };
    }

    pub fn canBeOn(k: Kind, b: Bus) bool {
        return std.mem.indexOfScalar(Bus, k.buses(), b) != null;
    }

    /// Whether it is on I2C, which the firmware may bit-bang on any two pins rather than leave
    /// to one of the chip's controllers.
    pub fn bitBangable(k: Kind) bool {
        return k.canBeOn(.i2c);
    }

    /// Whether what it is told by a pin is paced by a PWM channel, which a BCM283x drives as
    /// exactly as an RP2 does: an LED is as bright as its pin is high for, and a servo is sent
    /// where to go by how long it is held there, both of which hardware PWM is what drives on a
    /// Raspberry Pi. Everything else on the GPIOs alone is told by a pin the software itself
    /// moves, which only PIO follows closely enough.
    pub fn pwmDriven(k: Kind) bool {
        return switch (k) {
            .led, .rgb_led, .servo => true,
            else => false,
        };
    }

    /// Whether `chip` has what it needs: a device on the GPIOs *alone* wants an RP2040's or
    /// RP2350's analogue inputs, or its PIO driving pins to the nanosecond, which a BCM283x has
    /// neither of — unless a PWM channel is what paces it (`pwmDriven`), which both chips have.
    /// One with a bus of its own goes on either chip, the GPIOs being only one of the places it
    /// can be (`chipBuses` says which of them this chip has).
    pub fn onChip(k: Kind, chip: Chip) bool {
        if (chip == .rp2 or k.pwmDriven()) return true;
        for (k.buses()) |b| if (b != .gpio) return true;
        return false;
    }

    /// The buses it can be on, of those `chip` can put a device on: the GPIOs are a Pico's
    /// alone.
    pub fn chipBuses(k: Kind, chip: Chip, buf: *[4]Bus) []Bus {
        var n: usize = 0;
        for (k.buses()) |b| {
            if (chip != .rp2 and b == .gpio and !k.pwmDriven()) continue;
            buf[n] = b;
            n += 1;
        }
        return buf[0..n];
    }

    /// The I2C addresses it can be set to (by a pin of its own), the first its usual one.
    pub fn i2cAddresses(k: Kind) []const u7 {
        return switch (k) {
            .bmp280, .bme280 => &.{ 0x76, 0x77 },
            // (0x69 with its AD0 pin high)
            .mpu6050, .mpu9250 => &.{ 0x68, 0x69 },
            // (one of 16 its two address pins pick, of which these are the first few)
            .ina219, .ina228, .ina237, .ina260 => &.{ 0x40, 0x41, 0x44, 0x45 },
            .lis3dh => &.{ 0x18, 0x19 },
            .mma8451 => &.{ 0x1d, 0x1c },
            // (one of eight its three address pins pick, of which these are the first few)
            .mcp9808 => &.{ 0x18, 0x19, 0x1a, 0x1b },
            .pcf8523 => &.{0x68},
            .pa1010d => &.{0x10},
            .neo6m, .lcd_backpack => &.{},
            // (one of eight its three address pins pick, of which these are the first few)
            .ht16k33 => &.{ 0x70, 0x71, 0x72, 0x73 },
            .mpl3115a2 => &.{0x60},
            .ssd1306 => &.{ 0x3c, 0x3d },
            // (A PCF8574's, or a PCF8574A's, as the backpacks are set)
            .lcd1602 => &.{ 0x27, 0x3f },
            .ssd1309, .max7219, .ssd1680, .joystick, .microphone, .encoder, .ws2812, .apa102, .ir_receiver, .ds18b20, .dht, .seven_segment, .led, .rgb_led, .servo, .button, .potentiometer, .light_sensor, .buzzer, .range_finder, .stepper, .st7789, .hub75, .serial_flash, .dvi, .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => &.{},
        };
    }

    /// What to call its `line`, where the device's own name for it says more than the line's:
    /// an IR detector's two pins are the LED it watches and the output it drives, not a pair.
    pub fn lineLabel(k: Kind, line: Line) []const u8 {
        return switch (k) {
            .seven_segment => switch (line) {
                .data => "A",
                .int => "Button",
                else => line.label(),
            },
            .rgb_led => switch (line) {
                .data => "Red",
                .a => "Green",
                .b => "Blue",
                else => line.label(),
            },
            .ir_receiver => switch (line) {
                .a => "LED",
                .data => "OUT",
                else => line.label(),
            },
            .range_finder => switch (line) {
                .data => "Trig",
                .a => "Echo",
                else => line.label(),
            },
            .stepper => switch (line) {
                .data => "IN1",
                .clk => "IN2",
                .a => "IN3",
                .b => "IN4",
                else => line.label(),
            },
            .serial_flash => switch (line) {
                .data => "MOSI",
                .a => "MISO",
                else => line.label(),
            },
            .dvi => switch (line) {
                .data => "Lane 0",
                else => line.label(),
            },
            else => line.label(),
        };
    }

    /// Where its `line` goes when it isn't given a pin: where the example a device is for has
    /// it, else where the chip usually puts that line.
    pub fn defaultLine(k: Kind, chip: Chip, line: Line) u6 {
        return switch (k) {
            // Its output is on the first of the converter's inputs
            .microphone => if (chip == .rp2) 26 else chip.defaultLine(line),
            // Its two channels are on the pins the examples for it have them, side by side
            .encoder => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .a => 10,
                .b => 11,
                else => chip.defaultLine(line),
            },
            .seven_segment => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .data => 2,
                .int => 9,
                else => chip.defaultLine(line),
            },
            // Where a Pico has its own LED, so that the examples for it light this one too
            .led => if (chip != .rp2) chip.defaultLine(line) else 25,
            .rgb_led => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .data => 16,
                .a => 17,
                .b => 18,
                else => chip.defaultLine(line),
            },
            .servo => if (chip != .rp2) chip.defaultLine(line) else 0,
            // (the pin the examples that read a button have it on)
            .button => if (chip != .rp2) chip.defaultLine(line) else 15,
            // (the first of the converter's own pins)
            .potentiometer, .light_sensor => if (chip != .rp2) chip.defaultLine(line) else 26,
            .buzzer => if (chip != .rp2) chip.defaultLine(line) else 16,
            // (four pins in a row, clear of the buses' own)
            .stepper => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .data => 10,
                .clk => 11,
                .a => 12,
                .b => 13,
                else => chip.defaultLine(line),
            },
            // (what it is set off by, and what it answers on)
            .range_finder => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .data => 17,
                .a => 16,
                else => chip.defaultLine(line),
            },
            // The eight pins the chip's HSTX is on
            .dvi => if (chip != .rp2) chip.defaultLine(line) else 12,
            // On the pins a board calls its SPI: the controller's data out and the chip's own
            .serial_flash => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .data => 19,
                .a => 16,
                .clk => 18,
                .cs => 17,
                else => chip.defaultLine(line),
            },
            // Its pins are where the example for it has them: six colours from the bottom, the
            // five that pick a row above them, then the clock, the latch and the output enable
            .hub75 => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .data => 0,
                .a => 6,
                .clk => 11,
                .b => 12,
                else => chip.defaultLine(line),
            },
            // Its four pins start at the bottom, where the example for it has them
            .st7789 => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .data => 0,
                .clk => 1,
                .cs => 2,
                .dc => 3,
                else => chip.defaultLine(line),
            },
            // Its bus is the one pin, where the example for it has it
            .ds18b20, .dht => if (chip == .rp2) 15 else chip.defaultLine(line),
            // Its LED is on the pin the example for it drives, and its output on the next
            .ir_receiver => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .a => 14,
                .data => 15,
                else => chip.defaultLine(line),
            },
            // Its clock comes first, and its data after it
            .apa102 => if (chip != .rp2) chip.defaultLine(line) else switch (line) {
                .clk => 2,
                .data => 3,
                else => chip.defaultLine(line),
            },
            else => chip.defaultLine(line),
        };
    }

    /// Its pins of its own, besides its bus's. An I2C device on the GPIOs has no bus, so both
    /// of its lines are its own.
    pub fn lines(k: Kind, bus: Bus) []const Line {
        if (bus == .gpio and k.canBeOn(.i2c)) return &.{ .data, .clk };
        return switch (k) {
            .ssd1309 => &.{.dc},
            .mpl3115a2 => &.{.int},
            .ssd1680 => &.{ .dc, .busy },
            .joystick, .encoder => &.{ .a, .b },
            .microphone, .ws2812, .ds18b20, .dht => &.{.data},
            .apa102 => &.{ .clk, .data },
            .st7789 => &.{ .data, .clk, .cs, .dc },
            // (Its output enable is on the pin after its latch, as the panel's connector has them)
            .hub75 => &.{ .data, .a, .clk, .b },
            .serial_flash => &.{ .data, .a, .clk, .cs },
            // (Its segments start at its data pin; the button is the one after the last of them)
            .seven_segment => &.{ .data, .int },
            .led, .servo, .button, .potentiometer, .light_sensor, .buzzer => &.{.data},
            .range_finder => &.{ .data, .a },
            .stepper => &.{ .data, .clk, .a, .b },
            // (One a colour, in the order they are named)
            .rgb_led => &.{ .data, .a, .b },
            // (Its lanes and its clock are the pin pairs from there, as a DVI socket has them)
            .dvi => &.{.data},
            .ir_receiver => &.{ .a, .data },
            else => &.{},
        };
    }

    /// Its usual I2C address (0, if it isn't on I2C).
    pub fn usualAddress(k: Kind) u7 {
        const addrs = k.i2cAddresses();
        return if (addrs.len > 0) addrs[0] else 0;
    }

    /// What can be set on it while it runs.
    pub fn inputs(k: Kind) []const Input {
        return switch (k) {
            // A BMP280 has no humidity to set, and the BME280's is the last of them
            .bmp280 => bosch_inputs[0..2],
            .bme280 => bosch_inputs[0..3],
            .mpu6050, .mpu9250 => &mpu_inputs,
            // Only the ones with a thermometer have a temperature to set
            .ina219, .ina260 => ina_inputs[0..2],
            .ina228, .ina237 => ina_inputs[0..3],
            // Only the LIS3DH has a thermometer as well
            .mma8451 => accel_inputs[0..3],
            .lis3dh => accel_inputs[0..4],
            .mcp9808 => &mcp9808_inputs,
            .mpl3115a2 => &mpl_inputs,
            .pa1010d, .neo6m => &gps_inputs,
            .joystick => &joystick_inputs,
            .microphone => &microphone_inputs,
            .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => &bt_inputs,
            .ds18b20 => &ds18b20_inputs,
            .dht => &dht_inputs,
            .seven_segment => &seven_segment_inputs,
            .encoder => &encoder_inputs,
            .button => &button_inputs,
            .potentiometer => &knob_inputs,
            .range_finder => &range_inputs,
            .light_sensor => &light_inputs,
            else => &.{},
        };
    }

    pub fn fromName(text: []const u8) ?Kind {
        inline for (comptime std.enums.values(Kind)) |k| {
            if (std.ascii.eqlIgnoreCase(text, @tagName(k))) return k;
        }
        return null;
    }
};

/// The device itself, as the chip sees it.
pub const Model = union(Kind) {
    bmp280: Bmp280,
    bme280: Bmp280,
    mpu6050: Mpu,
    mpu9250: Mpu,
    ina219: Ina,
    ina228: Ina,
    ina237: Ina,
    ina260: Ina,
    lis3dh: Accel,
    mma8451: Accel,
    mcp9808: Mcp9808,
    pcf8523: Pcf8523,
    pa1010d: Gps,
    neo6m: Gps,
    ht16k33: ht16k33.Ht16k33,
    mpl3115a2: Mpl3115a2,
    joystick: Joystick,
    microphone: Microphone,
    encoder: Encoder,
    ws2812: led_strip.LedStrip,
    apa102: led_strip.LedStrip,
    ir_receiver: IrReceiver,
    ds18b20: Ds18b20,
    dht: Dht,
    seven_segment: SevenSegment,
    led: Led,
    rgb_led: Led,
    servo: Servo,
    button: Button,
    potentiometer: Potentiometer,
    light_sensor: Potentiometer,
    buzzer: Buzzer,
    range_finder: RangeFinder,
    stepper: Stepper,
    st7789: st7789.St7789,
    hub75: hub75.Hub75,
    dvi: dvi.Dvi,
    serial_flash: serial_flash.SerialFlash,
    ssd1306: ssd13xx.Ssd13xx,
    ssd1309: ssd13xx.Ssd13xx,
    lcd1602: lcd1602.Lcd1602,
    lcd_backpack: lcd1602.Lcd1602,
    max7219: max7219.Max7219,
    ssd1680: ssd1680.Ssd1680,
    bt_mouse: BtDevice,
    bt_keyboard: BtDevice,
    ble_mouse: BtDevice,
    ble_keyboard: BtDevice,
};

/// A Bluetooth device, as the board sees it: next to nothing. What it does is the radio's
/// business, so all of it is in the controller (`bluetooth.zig`) — all but its pairing button,
/// which is the one thing there is to work here.
pub const BtDevice = struct {
    /// How long its pairing button stays held. A real mouse or keyboard gives up after a
    /// couple of minutes of nobody pairing with it, rather than waiting for ever.
    pub const window_us: u64 = 2 * 60 * std.time.us_per_s;

    /// Whether its pairing button is held: while it is, an inquiry or a scan finds it and it
    /// pairs with a host that asks to. While it is not, it is still there to be connected to
    /// by a host that has paired with it before, as a real one is.
    pairing: bool = true,
    /// When the window it is held for runs out, in the board's microseconds. Null while there
    /// is none to run out: the button is up, or it has just been pressed and the board has
    /// yet to tell the device what the time is.
    until_us: ?u64 = null,
    /// How much of the window is left, for its panel to show. A whole one until the board
    /// says otherwise, and nothing at all while the button is up.
    left_us: u64 = window_us,

    pub fn powerOn(self: *BtDevice) void {
        self.until_us = null;
        self.left_us = if (self.pairing) window_us else 0;
    }

    /// Presses or lets go of its pairing button. Pressing it starts the window afresh, as
    /// pressing a real one again does.
    pub fn hold(self: *BtDevice, on: bool) void {
        self.pairing = on;
        self.until_us = null;
        self.left_us = if (on) window_us else 0;
    }

    /// Lets go of the button once its window has run out.
    pub fn tick(self: *BtDevice, now_us: u64) void {
        if (!self.pairing) return;
        const until = self.until_us orelse {
            self.until_us = now_us +| window_us;
            self.left_us = window_us;
            return;
        };
        if (now_us >= until) return self.hold(false);
        self.left_us = until - now_us;
    }

    /// How long its pairing button has left, in whole seconds, rounded up so that it reads
    /// 1 until it is really over.
    pub fn secondsLeft(self: *const BtDevice) u32 {
        return @intCast((self.left_us + std.time.us_per_s - 1) / std.time.us_per_s);
    }
};

/// Something to set on a device while it runs: a number, from `min` to `max`, or (`toggle`)
/// one of two states, which is 0 or 1 here and a switch where it is shown.
pub const Input = struct {
    label: []const u8,
    unit: []const u8,
    min: f32,
    max: f32,
    /// How many decimal places it is shown with (and set to).
    decimals: u8,
    /// Whether it is on or off rather than anywhere in between.
    toggle: bool = false,
    get: *const fn (*const Model) f32,
    set: *const fn (*Model, f32) void,
};

/// Something a device shows of what it is doing.
pub const Output = struct {
    label: []const u8,
    value: []const u8,
};

/// A device on a bus.
pub const PinDevice = struct {
    model: Model,
    bus: BusId,
    /// Its address, on I2C.
    addr: u7 = 0,
    /// On SPI, the GPIO that selects it; or null, the bus's own chip select (its CSn, or the
    /// GPIO the SDK drives by its SCK), wherever the firmware has it.
    cs: ?u6 = null,
    /// Where its I2C is bit-banged on two GPIOs rather than left to one of the chip's
    /// controllers, what puts the bits on those pins together into its bytes.
    pin_i2c: i2c_pins.PinI2c = .{},
    /// And where its SPI is, likewise, what puts the bits on its four pins together.
    pin_spi: spi_pins.PinSpi = .{},
    /// The GPIOs its own pins (`ownLines()`, by `Line`) are wired to; or null, where the
    /// chip has them by default (`Chip.defaultLine`).
    lines: [line_count]?u6 = @splat(null),

    const line_count = std.enums.values(Line).len;

    /// The GPIO its `line` is wired to, on `chip`.
    /// Lets a device that acts of its own accord — one whose readings come in over time, or
    /// which drives an interrupt pin — get on with it, at `now_us` on the board's clock. The
    /// app calls it as it runs, which is what a device with nothing on its bus to answer waits
    /// for.
    pub fn tick(self: *PinDevice, now_us: u64) void {
        switch (self.model) {
            inline else => |*m| if (@hasDecl(@TypeOf(m.*), "tick")) m.tick(now_us),
        }
    }

    /// The pins of its own, as it is wired.
    pub fn ownLines(self: *const PinDevice) []const Line {
        return self.kind().lines(self.bus.bus());
    }

    pub fn linePin(self: *const PinDevice, chip: Chip, line: Line) u6 {
        return self.lines[@backingInt(line)] orelse self.kind().defaultLine(chip, line);
    }

    pub fn init(kind_: Kind, bus: BusId, opts: struct { addr: ?u7 = null, cs: ?u6 = null }) PinDevice {
        var d: PinDevice = .{
            .model = switch (kind_) {
                inline else => |k| @unionInit(Model, @tagName(k), .{}),
            },
            .bus = bus,
            .addr = opts.addr orelse kind_.usualAddress(),
            .cs = if (bus.bus() == .spi) opts.cs else null,
        };
        d.powerOn();
        return d;
    }

    pub fn kind(self: *const PinDevice) Kind {
        return std.meta.activeTag(self.model);
    }

    /// As it starts when powered: what has been set on it (its inputs) is kept.
    pub fn powerOn(self: *PinDevice) void {
        switch (self.model) {
            .bmp280, .bme280 => |*m| m.* = .{
                .variant = if (self.kind() == .bme280) .bme280 else .bmp280,
                .centi_celsius = m.centi_celsius,
                .pascals = m.pascals,
                .centi_percent_rh = m.centi_percent_rh,
                .i2c_addr = self.addr,
            },
            .mpu6050, .mpu9250 => |*m| m.* = .{
                .variant = if (self.kind() == .mpu9250) .mpu9250 else .mpu6050,
                .milli_g = m.milli_g,
                .centi_dps = m.centi_dps,
                .centi_celsius = m.centi_celsius,
                .i2c_addr = self.addr,
            },
            .lis3dh, .mma8451 => |*m| m.* = .{
                .variant = if (self.kind() == .mma8451) .mma8451 else .lis3dh,
                .milli_g = m.milli_g,
                .centi_celsius = m.centi_celsius,
                .i2c_addr = self.addr,
            },
            .mcp9808 => |*m| m.* = .{ .centi_celsius = m.centi_celsius, .i2c_addr = self.addr },
            // (its clock is given to it again as it is attached)
            .pcf8523 => |*m| m.* = .{ .i2c_addr = self.addr },
            .ht16k33 => |*m| m.* = .{ .i2c_addr = self.addr },
            .mpl3115a2 => |*m| m.* = .{
                .centi_metres = m.centi_metres,
                .pressure_pa = m.pressure_pa,
                .centi_celsius = m.centi_celsius,
                .i2c_addr = self.addr,
            },
            .neo6m => |*m| m.* = .{
                .micro_degrees = m.micro_degrees,
                .centi_knots = m.centi_knots,
                .centi_metres = m.centi_metres,
                .satellites = m.satellites,
                // (A GPS receiver and nothing more, so its sentences say GP)
                .talker = "GP",
            },
            .pa1010d => |*m| m.* = .{
                .micro_degrees = m.micro_degrees,
                .centi_knots = m.centi_knots,
                .centi_metres = m.centi_metres,
                .satellites = m.satellites,
                .i2c_addr = self.addr,
            },
            .ina219, .ina228, .ina237, .ina260 => |*m| {
                const v: @TypeOf(m.variant) = switch (self.kind()) {
                    .ina228 => .ina228,
                    .ina237 => .ina237,
                    .ina260 => .ina260,
                    else => .ina219,
                };
                m.* = .{
                    .variant = v,
                    .milli_volts = m.milli_volts,
                    .milli_amps = m.milli_amps,
                    .centi_celsius = m.centi_celsius,
                    .shunt_micro_ohms = v.shuntMicroOhms(),
                    .i2c_addr = self.addr,
                };
            },
            .ssd1306 => |*m| m.* = .{ .i2c_addr = self.addr },
            .ssd1309 => |*m| m.* = .{ .variant = .ssd1309 },
            .lcd1602 => |*m| m.* = .{ .i2c_addr = self.addr },
            .lcd_backpack => |*m| {
                m.* = .{};
                m.powerOnSerial();
            },
            .max7219 => |*m| m.* = .{},
            .ssd1680 => |*m| m.powerOn(),
            .joystick => |*m| m.* = .{ .position = m.position, .pins = m.pins },
            .microphone => |*m| m.* = .{ .frequency = m.frequency, .amplitude_mv = m.amplitude_mv, .pin = m.pin },
            .encoder => |*m| m.* = .{ .speed = m.speed, .pins = m.pins, .chip_pins = m.chip_pins },
            .ir_receiver => |*m| m.powerOn(),
            .ds18b20 => |*m| m.powerOn(),
            .dht => |*m| m.powerOn(),
            .seven_segment => |*m| m.powerOn(),
            .led, .rgb_led => |*m| {
                m.beRgb(self.kind() == .rgb_led);
                m.powerOn();
            },
            .servo => |*m| m.powerOn(),
            .button => |*m| m.powerOn(),
            .potentiometer, .light_sensor => |*m| {
                m.variant = if (self.kind() == .light_sensor) .light_sensor else .potentiometer;
                m.powerOn();
            },
            .buzzer => |*m| m.powerOn(),
            .range_finder => |*m| m.powerOn(),
            .stepper => |*m| m.powerOn(),
            .st7789 => |*m| m.powerOn(),
            .hub75 => |*m| m.powerOn(),
            .dvi => |*m| m.powerOn(),
            .serial_flash => |*m| m.powerOn(),
            .ws2812, .apa102 => |*m| {
                m.variant = if (self.kind() == .apa102) .apa102 else .ws2812;
                m.powerOn();
            },
            .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => |*m| m.powerOn(),
        }
    }

    /// Puts it on `chip`'s bus (as `powerOn` leaves it); `chip` keeps a pointer to it.
    pub fn attach(self: *PinDevice, chip: anytype) !void {
        self.powerOn();
        // A wireless device is not on the chip at all: the radio is given it instead.
        if (!self.bus.bus().onPins()) return;
        switch (self.model) {
            inline else => |*m| {
                const T = @TypeOf(m.*);
                const c: Chip = if (@hasField(@TypeOf(chip.*), "bsc0")) .bcm283x else .rp2;
                if (@hasDecl(T, "useClock")) m.useClock(clock.Clock.of(@TypeOf(chip.*), chip));
                if (@hasDecl(T, "wire")) {
                    m.wire(chip.devicePins(), .{
                        .dc = self.linePin(c, .dc),
                        .busy = self.linePin(c, .busy),
                        .int = self.linePin(c, .int),
                        .data = self.linePin(c, .data),
                        .clk = self.linePin(c, .clk),
                        .cs = self.linePin(c, .cs),
                        .a = self.linePin(c, .a),
                        .b = self.linePin(c, .b),
                    });
                }
                switch (self.bus.bus()) {
                    .i2c => if (@hasDecl(T, "i2cDevice")) try chip.attachI2c(m.i2cDevice(), self.bus.instance()) else return error.NotOnI2c,
                    .spi => if (@hasDecl(T, "spiDevice")) try chip.attachSpi(m.spiDevice(), self.bus.instance(), self.cs) else return error.NotOnSpi,
                    .uart => {
                        if (!@hasDecl(@TypeOf(chip.*), "attachUart") or !@hasDecl(T, "uartDevice")) return error.NotOnUart;
                        // Its own end of the line, to say what it likes on
                        m.wireUart(chip.uartLine(self.bus.instance()));
                        try chip.attachUart(m.uartDevice(), self.bus.instance());
                    },
                    .gpio => {
                        // On no bus: it is wired to GPIOs of its own, and reads or drives them
                        // directly. A voltage it puts on a pin goes to the chip's converter.
                        if (@hasDecl(T, "i2cDevice")) {
                            // Its own I2C, bit-banged: the bus is two pins of its own
                            self.pin_i2c = .{
                                .device = m.i2cDevice(),
                                .pins = chip.devicePins(),
                                .sda = self.linePin(c, .data),
                                .scl = self.linePin(c, .clk),
                            };
                            try chip.attachPins(self.pin_i2c.watcher());
                            return;
                        }
                        if (@hasDecl(T, "spiDevice")) {
                            // Its own SPI, bit-banged: four pins of its own make the bus
                            self.pin_spi = .{
                                .device = m.spiDevice(),
                                .pins = chip.devicePins(),
                                .mosi_pin = self.linePin(c, .data),
                                .miso_pin = self.linePin(c, .a),
                                .clk_pin = self.linePin(c, .clk),
                                .cs_pin = self.linePin(c, .cs),
                            };
                            try chip.attachPins(self.pin_spi.watcher());
                            return;
                        }
                        if (!@hasDecl(T, "analogSource") and !@hasDecl(T, "pinWatcher")) return error.NotOnGpio;
                        if (@hasDecl(T, "analogSource")) {
                            for (self.ownLines()) |l| try chip.attachAnalog(self.linePin(c, l), m.analogSource());
                        }
                        if (@hasDecl(T, "pinWatcher")) try chip.attachPins(m.pinWatcher());
                    },
                    .bluetooth => unreachable, // Returned above: it is on no bus of the chip's
                }
            },
        }
    }

    /// What it shows of what it is doing, in `buf` (its values written in `text`).
    pub fn outputs(self: *const PinDevice, buf: *[4]Output, text: []u8) []Output {
        switch (self.model) {
            .bmp280, .bme280 => |*m| {
                buf[0] = .{ .label = "Mode", .value = switch (m.mode()) {
                    0 => "Sleep",
                    1, 2 => "Forced",
                    3 => "Normal",
                } };
                // What it measures, and how many times over
                const t: u3 = @truncate(m.ctrl_meas >> 5);
                const p: u3 = @truncate(m.ctrl_meas >> 2);
                buf[1] = .{ .label = "Measuring", .value = if (t == 0 and p == 0)
                    "Nothing"
                else if (p == 0)
                    std.fmt.bufPrint(text, "Temperature (×{d})", .{times(t)}) catch ""
                else if (t == 0)
                    std.fmt.bufPrint(text, "Pressure (×{d})", .{times(p)}) catch ""
                else
                    std.fmt.bufPrint(text, "Temperature (×{d}), pressure (×{d})", .{ times(t), times(p) }) catch "" };
                return buf[0..2];
            },
            .lis3dh, .mma8451 => |*m| {
                buf[0] = .{ .label = "Mode", .value = if (m.measuring()) "Measuring" else "Idle" };
                buf[1] = .{ .label = "Range", .value = std.fmt.bufPrint(text, "\u{b1}{d}g", .{@divTrunc(@as(i32, 1000) * 8192 / 4, m.countsPerG() * 1024)}) catch "" };
                return buf[0..2];
            },
            .mpl3115a2 => |*m| {
                buf[0] = .{ .label = "Measuring", .value = if (!m.active())
                    "Standing by"
                else if (m.altimeter())
                    "Height"
                else
                    "Pressure" };
                buf[1] = .{ .label = "Readings waiting", .value = std.fmt.bufPrint(text, "{d}{s}", .{ m.count, if (m.overflowed) " (full)" else "" }) catch "" };
                return buf[0..2];
            },
            .ht16k33 => |*m| {
                buf[0] = .{ .label = "Display", .value = if (!m.running)
                    "Asleep"
                else if (!m.display_on)
                    "Off"
                else if (m.blink != 0)
                    "Blinking"
                else
                    "On" };
                buf[1] = .{ .label = "Brightness", .value = std.fmt.bufPrint(text, "{d}/16", .{@as(u8, m.brightness) + 1}) catch "" };
                return buf[0..2];
            },
            .pa1010d, .neo6m => |*m| {
                buf[0] = .{ .label = "Fix", .value = if (m.hasFix()) "Good" else "None" };
                buf[1] = .{ .label = "Satellites", .value = std.fmt.bufPrint(text, "{d}", .{m.satellites}) catch "" };
                return buf[0..2];
            },
            .pcf8523 => |*m| {
                const t = m.time();
                buf[0] = .{ .label = "Time", .value = std.fmt.bufPrint(text, "20{d:0>2}-{d:0>2}-{d:0>2} {d:0>2}:{d:0>2}:{d:0>2}", .{ t.year, t.month, t.day, t.hour, t.minute, t.second }) catch "" };
                buf[1] = .{ .label = "Alarm", .value = if (m.control_2 & 0x08 != 0) "Ringing" else "Not ringing" };
                return buf[0..2];
            },
            .mcp9808 => |*m| {
                const t = m.ambient();
                buf[0] = .{ .label = "Limits passed", .value = if (t & 0x8000 != 0)
                    "Critical"
                else if (t & 0x4000 != 0)
                    "Upper"
                else if (t & 0x2000 != 0)
                    "Lower"
                else
                    "None" };
                return buf[0..1];
            },
            .ina219, .ina228, .ina237, .ina260 => |*m| {
                buf[0] = .{ .label = "Shunt", .value = std.fmt.bufPrint(text, "{d} m\u{3a9}", .{@divTrunc(m.shunt_micro_ohms, 1000)}) catch "" };
                buf[1] = .{ .label = "Calibrated", .value = if (!m.variant.needsCalibration())
                    "Not needed"
                else if (m.calibration == 0)
                    "No"
                else
                    "Yes" };
                return buf[0..2];
            },
            .mpu6050, .mpu9250 => |*m| {
                buf[0] = .{ .label = "Mode", .value = if (m.asleep()) "Asleep" else "Measuring" };
                buf[1] = .{ .label = "Acceleration", .value = std.fmt.bufPrint(text, "\u{b1}{d}g", .{@divTrunc(m.accelRangeMilliG(), 1000)}) catch "" };
                return buf[0..2];
            },
            .ssd1306, .ssd1309 => |*m| {
                buf[0] = .{ .label = "Display", .value = if (m.on) "On" else "Off" };
                return buf[0..1];
            },
            .lcd_backpack => |*m| {
                buf[0] = .{ .label = "Display", .value = if (m.display_on) "On" else "Off" };
                return buf[0..1];
            },
            .lcd1602 => |*m| {
                buf[0] = .{ .label = "Display", .value = if (m.display_on) "On" else "Off" };
                buf[1] = .{ .label = "Backlight", .value = if (m.port & 0x08 != 0) "On" else "Off" };
                return buf[0..2];
            },
            .max7219 => |*m| {
                buf[0] = .{ .label = "Display", .value = if (m.chips[0].test_mode) "Test" else if (m.chips[0].shutdown) "Shut down" else "On" };
                buf[1] = .{ .label = "Intensity", .value = std.fmt.bufPrint(text, "{d} of 15", .{m.chips[0].intensity}) catch "" };
                return buf[0..2];
            },
            .ssd1680 => |*m| {
                buf[0] = .{ .label = "Updates", .value = std.fmt.bufPrint(text, "{d}", .{m.updates}) catch "" };
                buf[1] = .{ .label = "Mode", .value = if (m.asleep) "Deep sleep" else "Awake" };
                return buf[0..2];
            },
            .joystick => |*m| {
                buf[0] = .{ .label = "Voltages", .value = std.fmt.bufPrint(text, "{d} mV, {d} mV", .{ Joystick.axisMv(m.position[0]), Joystick.axisMv(m.position[1]) }) catch "" };
                return buf[0..1];
            },
            .microphone => |*m| {
                buf[0] = .{ .label = "Hearing", .value = if (m.frequency == 0 or m.amplitude_mv == 0) "Nothing" else std.fmt.bufPrint(text, "{d} Hz", .{m.frequency}) catch "" };
                return buf[0..1];
            },
            .seven_segment => |*m| {
                buf[0] = .{ .label = "Showing", .value = if (m.digit()) |d| std.fmt.bufPrint(text, "{d}", .{d}) catch "" else if (m.segments == 0) "Nothing" else "Not a digit" };
                return buf[0..1];
            },
            .led => |*m| {
                buf[0] = .{ .label = "Lit", .value = std.fmt.bufPrint(text, "{d:.0} %", .{m.lit(0) * 100}) catch "" };
                return buf[0..1];
            },
            .rgb_led => |*m| {
                var used: usize = 0;
                for ([_][]const u8{ "Red", "Green", "Blue" }, 0..) |name, c| {
                    const value = std.fmt.bufPrint(text[used..], "{d:.0} %", .{m.lit(c) * 100}) catch "";
                    used += value.len;
                    buf[c] = .{ .label = name, .value = value };
                }
                return buf[0..3];
            },
            .servo => |*m| {
                buf[0] = .{ .label = "Pulse", .value = if (m.pulse_us) |us| std.fmt.bufPrint(text, "{d:.2} ms", .{us / 1000}) catch "" else "None" };
                const angle = std.fmt.bufPrint(text[buf[0].value.len..], "{d:.0}", .{m.angle_deg}) catch "";
                buf[1] = .{ .label = "Angle", .value = angle };
                return buf[0..2];
            },
            .dht => |*m| {
                const r = m.reading();
                buf[0] = .{ .label = "Sending", .value = std.fmt.bufPrint(text, "{x:0>2} {x:0>2} {x:0>2} {x:0>2} {x:0>2}", .{ r[0], r[1], r[2], r[3], r[4] }) catch "" };
                return buf[0..1];
            },
            .ds18b20 => |*m| {
                buf[0] = .{ .label = "Serial", .value = std.fmt.bufPrint(text, "{x:0>16}", .{m.rom()}) catch "" };
                buf[1] = .{ .label = "State", .value = if (m.convert_at_ns != null) "Measuring" else "Idle" };
                return buf[0..2];
            },
            .dvi => |*m| {
                const half = text.len / 2;
                buf[0] = .{ .label = "Frames", .value = std.fmt.bufPrint(text[0..half], "{d}", .{m.frames}) catch "" };
                buf[1] = .{ .label = "Link", .value = if (m.locked) std.fmt.bufPrint(text[half..], "{d} pixels a frame", .{m.pixels}) catch "" else "No signal" };
                return buf[0..2];
            },
            .serial_flash => |*m| {
                buf[0] = .{ .label = "Written", .value = std.fmt.bufPrint(text, "{d} of {d} bytes", .{ m.usedBytes(), serial_flash.size }) catch "" };
                return buf[0..1];
            },
            .hub75 => |*m| {
                // (Two of them to write, so the room for them is split in two)
                const half = text.len / 2;
                buf[0] = .{ .label = "Lit", .value = std.fmt.bufPrint(text[0..half], "{d} of {d}", .{ m.litCount(), hub75.width * hub75.height }) catch "" };
                buf[1] = .{ .label = "Lighting rows", .value = std.fmt.bufPrint(text[half..], "{d} and {d}", .{ m.row, @as(u16, m.row) + hub75.height / 2 }) catch "" };
                return buf[0..2];
            },
            .st7789 => |*m| {
                buf[0] = .{ .label = "Display", .value = if (m.sleeping) "Asleep" else if (m.on) "On" else "Off" };
                buf[1] = .{ .label = "Window", .value = std.fmt.bufPrint(text, "{d}\u{d7}{d}", .{ m.x1 - m.x0 + 1, m.y1 - m.y0 + 1 }) catch "" };
                return buf[0..2];
            },
            .ir_receiver => |*m| {
                buf[0] = .{ .label = "Seeing", .value = if (m.burst) "A burst" else "Nothing" };
                return buf[0..1];
            },
            .ws2812, .apa102 => |*m| {
                buf[0] = .{ .label = "Lit", .value = std.fmt.bufPrint(text, "{d} of {d}", .{ m.litCount(), led_strip.count }) catch "" };
                return buf[0..1];
            },
            .stepper => |*m| {
                const half = text.len / 2;
                buf[0] = .{ .label = "Turned to", .value = std.fmt.bufPrint(text[0..half], "{d:.1}\u{b0}", .{m.angleDeg()}) catch "" };
                buf[1] = .{ .label = "Steps", .value = std.fmt.bufPrint(text[half..], "{d}", .{m.steps()}) catch "" };
                buf[2] = .{ .label = "Coils", .value = if (m.holding) "Holding" else "Off" };
                return buf[0..3];
            },
            .range_finder => |*m| {
                const half = text.len / 2;
                buf[0] = .{ .label = "Looking at", .value = if (m.distance_cm > range_mod.furthest_cm)
                    "Nothing in range"
                else
                    std.fmt.bufPrint(text[0..half], "{d:.0} cm away", .{@max(m.distance_cm, range_mod.nearest_cm)}) catch "" };
                buf[1] = .{ .label = "Echo", .value = if (m.echoing()) "Answering" else "Quiet" };
                buf[2] = .{ .label = "Set off", .value = std.fmt.bufPrint(text[half..], "{d} times", .{m.pings}) catch "" };
                return buf[0..3];
            },
            .buzzer => |*m| {
                if (!m.sounding()) {
                    buf[0] = .{ .label = "Sounding", .value = "Silent" };
                    return buf[0..1];
                }
                const half = text.len / 2;
                buf[0] = .{ .label = "Sounding", .value = std.fmt.bufPrint(text[0..half], "{d:.0} Hz", .{m.hz}) catch "" };
                buf[1] = .{ .label = "Note", .value = if (m.note()) |n|
                    std.fmt.bufPrint(text[half..], "{s}{d}{s}{d} cents", .{ n.name, n.octave, if (n.cents < 0) ", " else ", +", n.cents }) catch ""
                else
                    "Off the scale" };
                return buf[0..2];
            },
            .potentiometer, .light_sensor => |*m| {
                const mv = m.wiperMv();
                buf[0] = .{ .label = "Wiper", .value = std.fmt.bufPrint(text, "{d}.{d:0>2} V", .{ mv / 1000, mv % 1000 / 10 }) catch "" };
                return buf[0..1];
            },
            .button => |*m| {
                buf[0] = .{ .label = "Pin", .value = if (m.down) "Held down" else "Let go of" };
                buf[1] = .{ .label = "Pressed", .value = std.fmt.bufPrint(text, "{d} times", .{m.presses}) catch "" };
                return buf[0..2];
            },
            .encoder => |*m| {
                buf[0] = .{ .label = "Position", .value = std.fmt.bufPrint(text, "{d} steps", .{m.position}) catch "" };
                buf[1] = .{ .label = "Turning", .value = if (m.speed == 0) "Not at all" else if (m.speed > 0) "Forwards" else "Backwards" };
                return buf[0..2];
            },
            // What a Bluetooth device is doing is the radio's to show, not the device's. All
            // it has of its own is how long its pairing button has left, while it is held.
            .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => |*m| {
                if (!m.pairing) return buf[0..0];
                const left = m.secondsLeft();
                buf[0] = .{ .label = "Pairing", .value = std.fmt.bufPrint(text, "Ends in {d}:{d:0>2}", .{ left / 60, left % 60 }) catch "" };
                return buf[0..1];
            },
        }
    }

    /// Draws what it shows, if it is a display (`kind().picture()` in size), in `out`.
    pub fn render(self: *const PinDevice, out: []u32) void {
        switch (self.model) {
            .bmp280, .bme280, .mpu6050, .mpu9250, .ina219, .ina228, .ina237, .ina260, .lis3dh, .mma8451, .mcp9808, .pcf8523, .pa1010d, .neo6m, .mpl3115a2, .joystick, .microphone, .encoder, .ir_receiver, .ds18b20, .dht, .serial_flash, .button, .potentiometer, .light_sensor, .buzzer, .range_finder, .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => {},
            .ssd1306, .ssd1309 => |*m| m.render(out),
            .ws2812, .apa102 => |*m| m.render(out),
            .st7789 => |*m| m.render(out),
            .hub75 => |*m| m.render(out),
            .dvi => |*m| m.render(out),
            .seven_segment => |*m| m.render(out),
            .led, .rgb_led => |*m| m.render(out),
            .servo => |*m| m.render(out),
            .stepper => |*m| m.render(out),
            .ht16k33 => |*m| m.render(out),
            .lcd1602, .lcd_backpack => |*m| m.render(out),
            .max7219 => |*m| m.render(out),
            .ssd1680 => |*m| m.render(out),
        }
    }

    /// Changes when what `outputs` shows does.
    pub fn shownGen(self: *const PinDevice) u32 {
        return switch (self.model) {
            .bmp280, .bme280 => |*m| m.ctrl_meas,
            .lis3dh, .mma8451 => |*m| @as(u32, m.ctrl1) | (@as(u32, m.range_cfg) << 8),
            .mcp9808 => |*m| @as(u32, m.ambient()),
            .pcf8523 => |*m| @truncate(@as(u64, @bitCast(m.seconds()))),
            .mpl3115a2 => |*m| @as(u32, @intCast(m.count)) | (@as(u32, @intFromBool(m.overflowed)) << 8),
            .pa1010d, .neo6m => |*m| @bitCast(m.micro_degrees[0] ^ m.micro_degrees[1] ^ @as(i32, m.satellites)),
            .ina219, .ina228, .ina237, .ina260 => |*m| @as(u32, m.config) | (@as(u32, m.calibration) << 16),
            .mpu6050, .mpu9250 => |*m| @as(u32, m.pwr_mgmt_1) | (@as(u32, m.accel_config) << 8) | (@as(u32, m.gyro_config) << 16),
            .ssd1306, .ssd1309 => |*m| m.gen,
            // (its blinking moves on with the clock, so it is drawn again each time)
            .ht16k33 => |*m| m.gen +% @as(u32, @intFromBool(m.showing())),
            .lcd1602, .lcd_backpack => |*m| m.gen,
            .max7219 => |*m| m.gen,
            .ssd1680 => |*m| m.gen,
            .joystick => |*m| @bitCast(m.position[0] ^ (m.position[1] << 12)),
            .microphone => |*m| m.frequency ^ (m.amplitude_mv << 16),
            .encoder => |*m| @truncate(@as(u64, @bitCast(m.position))),
            .ir_receiver => |*m| @intFromBool(m.burst),
            .ds18b20 => |*m| @bitCast(m.centi_celsius ^ @as(i32, @intFromBool(m.convert_at_ns != null))),
            .dht => |*m| @as(u32, @intCast(m.deci_humidity)) << 16 ^ @as(u16, @bitCast(m.deci_celsius)),
            .ws2812, .apa102 => |*m| m.gen,
            .st7789 => |*m| m.gen,
            .hub75 => |*m| m.gen,
            .dvi => |*m| m.gen,
            .seven_segment => |*m| m.gen,
            .led, .rgb_led => |*m| m.gen,
            .servo => |*m| m.gen,
            .button => |*m| m.presses *% 2 +% @as(u32, @intFromBool(m.down)),
            .potentiometer, .light_sensor => |*m| @bitCast(m.position),
            .buzzer => |*m| m.gen,
            .range_finder => |*m| m.gen,
            .stepper => |*m| m.gen,
            .serial_flash => |*m| m.gen,
            // (drawn again as each second of its pairing window goes)
            .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => |*m| m.secondsLeft(),
        };
    }

    /// It, as `parse` reads it: "bmp280@i2c0" (at its usual address), "bmp280@i2c0/77",
    /// "bmp280@spi0" (on its chip select) or "bmp280@spi0,17" (selected by GPIO 17); and its own
    /// pins where they aren't the chip's usual ones: "ssd1680@spi1,dc6,busy7", or
    /// "bmp280@gpio/77,data4,clk5" for one bit-banged on two pins.
    pub fn format(self: *const PinDevice, buf: []u8) []const u8 {
        var w: std.Io.Writer = .fixed(buf);
        w.print("{s}@{s}", .{ @tagName(self.kind()), @tagName(self.bus) }) catch return "";
        if (self.cs) |cs| {
            w.print(",{d}", .{cs}) catch return "";
        } else if ((self.bus.bus() == .i2c or (self.bus.bus() == .gpio and self.kind().bitBangable())) and
            self.addr != self.kind().usualAddress())
        {
            w.print("/{x}", .{self.addr}) catch return "";
        }
        for (self.ownLines()) |l| if (self.lines[@backingInt(l)]) |pin| {
            w.print(",{s}{d}", .{ @tagName(l), pin }) catch return "";
        };
        return w.buffered();
    }

    /// Reads a device as `format` writes it; or (as the command line has had it) by a pin of its
    /// bus: "bmp280@4" (I2C, its SDA pin) or "bmp280@18,17" (SPI, its SCK pin and chip select).
    pub fn parse(spec: []const u8) !PinDevice {
        const at = std.mem.indexOfScalar(u8, spec, '@') orelse return error.BadDevice;
        const k = Kind.fromName(spec[0..at]) orelse return error.UnknownDevice;
        const rest = spec[at + 1 ..];
        // Its bus comes first, then its address, then the pins of its own: which bus it is on
        // says which of those it has, so that is read before them.
        const after = std.mem.indexOfScalar(u8, rest, ',');
        const head = rest[0 .. after orelse rest.len];
        var addr: ?u7 = null;
        var where = head;
        if (std.mem.indexOfScalar(u8, head, '/')) |slash| {
            addr = std.fmt.parseInt(u7, head[slash + 1 ..], 16) catch return error.BadDevice;
            where = head[0..slash];
        }
        var cs: ?u6 = null;
        var lines: [line_count]?u6 = @splat(null);
        const bus: BusId = BusId.fromName(where) orelse blk: {
            const pin = std.fmt.parseInt(u6, where, 10) catch return error.BadDevice;
            // (A pin of a bus of the chip's: an SPI device's SCK, if a chip select follows it,
            // else an I2C device's SDA)
            if (after) |comma| {
                var it = std.mem.splitScalar(u8, rest[comma + 1 ..], ',');
                while (it.next()) |item| {
                    if (item.len == 0 or !std.ascii.isDigit(item[0])) continue;
                    if (pin % 4 != 2) return error.BadDevice;
                    break :blk if (@as(u1, @truncate(pin / 8)) == 0) .spi0 else .spi1;
                }
            }
            if (pin % 2 != 0) return error.BadDevice;
            break :blk if (@as(u1, @truncate(pin / 2)) == 0) .i2c0 else .i2c1;
        };
        if (!k.canBeOn(bus.bus())) return error.BadDevice;
        if (after) |comma| {
            var it = std.mem.splitScalar(u8, rest[comma + 1 ..], ',');
            while (it.next()) |item| {
                const l: ?Line = for (std.enums.values(Line)) |l| {
                    if (std.mem.startsWith(u8, item, @tagName(l))) break l;
                } else null;
                const num = item[if (l) |x| @tagName(x).len else 0..];
                const pin = std.fmt.parseInt(u6, num, 10) catch return error.BadDevice;
                if (pin >= 48) return error.BadDevice;
                if (l) |x| {
                    if (std.mem.indexOfScalar(Line, k.lines(bus.bus()), x) == null) return error.BadDevice;
                    lines[@backingInt(x)] = pin;
                } else if (cs == null) cs = pin else return error.BadDevice;
            }
        }
        // (An address is a device's wherever its I2C is, a bus of the chip's or two pins)
        if (addr) |a| if (!k.canBeOn(.i2c) or (bus.bus() != .i2c and bus.bus() != .gpio) or
            std.mem.indexOfScalar(u7, k.i2cAddresses(), a) == null) return error.BadDevice;
        if (cs != null and bus.bus() != .spi) return error.BadDevice;
        var d: PinDevice = .init(k, bus, .{ .addr = addr, .cs = cs });
        d.lines = lines;
        return d;
    }
};

/// How many samples an oversampling setting takes (one of 1 to 5; more are 16).
fn times(osrs: u3) u8 {
    return @as(u8, 1) << @min(osrs - 1, 4);
}

/// What can be set on a BMP280 or a BME280 (whose humidity is the last of them).
const bosch_inputs = [_]Input{
    .{
        .label = "Temperature",
        .unit = "°C",
        .min = -40,
        .max = 85,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(bosch(m).centi_celsius)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                boschOf(m).centi_celsius = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
    .{
        .label = "Pressure",
        .unit = "hPa",
        .min = 300,
        .max = 1100,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(bosch(m).pascals)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                boschOf(m).pascals = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
    .{
        .label = "Humidity",
        .unit = "%",
        .min = 0,
        .max = 100,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(bosch(m).centi_percent_rh)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                boschOf(m).centi_percent_rh = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
};

/// What can be set on an altimeter: how high it is, how hard the air presses, and how warm it
/// is.
const mpl_inputs = [_]Input{
    .{
        .label = "Altitude",
        .unit = "m",
        .min = -698,
        .max = 11_775,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(mpl(m).centi_metres)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                mplOf(m).centi_metres = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
    .{
        .label = "Pressure",
        .unit = "hPa",
        .min = 200,
        .max = 1100,
        .decimals = 2,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(mpl(m).pressure_pa)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                mplOf(m).pressure_pa = @intFromFloat(@round(v * 100));
            }
        }.f,
    },
    .{
        .label = "Temperature",
        .unit = "\u{b0}C",
        .min = -40,
        .max = 85,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(mpl(m).centi_celsius)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                mplOf(m).centi_celsius = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
};

/// What can be set on a joystick: how far it is pushed each way.
const joystick_inputs = [_]Input{
    joystickAxis(0, "Left and right"),
    joystickAxis(1, "Up and down"),
};

/// One of a joystick's axes, as a percentage of its travel either side of the middle.
fn joystickAxis(comptime axis: usize, comptime name: []const u8) Input {
    return .{
        .label = name,
        .unit = "%",
        .min = -100,
        .max = 100,
        .decimals = 0,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(joystickOf(@constCast(m)).position[axis])) / 10;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                joystickOf(m).position[axis] = @intFromFloat(@round(v) * 10);
            }
        }.f,
    };
}

fn joystickOf(m: *Model) *Joystick {
    return switch (m.*) {
        .joystick => |*s| s,
        else => unreachable,
    };
}

/// What can be set on a microphone: the tone it hears, and how loud.
const microphone_inputs = [_]Input{
    .{
        .label = "Tone",
        .unit = "Hz",
        .min = 0,
        .max = 20_000,
        .decimals = 0,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @floatFromInt(microphoneOf(@constCast(m)).frequency);
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                microphoneOf(m).frequency = @intFromFloat(@round(v));
            }
        }.f,
    },
    .{
        .label = "Loudness",
        .unit = "mV",
        .min = 0,
        .max = 1650,
        .decimals = 0,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @floatFromInt(microphoneOf(@constCast(m)).amplitude_mv);
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                microphoneOf(m).amplitude_mv = @intFromFloat(@round(v));
            }
        }.f,
    },
};

/// What can be set on an encoder: how fast its shaft is being turned, and which way.
const encoder_inputs = [_]Input{
    .{
        .label = "Speed",
        .unit = "steps/s",
        .min = -4000,
        .max = 4000,
        .decimals = 0,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @floatFromInt(encoderOf(@constCast(m)).speed);
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                encoderOf(m).speed = @intFromFloat(@round(v));
            }
        }.f,
    },
};

/// What can be set on a knob: how far round it is. A light sensor is the same part with the
/// light on it instead of a finger.
const knob_inputs = [_]Input{
    .{
        .label = "Turned",
        .unit = "%",
        .min = 0,
        .max = 100,
        .decimals = 0,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(potOf(@constCast(m)).position)) / 10;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                potOf(m).position = @intFromFloat(@round(v * 10));
            }
        }.f,
    },
};

const light_inputs = [_]Input{
    .{
        .label = "Light",
        .unit = "%",
        .min = 0,
        .max = 100,
        .decimals = 0,
        .get = knob_inputs[0].get,
        .set = knob_inputs[0].set,
    },
};

fn potOf(m: *Model) *Potentiometer {
    return switch (m.*) {
        .potentiometer, .light_sensor => |*p| p,
        else => unreachable,
    };
}

/// What can be set on a range finder: how far away what it is looking at is. Past how far it
/// can see, there is nothing there.
const range_inputs = [_]Input{
    .{
        .label = "Distance",
        .unit = "cm",
        .min = 0,
        .max = 500,
        .decimals = 0,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @constCast(m).range_finder.distance_cm;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                m.range_finder.distance_cm = v;
            }
        }.f,
    },
};

/// What can be set on a button: whether a finger is on it.
const button_inputs = [_]Input{
    .{
        .label = "Pressed",
        .unit = "",
        .min = 0,
        .max = 1,
        .decimals = 0,
        .toggle = true,
        .get = struct {
            fn f(m: *const Model) f32 {
                return if (@constCast(m).button.down) 1 else 0;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                m.button.press(v >= 0.5);
            }
        }.f,
    },
};

/// What can be set on a 1-Wire thermometer: how warm it is.
const ds18b20_inputs = [_]Input{
    .{
        .label = "Temperature",
        .unit = "\u{b0}C",
        .min = -55,
        .max = 125,
        .decimals = 2,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(ds18b20Of(@constCast(m)).centi_celsius)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                ds18b20Of(m).centi_celsius = @intFromFloat(@round(v * 100));
            }
        }.f,
    },
};

const dht_inputs = [_]Input{
    .{
        .label = "Temperature",
        .unit = "\u{b0}C",
        .min = -40,
        .max = 80,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(dhtOf(@constCast(m)).deci_celsius)) / 10;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                dhtOf(m).deci_celsius = @intFromFloat(@round(v * 10));
            }
        }.f,
    },
    .{
        .label = "Humidity",
        .unit = "%",
        .min = 0,
        .max = 100,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(dhtOf(@constCast(m)).deci_humidity)) / 10;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                dhtOf(m).deci_humidity = @intFromFloat(@round(v * 10));
            }
        }.f,
    },
};

const seven_segment_inputs = [_]Input{
    .{
        .label = "Button",
        .unit = "",
        .min = 0,
        .max = 1,
        .decimals = 0,
        .toggle = true,
        .get = struct {
            fn f(m: *const Model) f32 {
                return if (sevenSegmentOf(@constCast(m)).pressed) 1 else 0;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                sevenSegmentOf(m).press(v >= 0.5);
            }
        }.f,
    },
};

/// What can be set on a Bluetooth device: its pairing button, which a real one is held down on
/// to let a new host find it and pair with it, and which gives up after a couple of minutes.
const bt_inputs = [_]Input{
    .{
        .label = "Pairing",
        .unit = "",
        .min = 0,
        .max = 1,
        .decimals = 0,
        .toggle = true,
        .get = struct {
            fn f(m: *const Model) f32 {
                return if (btOf(@constCast(m)).pairing) 1 else 0;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                btOf(m).hold(v >= 0.5);
            }
        }.f,
    },
};

fn btOf(m: *Model) *BtDevice {
    return switch (m.*) {
        .bt_mouse, .bt_keyboard, .ble_mouse, .ble_keyboard => |*b| b,
        else => unreachable,
    };
}

fn sevenSegmentOf(m: *Model) *SevenSegment {
    return switch (m.*) {
        .seven_segment => |*s| s,
        else => unreachable,
    };
}

fn dhtOf(m: *Model) *Dht {
    return switch (m.*) {
        .dht => |*s| s,
        else => unreachable,
    };
}

fn ds18b20Of(m: *Model) *Ds18b20 {
    return switch (m.*) {
        .ds18b20 => |*s| s,
        else => unreachable,
    };
}

fn encoderOf(m: *Model) *Encoder {
    return switch (m.*) {
        .encoder => |*s| s,
        else => unreachable,
    };
}

fn microphoneOf(m: *Model) *Microphone {
    return switch (m.*) {
        .microphone => |*s| s,
        else => unreachable,
    };
}

fn mpl(m: *const Model) *const Mpl3115a2 {
    return switch (m.*) {
        .mpl3115a2 => |*s| s,
        else => unreachable,
    };
}

fn mplOf(m: *Model) *Mpl3115a2 {
    return switch (m.*) {
        .mpl3115a2 => |*s| s,
        else => unreachable,
    };
}

/// What can be set on a GNSS receiver: where it is, how fast it is going, and how many
/// satellites it has.
const gps_inputs = [_]Input{
    gpsDegrees(0, "Latitude", 90),
    gpsDegrees(1, "Longitude", 180),
    .{
        .label = "Altitude",
        .unit = "m",
        .min = -400,
        .max = 9000,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(gps(m).centi_metres)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                gpsOf(m).centi_metres = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
    .{
        .label = "Speed",
        .unit = "kn",
        .min = 0,
        .max = 500,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(gps(m).centi_knots)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                gpsOf(m).centi_knots = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
    .{
        .label = "Satellites",
        .unit = "",
        .min = 0,
        .max = 24,
        .decimals = 0,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @floatFromInt(gps(m).satellites);
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                gpsOf(m).satellites = @intFromFloat(@round(v));
            }
        }.f,
    },
};

/// Where it is, to a ten-thousandth of a degree.
fn gpsDegrees(comptime i: usize, comptime name: []const u8, comptime limit: f32) Input {
    return .{
        .label = name,
        .unit = "\u{b0}",
        .min = -limit,
        .max = limit,
        .decimals = 4,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(gps(m).micro_degrees[i])) / 1_000_000;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                gpsOf(m).micro_degrees[i] = @intFromFloat(@round(v * 10_000) * 100);
            }
        }.f,
    };
}

fn gps(m: *const Model) *const Gps {
    return switch (m.*) {
        .pa1010d, .neo6m => |*s| s,
        else => unreachable,
    };
}

fn gpsOf(m: *Model) *Gps {
    return switch (m.*) {
        .pa1010d, .neo6m => |*s| s,
        else => unreachable,
    };
}

/// What can be set on a three-axis accelerometer: how hard it is being accelerated, and (on a
/// LIS3DH) how warm it is.
const accel_inputs = [_]Input{
    accelAxis(0), accelAxis(1), accelAxis(2),
    .{
        .label = "Temperature",
        .unit = "\u{b0}C",
        .min = -40,
        .max = 85,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(accel(m).centi_celsius)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                accelOf(m).centi_celsius = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
};

fn accelAxis(comptime axis: usize) Input {
    return .{
        .label = "Acceleration " ++ axis_names[axis],
        .unit = "g",
        .min = -8,
        .max = 8,
        .decimals = 2,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(accel(m).milli_g[axis])) / 1000;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                accelOf(m).milli_g[axis] = @intFromFloat(@round(v * 100) * 10);
            }
        }.f,
    };
}

fn accel(m: *const Model) *const Accel {
    return switch (m.*) {
        .lis3dh, .mma8451 => |*s| s,
        else => unreachable,
    };
}

fn accelOf(m: *Model) *Accel {
    return switch (m.*) {
        .lis3dh, .mma8451 => |*s| s,
        else => unreachable,
    };
}

/// What can be set on an MCP9808: how warm it is.
const mcp9808_inputs = [_]Input{.{
    .label = "Temperature",
    .unit = "\u{b0}C",
    .min = -40,
    .max = 125,
    .decimals = 2,
    .get = struct {
        fn f(m: *const Model) f32 {
            return switch (m.*) {
                .mcp9808 => |*s| @as(f32, @floatFromInt(s.centi_celsius)) / 100,
                else => 0,
            };
        }
    }.f,
    .set = struct {
        fn f(m: *Model, v: f32) void {
            switch (m.*) {
                .mcp9808 => |*s| s.centi_celsius = @intFromFloat(@round(v * 100)),
                else => {},
            }
        }
    }.f,
}};

/// What can be set on an INA current monitor: what it is watching, and (where it has a
/// thermometer) how warm it is.
const ina_inputs = [_]Input{
    .{
        .label = "Bus voltage",
        .unit = "V",
        .min = 0,
        .max = 85,
        .decimals = 2,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(ina(m).milli_volts)) / 1000;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                inaOf(m).milli_volts = @intFromFloat(@round(v * 100) * 10);
            }
        }.f,
    },
    .{
        .label = "Current",
        .unit = "mA",
        .min = -5000,
        .max = 5000,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @floatFromInt(ina(m).milli_amps);
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                inaOf(m).milli_amps = @intFromFloat(@round(v));
            }
        }.f,
    },
    .{
        .label = "Temperature",
        .unit = "\u{b0}C",
        .min = -40,
        .max = 125,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(ina(m).centi_celsius)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                inaOf(m).centi_celsius = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
};

/// The monitor itself, whichever of them it is.
fn ina(m: *const Model) *const Ina {
    return switch (m.*) {
        .ina219, .ina228, .ina237, .ina260 => |*s| s,
        else => unreachable,
    };
}

fn inaOf(m: *Model) *Ina {
    return switch (m.*) {
        .ina219, .ina228, .ina237, .ina260 => |*s| s,
        else => unreachable,
    };
}

/// What can be set on an MPU6050 or an MPU9250: how it is being moved, and how warm it is.
const mpu_inputs = [_]Input{
    mpuAcceleration(0), mpuAcceleration(1), mpuAcceleration(2),
    mpuRotation(0),     mpuRotation(1),     mpuRotation(2),
    .{
        .label = "Temperature",
        .unit = "\u{b0}C",
        .min = -40,
        .max = 85,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(mpu(m).centi_celsius)) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                mpuOf(m).centi_celsius = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    },
};

const axis_names = [3][]const u8{ "X", "Y", "Z" };

fn mpuAcceleration(comptime axis: usize) Input {
    return .{
        .label = "Acceleration " ++ axis_names[axis],
        .unit = "g",
        .min = -16,
        .max = 16,
        .decimals = 2,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(mpu(m).milli_g[axis])) / 1000;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                mpuOf(m).milli_g[axis] = @intFromFloat(@round(v * 100) * 10);
            }
        }.f,
    };
}

fn mpuRotation(comptime axis: usize) Input {
    return .{
        .label = "Rotation " ++ axis_names[axis],
        .unit = "\u{b0}/s",
        .min = -2000,
        .max = 2000,
        .decimals = 1,
        .get = struct {
            fn f(m: *const Model) f32 {
                return @as(f32, @floatFromInt(mpu(m).centi_dps[axis])) / 100;
            }
        }.f,
        .set = struct {
            fn f(m: *Model, v: f32) void {
                mpuOf(m).centi_dps[axis] = @intFromFloat(@round(v * 10) * 10);
            }
        }.f,
    };
}

/// The motion sensor itself, whichever of the two it is.
fn mpu(m: *const Model) *const Mpu {
    return switch (m.*) {
        .mpu6050, .mpu9250 => |*s| s,
        else => unreachable,
    };
}

fn mpuOf(m: *Model) *Mpu {
    return switch (m.*) {
        .mpu6050, .mpu9250 => |*s| s,
        else => unreachable,
    };
}

/// The sensor itself, whichever of the two it is.
fn bosch(m: *const Model) *const Bmp280 {
    return switch (m.*) {
        .bmp280, .bme280 => |*s| s,
        else => unreachable,
    };
}

fn boschOf(m: *Model) *Bmp280 {
    return switch (m.*) {
        .bmp280, .bme280 => |*s| s,
        else => unreachable,
    };
}

/// What a device is called (on the sheet and in its tab): its name, numbered if there is more
/// than one of it.
pub fn label(devices: []const PinDevice, i: usize, buf: []u8) []const u8 {
    const k = devices[i].kind();
    var n: usize = 0;
    var nth: usize = 0;
    for (devices, 0..) |*d, j| {
        if (d.kind() != k) continue;
        n += 1;
        if (j <= i) nth = n;
    }
    if (n == 1) return k.name();
    return std.fmt.bufPrint(buf, "{s} {d}", .{ k.name(), nth }) catch k.name();
}

/// Why `devices` can't all be attached as they are (to `chip`), if they can't: two on an I2C
/// bus at one address, two on an SPI bus with one chip select, two on a UART, or two with a
/// GPIO of their own (or one's own another's chip select).
pub fn clash(chip: Chip, devices: []const PinDevice, buf: []u8) ?[]const u8 {
    for (devices, 0..) |*d, i| for (devices[0..i], 0..) |*o, j| {
        var name_buf: [16]u8 = undefined;
        const name = label(devices, j, &name_buf);
        var pin_buf: [8]u8 = undefined;
        // Their own pins
        for (d.ownLines()) |dl| {
            const pin = d.linePin(chip, dl);
            for (o.ownLines()) |ol| if (o.linePin(chip, ol) == pin) {
                return std.fmt.bufPrint(buf, "{s}'s {s} is {s}", .{ name, o.kind().lineLabel(ol), chip.pinName(pin, &pin_buf) }) catch "";
            };
            if (o.cs == pin) return std.fmt.bufPrint(buf, "{s} is selected by {s}", .{ name, chip.pinName(pin, &pin_buf) }) catch "";
        }
        if (d.cs) |cs| for (o.ownLines()) |ol| if (o.linePin(chip, ol) == cs) {
            return std.fmt.bufPrint(buf, "{s}'s {s} is {s}", .{ name, o.kind().lineLabel(ol), chip.pinName(cs, &pin_buf) }) catch "";
        };

        if (o.bus != d.bus) continue;
        switch (d.bus.bus()) {
            .i2c => if (o.addr != d.addr) continue,
            .spi => if (!std.meta.eql(o.cs, d.cs)) continue,
            .uart => {},
            // Two devices on the GPIOs clash only where they share a pin, which the lines
            // above have looked for already.
            .gpio => continue,
            // Two of the same device would be at the same address on the air.
            .bluetooth => if (o.kind() != d.kind()) continue,
        }
        return switch (d.bus.bus()) {
            .i2c => std.fmt.bufPrint(buf, "{s} is at 0x{x} on {s}", .{ name, o.addr, d.bus.label() }) catch "",
            .spi => if (d.cs) |cs|
                std.fmt.bufPrint(buf, "{s} is selected by {s}", .{ name, chip.pinName(cs, &pin_buf) }) catch ""
            else
                std.fmt.bufPrint(buf, "{s} is on {s}'s chip select", .{ name, d.bus.label() }) catch "",
            .uart => std.fmt.bufPrint(buf, "{s} is on {s}", .{ name, d.bus.label() }) catch "",
            .bluetooth => std.fmt.bufPrint(buf, "{s} is already in range", .{name}) catch "",
            // Handled above: on the GPIOs only a shared pin is a clash.
            .gpio => unreachable,
        };
    };
    return null;
}

const testing = std.testing;

test "a device is read as it is written, on its bus" {
    var buf: [32]u8 = undefined;
    const a = try PinDevice.parse("bmp280@i2c0");
    try testing.expectEqual(BusId.i2c0, a.bus);
    try testing.expectEqual(@as(u7, 0x76), a.addr);
    try testing.expectEqualStrings("bmp280@i2c0", a.format(&buf));
    const b = try PinDevice.parse("bmp280@i2c1/77");
    try testing.expectEqualStrings("bmp280@i2c1/77", b.format(&buf));
    const c = try PinDevice.parse("BMP280@spi1");
    try testing.expectEqualStrings("bmp280@spi1", c.format(&buf));
    const e = try PinDevice.parse("bmp280@spi0,20");
    try testing.expectEqual(@as(?u6, 20), e.cs);
    try testing.expectEqualStrings("bmp280@spi0,20", e.format(&buf));
    try testing.expectError(error.BadDevice, PinDevice.parse("bmp280@i2c0,20"));
    // By a pin of its bus, as the command line has had it
    try testing.expectEqual(BusId.i2c0, (try PinDevice.parse("bmp280@4")).bus);
    try testing.expectEqual(BusId.i2c1, (try PinDevice.parse("bmp280@6/77")).bus);
    try testing.expectEqual(BusId.spi0, (try PinDevice.parse("bmp280@18,17")).bus);
    try testing.expectEqual(@as(?u6, 17), (try PinDevice.parse("bmp280@18,17")).cs);
    try testing.expectEqual(BusId.spi1, (try PinDevice.parse("bmp280@10,9")).bus);
    try testing.expectError(error.UnknownDevice, PinDevice.parse("bme680@i2c0"));
    try testing.expectError(error.BadDevice, PinDevice.parse("bmp280@5"));
    try testing.expectError(error.BadDevice, PinDevice.parse("bmp280@uart0"));
    try testing.expectError(error.BadDevice, PinDevice.parse("bmp280@i2c0/50"));
    try testing.expectError(error.BadDevice, PinDevice.parse("bmp280@spi0/77"));
    // A device's own pins, where they aren't the chip's usual ones
    const e2 = try PinDevice.parse("ssd1680@spi1,dc6,busy7");
    try testing.expectEqual(@as(?u6, 6), e2.lines[@backingInt(Line.dc)]);
    try testing.expectEqual(@as(u6, 7), e2.linePin(.rp2, .busy));
    try testing.expectEqualStrings("ssd1680@spi1,dc6,busy7", e2.format(&buf));
    const e3 = try PinDevice.parse("ssd1680@spi0,20,busy7");
    try testing.expectEqual(@as(u6, 8), e3.linePin(.rp2, .dc));
    try testing.expectEqualStrings("ssd1680@spi0,20,busy7", e3.format(&buf));
    try testing.expectError(error.BadDevice, PinDevice.parse("bmp280@spi0,dc6"));
}

test "devices clash on an I2C address used twice, or an SPI chip select" {
    var buf: [64]u8 = undefined;
    const a: PinDevice = .init(.bmp280, .i2c0, .{});
    try testing.expect(clash(.rp2, &.{ a, .init(.bmp280, .i2c0, .{ .addr = 0x77 }) }, &buf) == null);
    try testing.expect(clash(.rp2, &.{ a, .init(.bmp280, .i2c1, .{}) }, &buf) == null);
    try testing.expectEqualStrings("BMP280 1 is at 0x76 on I2C0", clash(.rp2, &.{ a, a }, &buf).?);
    const s: PinDevice = .init(.bmp280, .spi0, .{});
    try testing.expectEqualStrings("BMP280 1 is on SPI0's chip select", clash(.rp2, &.{ s, s }, &buf).?);
    const g: PinDevice = .init(.bmp280, .spi0, .{ .cs = 20 });
    try testing.expect(clash(.rp2, &.{ s, g, .init(.bmp280, .spi0, .{ .cs = 21 }) }, &buf) == null);
    try testing.expectEqualStrings("BMP280 2 is selected by GP20", clash(.rp2, &.{ s, g, g }, &buf).?);
    try testing.expect(clash(.rp2, &.{ .init(.bmp280, .spi1, .{}), s, a }, &buf) == null);
    // A device's own pins, and another's
    const e: PinDevice = .init(.ssd1680, .spi1, .{});
    try testing.expectEqualStrings("SSD1680 1's DC is GP8", clash(.rp2, &.{ e, e }, &buf).?);
    try testing.expectEqualStrings("SSD1680's BUSY is GPIO24", clash(.bcm283x, &.{ e, .init(.bmp280, .spi0, .{ .cs = 24 }) }, &buf).?);
}

test "a device's inputs set what it measures; powering on keeps them" {
    var d: PinDevice = .init(.bmp280, .i2c0, .{ .addr = 0x77 });
    const temp = Kind.bmp280.inputs()[0];
    temp.set(&d.model, 31.25);
    try testing.expectEqual(@as(i32, 3130), d.model.bmp280.centi_celsius);
    d.model.bmp280.ctrl_meas = 0x27;
    d.powerOn();
    try testing.expectEqual(@as(i32, 3130), d.model.bmp280.centi_celsius);
    try testing.expectEqual(@as(u8, 0), d.model.bmp280.ctrl_meas);
    try testing.expectEqual(@as(u7, 0x77), d.model.bmp280.i2c_addr);
    var out: [4]Output = undefined;
    var text: [64]u8 = undefined;
    try testing.expectEqualStrings("Sleep", d.outputs(&out, &text)[0].value);
    try testing.expectEqualStrings("Nothing", d.outputs(&out, &text)[1].value);
    d.model.bmp280.ctrl_meas = 0x2f; // temperature ×1, pressure ×4, normal
    try testing.expectEqualStrings("Normal", d.outputs(&out, &text)[0].value);
    try testing.expectEqualStrings("Temperature (×1), pressure (×4)", d.outputs(&out, &text)[1].value);
    d.model.bmp280.ctrl_meas = 0xb4 | 1; // temperature ×16, pressure ×16, forced
    try testing.expectEqualStrings("Temperature (×16), pressure (×16)", d.outputs(&out, &text)[1].value);
}

test "devices are named by their kind, numbered if there is more than one" {
    var buf: [16]u8 = undefined;
    const one = [_]PinDevice{.init(.bmp280, .i2c0, .{})};
    try testing.expectEqualStrings("BMP280", label(&one, 0, &buf));
    const two = one ++ [_]PinDevice{.init(.bmp280, .i2c0, .{ .addr = 0x77 })};
    try testing.expectEqualStrings("BMP280 2", label(&two, 1, &buf));
}

test "a Bluetooth device's pairing button gives up after a couple of minutes, and is pressed again" {
    var d: PinDevice = .init(.ble_keyboard, .bluetooth_le, .{});
    const m = &d.model.ble_keyboard;
    // It comes in range with its button held, as one freshly switched on does
    try testing.expect(m.pairing);
    d.powerOn();

    // The window starts when the board first tells it the time, and it is held through it
    d.tick(5_000_000);
    d.tick(5_000_000 + BtDevice.window_us - 1);
    try testing.expect(m.pairing);
    d.tick(5_000_000 + BtDevice.window_us);
    try testing.expect(!m.pairing);
    // Let go of, it stays that way however long it runs
    d.tick(5_000_000 + 10 * BtDevice.window_us);
    try testing.expect(!m.pairing);

    // Its panel is told how long it has left, counted down to the second
    m.hold(true);
    d.tick(100_000_000);
    try testing.expectEqual(@as(u32, 120), m.secondsLeft());
    d.tick(100_000_000 + 90 * std.time.us_per_s);
    try testing.expectEqual(@as(u32, 30), m.secondsLeft());
    var buf: [4]Output = undefined;
    var text: [64]u8 = undefined;
    const out = d.outputs(&buf, &text);
    try testing.expectEqual(@as(usize, 1), out.len);
    try testing.expectEqualStrings("Pairing", out[0].label);
    try testing.expectEqualStrings("Ends in 0:30", out[0].value);
    // Let go of, it has nothing to say: the switch is up
    m.hold(false);
    try testing.expectEqual(@as(usize, 0), d.outputs(&buf, &text).len);
    m.hold(true);
    d.tick(200_000_000);

    // Pressed again, it is held for a window of its own
    m.hold(true);
    d.tick(600_000_000);
    d.tick(600_000_000 + BtDevice.window_us - 1);
    try testing.expect(m.pairing);
    d.tick(600_000_000 + BtDevice.window_us);
    try testing.expect(!m.pairing);

    // (Switched off and on again, it is held from when the board comes up)
    m.hold(true);
    d.tick(900_000_000);
    d.powerOn();
    d.tick(0);
    d.tick(BtDevice.window_us - 1);
    try testing.expect(m.pairing);
    d.tick(BtDevice.window_us);
    try testing.expect(!m.pairing);
}

test "an LED and a servo go on a Raspberry Pi's GPIOs, and a bit-banged protocol does not" {
    var buf: [4]Bus = undefined;

    // What a PWM channel paces goes on either chip
    for ([_]Kind{ .led, .rgb_led, .servo }) |k| {
        try std.testing.expect(k.pwmDriven());
        try std.testing.expect(k.onChip(.bcm283x));
        try std.testing.expect(k.onChip(.rp2));
        try std.testing.expect(std.mem.indexOfScalar(Bus, k.chipBuses(.bcm283x, &buf), .gpio) != null);
    }

    // A protocol the software has to time to the nanosecond, and anything wanting an analogue
    // input, stays on a Pico
    for ([_]Kind{ .ws2812, .apa102, .dht, .ds18b20, .ir_receiver, .joystick, .microphone, .seven_segment, .dvi, .hub75 }) |k| {
        try std.testing.expect(!k.pwmDriven());
        try std.testing.expect(!k.onChip(.bcm283x));
        try std.testing.expect(k.onChip(.rp2));
        try std.testing.expectEqual(@as(usize, 0), k.chipBuses(.bcm283x, &buf).len);
    }

    // One with a bus of its own is on either chip, the GPIOs being a Pico's alone for it
    try std.testing.expect(Kind.bmp280.onChip(.bcm283x));
    try std.testing.expect(std.mem.indexOfScalar(Bus, Kind.bmp280.chipBuses(.bcm283x, &buf), .gpio) == null);
    try std.testing.expect(std.mem.indexOfScalar(Bus, Kind.bmp280.chipBuses(.rp2, &buf), .gpio) != null);

    // A Pi wires an LED to GPIO18, which is PWM0's at ALT5: hardware PWM without rewiring it
    try std.testing.expectEqual(@as(u6, 18), Kind.led.defaultLine(.bcm283x, .data));
    try std.testing.expectEqual(@as(u6, 18), Kind.servo.defaultLine(.bcm283x, .data));
}
