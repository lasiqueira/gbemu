"""Builds the tiny headless regression ROMs for the correctness fixes.

Each ROM prints "Passed" or "Failed: <reason>" over the serial port, which is what
`gbemu --headless` looks for. Run: python tests/roms/make_test_roms.py
"""
from pathlib import Path

OUT_DIR = Path(__file__).parent


class Rom:
    """A 32 KiB ROM-only cartridge with a minimal assembler: raw bytes plus labels."""

    CODE_START = 0x150

    def __init__(self, cgb_flag=0x00):
        self.data = bytearray(0x8000)
        self.data[0x100:0x104] = bytes([0x00, 0xC3, self.CODE_START & 0xFF, self.CODE_START >> 8])  # nop; jp start
        self.data[0x143] = cgb_flag
        self.pc = self.CODE_START
        self.labels = {}
        self.fixups = []  # (offset, label, kind) with kind "abs16" or "rel8"
        self.strings = []

    def emit(self, *values):
        for v in values:
            self.data[self.pc] = v
            self.pc += 1

    def label(self, name):
        self.labels[name] = self.pc

    def abs16(self, opcode, label):  # ld hl,label / call label / jp label
        self.emit(opcode)
        self.fixups.append((self.pc, label, "abs16"))
        self.emit(0, 0)

    def rel8(self, opcode, label):  # jr / jr cc
        self.emit(opcode)
        self.fixups.append((self.pc, label, "rel8"))
        self.emit(0)

    def string(self, name, text):
        self.strings.append((name, text.encode() + b"\n\0"))

    def finish_with_verdict(self, fail_message):
        """Appends the pass/fail tails and the serial print routine. Code jumps to 'fail' on error."""
        self.abs16(0x21, "pass_text"); self.abs16(0xCD, "print"); self.label("hang"); self.rel8(0x18, "hang")
        self.label("fail")
        self.abs16(0x21, "fail_text"); self.abs16(0xCD, "print"); self.rel8(0x18, "hang")
        # print: ld a,(hl+) / or a / ret z / ldh (SB),a / ld a,$81 / ldh (SC),a / jr print
        self.label("print")
        self.emit(0x2A, 0xB7, 0xC8, 0xE0, 0x01, 0x3E, 0x81, 0xE0, 0x02)
        self.rel8(0x18, "print")
        self.string("pass_text", "Passed")
        self.string("fail_text", "Failed: " + fail_message)
        for name, raw in self.strings:
            self.label(name)
            self.emit(*raw)
        for offset, name, kind in self.fixups:
            target = self.labels[name]
            if kind == "abs16":
                self.data[offset:offset + 2] = target.to_bytes(2, "little")
            else:
                delta = target - (offset + 1)
                assert -128 <= delta <= 127, name
                self.data[offset] = delta & 0xFF

    def save(self, filename):
        (OUT_DIR / filename).write_bytes(self.data)


def ei_delay():
    # EI; DI with a timer interrupt already pending: hardware never services it.
    rom = Rom()
    rom.data[0x50:0x53] = bytes([0x06, 0x01, 0xC9])          # timer vector: ld b,1; ret
    rom.emit(0xF3, 0x06, 0x00)                               # di; ld b,0
    rom.emit(0x3E, 0x04, 0xE0, 0xFF, 0x3E, 0x04, 0xE0, 0x0F)  # IE = IF = timer
    rom.emit(0xFB, 0xF3)                                     # ei; di
    rom.emit(0x78, 0xB7)                                     # ld a,b; or a
    rom.rel8(0x20, "fail")                                   # jr nz,fail
    rom.finish_with_verdict("interrupt taken between EI and DI")
    rom.save("ei_delay.gb")


def joyp_select():
    # JOYP bits 4-5 read back exactly as written.
    rom = Rom()
    for select in (0x20, 0x10, 0x30, 0x00):
        rom.emit(0x3E, select, 0xE0, 0x00)  # ld a,select; ldh (P1),a
        rom.emit(0xF0, 0x00, 0xE6, 0x30)    # ldh a,(P1); and $30
        rom.emit(0xFE, select)              # cp select
        rom.rel8(0x20, "fail")
    rom.finish_with_verdict("JOYP select bits don't read back as written")
    rom.save("joyp_select.gb")


def stat_lcd_off():
    # Turn the LCD off during mode 3; STAT must then report mode 0.
    rom = Rom()
    rom.label("wait_mode3")
    rom.emit(0xF0, 0x41, 0xE6, 0x03, 0xFE, 0x03)  # ldh a,(STAT); and 3; cp 3
    rom.rel8(0x20, "wait_mode3")
    rom.emit(0xAF, 0xE0, 0x40)                    # xor a; ldh (LCDC),a
    rom.emit(0x00, 0x00, 0x00, 0x00)              # let the PPU see it
    rom.emit(0xF0, 0x41, 0xE6, 0x03)              # ldh a,(STAT); and 3
    rom.rel8(0x20, "fail")
    rom.finish_with_verdict("STAT mode bits not 0 with the LCD off")
    rom.save("stat_lcd_off.gb")


def compat_cgb_regs_locked():
    # A DMG cartridge on CGB hardware (run with --model=cgb). Pan Docs, non-CGB mode:
    # BGPI, OBPI and OPRI read $FF; BGPD/OBPD still work, but without auto-increment.
    rom = Rom(cgb_flag=0x00)
    for reg in (0x68, 0x6A, 0x6C):
        rom.emit(0xF0, reg, 0xFE, 0xFF)          # ldh a,(reg); cp $FF
        rom.rel8(0x20, "fail")
    for index_reg, data_reg in ((0x68, 0x69), (0x6A, 0x6B)):
        rom.emit(0x3E, 0x80, 0xE0, index_reg)    # index 0, auto-increment requested
        rom.emit(0x3E, 0x12, 0xE0, data_reg)     # write $12
        rom.emit(0x3E, 0x34, 0xE0, data_reg)     # write $34: lands on byte 0 again if no increment
        rom.emit(0x3E, 0x00, 0xE0, index_reg)    # index 0
        rom.emit(0xF0, data_reg, 0xFE, 0x34)     # ldh a,(data); cp $34
        rom.rel8(0x20, "fail")
    rom.finish_with_verdict("CGB palette/priority registers wrong for a DMG cartridge")
    rom.save("compat_cgb_regs_locked.gb")


if __name__ == "__main__":
    ei_delay()
    joyp_select()
    stat_lcd_off()
    compat_cgb_regs_locked()
    print(f"Wrote test ROMs to {OUT_DIR}")
