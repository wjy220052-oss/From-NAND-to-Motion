"""Reference model of the OLED text console MMIO (spec/oled_mmio.json), used by the
emulator-based tests and simulations. The RTL (rtl/v11/oled_console.v) implements the same rules.

  0x6020 POS    write row*32 + col (row = bits 7..5 & 7, col = bits 4..0)
  0x6021 CHR    write one character (low 7 bits); 10 = new line (next row, col 0; row 7 -> row 0)
  0x6022 CLEAR  write anything: all cells blank, cursor (0, 0)
  0x6023 ROWCLR write r: row r & 7 blank, cursor (r, 0)
  0x6024 CHR2   write lo | hi << 8: CHR(lo), then CHR(hi) if hi != 0
Characters written at col >= 21 are dropped (clipped) until the cursor moves.
"""
ROWS, COLS = 8, 21
BASE = 0x6020
POS, CHR, CLEAR, ROWCLR, CHR2 = range(BASE, BASE + 5)


class OledText:
    def __init__(self):
        self.cells = [[32] * COLS for _ in range(ROWS)]
        self.row = self.col = 0
        self.writes = 0

    def _chr(self, c):
        c &= 0x7F
        if c == 10:
            self.row, self.col = (self.row + 1) % ROWS, 0
            return
        if self.col < COLS:
            self.cells[self.row][self.col] = c if c >= 32 else 32
            self.col += 1

    def write(self, addr, v):
        """Returns True if addr belongs to the display."""
        v &= 0xFFFF
        if addr == POS:
            self.row, self.col = (v >> 5) & 7, v & 31
        elif addr == CHR:
            self._chr(v)
        elif addr == CLEAR:
            self.cells = [[32] * COLS for _ in range(ROWS)]
            self.row = self.col = 0
        elif addr == ROWCLR:
            r = v & 7
            self.cells[r] = [32] * COLS
            self.row, self.col = r, 0
        elif addr == CHR2:
            self._chr(v & 0xFF)
            if (v >> 8) & 0x7F:
                self._chr(v >> 8)
        else:
            return False
        self.writes += 1
        return True

    def lines(self):
        return ["".join(chr(c) for c in r).rstrip() for r in self.cells]

    def render(self):
        return "\n".join(f"{i}|{l}" for i, l in enumerate(self.lines()))
