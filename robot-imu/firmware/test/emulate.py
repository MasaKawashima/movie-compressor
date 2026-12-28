"""Runs the real robot_imu.elf on an emulated Cortex-M4 with 16 register-level sensor models.

  pip install unicorn numpy && python3 firmware/test/emulate.py build-fw/robot_imu.elf

Not modelled: USB host, interrupt timing, analogue behaviour, and whether the real sensors
lock to the reference exactly as assumed here.
"""
import math
import struct
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from unicorn import UC_ARCH_ARM, UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, UC_MODE_MCLASS, UC_MODE_THUMB, Uc
from unicorn.arm_const import UC_ARM_REG_CPSR, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4

ELF = sys.argv[1] if len(sys.argv) > 1 else 'build-fw/robot_imu.elf'
FLASH, SETTINGS, SYSMEM = 0x08000000, 0x0801F800, 0x1FFF0000
RCC, FLASHR, GPIOA, GPIOB = 0x40021000, 0x40022000, 0x48000000, 0x48000400
SPI = {0x40013000: 0, 0x40003800: 8}
TIM1, TIM2, USART2, FDCAN, CANRAM, BKP0R = 0x40012C00, 0x40000000, 0x40004400, 0x40006400, 0x4000A400, 0x40002500
CS = [('A', 4), ('B', 0), ('B', 1), ('B', 2), ('B', 10), ('B', 11), ('B', 12), ('A', 15)]
PERIOD = 1250  # us: 800 Hz
OPTR_FACTORY = 0xFFEFF8AA
G = 9.80665


class Sensor:
    def __init__(self, board, index):
        self.board, self.i, self.alive = board, index, True
        rng = np.random.default_rng(index)
        self.bias = rng.uniform(-1, 1, 3)  # deg/s
        self.rng, self.sign = rng, np.array([1, 1, 1] if index < 8 else [1, -1, -1])
        self.clock = 1 + rng.uniform(-0.004, 0.004)
        self.reset()
        self.reg[0x03] = 0
        self.select()

    def reset(self):
        keep = getattr(self, 'reg', bytearray(256))[0x03]
        self.reg = bytearray(256)
        self.reg[0x03], self.reg[0x0F], self.reg[0x12] = keep, 0x70, 0x44
        self.read_at = -1

    def select(self):
        self.addr = None

    def mode(self):
        c1, c2 = self.reg[0x10], self.reg[0x11]
        return c1 >> 4 if c1 == c2 and c1 & 15 else None

    def sample_no(self):
        b = self.board
        if self.mode() == 3:
            return int(b.t // PERIOD) if b.reference() and b.lock and self.reg[0x06] == 64 else -1
        return int(b.t * self.clock // PERIOD) if self.mode() == 1 else -1

    def ready(self):
        return self.alive and self.sample_no() > self.read_at and self.reg[0x0D] & 2

    def latch(self):
        assert self.reg[0x62] == 2 and self.reg[0x11] & 15 == 9, 'not the 800 Hz rate'
        rate, acc = self.board.motion(self.board.t * 1e-6)
        assert self.reg[0x15] == 4 and self.reg[0x17] == 3, 'full scale not configured'
        gyro = (np.array(rate) * self.sign + self.bias + self.rng.normal(0, 0.06, 3)) / 0.070
        acc = (np.array(acc) * self.sign + self.rng.normal(0, 0.002, 3)) / 0.488e-3
        v = np.clip(np.round(np.concatenate([[256 * 5], gyro, acc])), -32768, 32767)
        self.reg[0x20:0x2E] = struct.pack('<7h', *(int(x) for x in v))
        self.read_at = self.sample_no()

    def byte(self, tx):
        if not self.alive:
            return 0
        if self.addr is None:
            self.addr, self.writing = tx & 0x7F, not tx & 0x80
            if not self.writing and self.addr <= 0x22 <= self.addr + 14 and self.sample_no() >= 0:
                self.latch()
            return 0
        a, self.addr = self.addr, self.addr + 1
        if not self.writing:
            return self.reg[a]
        if a == 0x12 and tx & 1:
            self.reset()
        else:
            if a in (0x10, 0x11) and tx & 15:
                assert self.reg[a] & 15 == 0, 'mode changed outside power-down'
            assert a not in (0x06, 0x62) or not (self.reg[0x10] | self.reg[0x11]) & 15, 'rate set outside power-down'
            self.reg[a] = tx
        return 0


class Board:
    """`persist` survives resets: flash settings page, option bytes, backup register."""

    def __init__(self, persist=None, lock=True, dead=(), motion=None):
        self.persist = persist if persist is not None else {'optr': OPTR_FACTORY & ~(1 << 26), 'bkp': 0, 'page': b'\xff' * 2048}
        self.t, self.lock, self.stop, self.event = 0.0, lock, 0, None
        self.motion = motion or (lambda t: ((0, 0, 0), (0, 0, 1)))
        self.imu = [Sensor(self, i) for i in range(16)]
        for i in dead:
            self.imu[i].alive = False
        self.fifo, self.cs = {0: [], 8: []}, {(p, n): 1 for p, n in CS}
        self.uart, self.can, self.can_rx, self.rx, self.button = bytearray(), [], [], [], False
        self.led = 0
        syms = subprocess.run(['arm-none-eabi-nm', ELF], capture_output=True, text=True, check=True).stdout
        self.sym = {ln.split()[2]: int(ln.split()[0], 16) for ln in syms.splitlines() if len(ln.split()) == 3}
        with open(ELF.replace('.elf', '.bin'), 'rb') as f:
            image = f.read()
        u = self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        u.mem_map(FLASH, 0x20000), u.mem_write(FLASH, image), u.mem_write(SETTINGS, self.persist['page'])
        for base, size in ((0x20000000, 0x8000), (0x40000000, 0x30000), (0x48000000, 0x2000), (SYSMEM, 0x8000), (0xE0000000, 0x10000)):
            u.mem_map(base, size)
        self.w32(SYSMEM, 0x20001000), self.w32(SYSMEM + 4, SYSMEM + 0x101)
        u.mem_write(SYSMEM + 0x100, b'\xfe\xe7')  # "bootloader": b .
        self.w32(RCC, 0x500), self.w32(RCC + 8, 5)  # reset values, running on HSI16
        self.w32(FLASHR + 0x14, 0xC0000000), self.w32(FLASHR + 0x20, self.persist['optr']), self.w32(BKP0R, self.persist['bkp'])
        self.w32(FDCAN + 0x18, 1)
        for lo, hi, fn in ((TIM2 + 0x24, TIM2 + 0x24, self.r_time), (GPIOA + 0x10, GPIOA + 0x10, self.r_gpioa),
                           (GPIOB + 0x10, GPIOB + 0x10, self.r_gpiob), (RCC, RCC + 0x98, self.r_rcc),
                           (USART2 + 0x1C, USART2 + 0x24, self.r_uart), (FDCAN + 0x90, FDCAN + 0x90, self.r_canrx)):
            u.hook_add(UC_HOOK_MEM_READ, fn, None, lo, hi)
        for lo, hi, fn in ((GPIOA + 0x18, GPIOA + 0x18, self.w_bsrr), (GPIOB + 0x18, GPIOB + 0x18, self.w_bsrr),
                           (USART2 + 0x28, USART2 + 0x28, self.w_uart), (FDCAN + 0x94, FDCAN + 0x94, self.w_canack),
                           (FDCAN + 0xCC, FDCAN + 0xCC, self.w_can), (FLASHR + 0x14, FLASHR + 0x14, self.w_flash),
                           (0xE000ED0C, 0xE000ED0C, self.w_reset)):
            u.hook_add(UC_HOOK_MEM_WRITE, fn, None, lo, hi)
        for base in SPI:
            u.hook_add(UC_HOOK_MEM_READ, self.r_spi, base, base + 8, base + 0xF)
            u.hook_add(UC_HOOK_MEM_WRITE, self.w_spi, base, base + 0xC, base + 0xF)
        sp, self.pc = struct.unpack('<2I', image[:8])
        u.reg_write(UC_ARM_REG_SP, sp)

    def r32(self, a): return struct.unpack('<I', self.u.mem_read(a, 4))[0]
    def w32(self, a, v): self.u.mem_write(a, struct.pack('<I', v & 0xFFFFFFFF))

    # ---- peripherals ----
    def r_time(self, u, *_):
        self.t += 3
        self.w32(TIM2 + 0x24, int(self.t))
        if self.t >= self.stop:
            u.emu_stop()

    def reference(self):  # 12.5 Hz on PA8?
        r = self.r32
        driven = r(GPIOA) >> 16 & 3 == 2 and r(GPIOA + 0x24) & 15 == 6 and r(TIM1) & 1 and r(TIM1 + 0x44) >> 15 & 1
        if not driven:
            return False
        hz = 160e6 / (r(TIM1 + 0x28) + 1) / (r(TIM1 + 0x2C) + 1)
        assert abs(hz - 12.5) < 1e-6, hz
        return True

    def check_contention(self):
        if self.r32(GPIOA) >> 16 & 3 in (1, 2):
            assert all(s.mode() == 3 for s in self.imu if s.alive), 'IMU_SYNC driven against an INT2 output'

    def r_gpioa(self, *_): self.w32(GPIOA + 0x10, 0)
    def r_gpiob(self, *_):
        self.check_contention()
        self.w32(GPIOB + 0x10, (0 if self.button else 1 << 5) | (1 << 7 if self.imu[0].ready() else 0))

    def r_rcc(self, u, access, addr, *_):
        if addr == RCC:
            v = self.r32(RCC) & ~(1 << 17 | 1 << 25)
            self.w32(RCC, v | (v >> 16 & 1) << 17 | (v >> 24 & 1) << 25)
        elif addr == RCC + 8:
            v = self.r32(addr)
            self.w32(addr, v & ~12 | (v & 3) << 2)
        elif addr == RCC + 0x98:
            v = self.r32(addr)
            self.w32(addr, v & ~2 | (v & 1) << 1)

    def w_bsrr(self, u, access, addr, size, value, _):
        port = 'A' if addr < GPIOB else 'B'
        for n in range(16):
            if value >> n & 0x10001:
                high = value >> n & 1
                if (port, n) in self.cs:
                    self.cs[port, n] = high
                    if not high:
                        [s.select() for s in self.imu]
                elif port == 'A' and n < 2:
                    self.led = self.led & ~(1 << n) | high << n

    def w_spi(self, u, access, addr, size, value, base):
        if addr != base + 0xC:
            return
        assert size == 1, 'SPI data register must be accessed as a byte'
        low = [i for i, c in enumerate(CS) if not self.cs[c]]
        assert len(low) == 1, f'chip selects low: {low}'
        self.t += 0.4  # 8 bits at 10 MHz, two buses in parallel
        assert len(self.fifo[SPI[base]]) < 4, 'SPI overrun'
        self.fifo[SPI[base]].append(self.imu[low[0] + SPI[base]].byte(value & 0xFF))

    def r_spi(self, u, access, addr, size, value, base):
        q = self.fifo[SPI[base]]
        if addr == base + 8:
            self.w32(addr, 2 | bool(q))
        else:
            u.mem_write(addr, bytes([q.pop(0)]))

    def r_uart(self, u, access, addr, *_):
        if addr == USART2 + 0x1C:
            self.w32(addr, 0x80 | (0x20 if self.rx else 0))
        elif addr == USART2 + 0x24:
            self.w32(addr, self.rx.pop(0))

    def w_uart(self, u, access, addr, size, value, _): self.uart.append(value & 0xFF)

    def w_can(self, u, access, addr, size, value, _):
        e = struct.unpack('<4I', u.mem_read(CANRAM + 0x278, 16))
        assert value == 1 and not self.r32(FDCAN + 0x18) & 1
        self.can.append((self.t, e[0] >> 18, bytes(u.mem_read(CANRAM + 0x278 + 8, e[1] >> 16 & 15))))

    def r_canrx(self, *_):
        if self.can_rx:
            ident, data = self.can_rx[0]
            f = self.r32(CANRAM)  # acceptance filter
            assert f >> 30 == 2 and f >> 27 & 7 == 1 and f & 0x7FF == 0x7FF
            if f >> 16 & 0x7FF != ident:
                self.can_rx.pop(0)
            else:
                self.u.mem_write(CANRAM + 0xB0, struct.pack('<2I8s', ident << 18, len(data) << 16, data))
        self.w32(FDCAN + 0x90, 1 if self.can_rx else 0)

    def w_canack(self, *_): self.can_rx.pop(0)

    def w_flash(self, u, access, addr, size, value, _):
        if value & 1 << 16:  # erase
            assert value >> 3 & 0x7F == 63 and value & 2
            u.mem_write(SETTINGS, b'\xff' * 2048)
        if value & 1 << 27:
            self.reset('option bytes')
        if value & 1 << 31:
            self.persist['page'] = bytes(u.mem_read(SETTINGS, 2048))

    def w_reset(self, u, access, addr, size, value, _):
        if value & 4:
            self.reset('reset')

    def reset(self, why):
        self.event = why
        self.persist.update(optr=self.r32(FLASHR + 0x20), bkp=self.r32(BKP0R))
        self.u.emu_stop()

    # ---- running ----
    def run(self, seconds):
        self.stop = self.t + seconds * 1e6
        while self.t < self.stop and not self.event:
            self.u.emu_start(self.pc | 1, 0xFFFFFFFE, count=0)
            self.pc = self.u.reg_read(UC_ARM_REG_PC)

    def type(self, text):  # deliver through the USART2 interrupt handler
        self.uart.clear()
        for c in text.encode():
            self.rx.append(c)
            ctx, stop, self.stop = self.u.context_save(), self.stop, 1e18
            self.u.reg_write(UC_ARM_REG_SP, self.u.reg_read(UC_ARM_REG_SP) - 256 & ~7)
            self.u.reg_write(UC_ARM_REG_LR, SYSMEM + 0x201)
            self.u.emu_start(self.sym['USART2_IRQHandler'] | 1, SYSMEM + 0x200)
            self.u.context_restore(ctx)
            self.stop = stop
        self.run(0.02)
        return self.uart.decode('latin1')


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = (c << 1 ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c


def frames(stream):
    out = []
    for f in bytes(stream).split(b'\0'):
        d, i = b'', 0
        while i < len(f):
            d += f[i + 1:i + f[i]] + b'\0'
            i += f[i]
        if len(d) == 35 and crc16(d[:32]) == struct.unpack('<H', d[32:34])[0]:
            out.append(d[:32])
    return out


def parse(p):
    rx, ry, rz = struct.unpack('<3h', p[8:14])
    return dict(q=np.array(struct.unpack('<4h', p[:8])), rate=(rx, ry, rz), yaw=struct.unpack('<i', p[24:28])[0] * 1e-4,
                status=p[30], seq=p[31])


# ---- scenarios ----
def spin(t):  # still, then 90 deg/s for 1 s
    return ((0, 0, 90 if 3.2 <= t < 4.2 else 0), (0, 0, 1))


def normal():
    b = Board(motion=spin)
    b.run(3.1)
    assert not b.event and b.led & 2 == 0 and b.led & 1, f'event {b.event}, leds {b.led}'
    b.uart.clear(), b.can.clear()
    b.run(1.5)
    f = [parse(x) for x in frames(b.uart)]
    assert 298 <= len(f) <= 302, f'{len(f)} frames in 1.5 s'
    assert all((q['seq'] - p['seq']) % 256 == 1 for p, q in zip(f, f[1:])), 'dropped frames'
    ids = [c[1] for c in b.can]
    assert ids[:4] == [0x150, 0x151, 0x152, 0x153] and len(ids) == 4 * len(f), (ids[:8], len(ids))
    can_yaw = struct.unpack('<i', b.can[-1][2][:4])[0] * 1e-4
    assert can_yaw == f[-1]['yaw'] and f[-1]['status'] & 5 == 1
    err = f[-1]['yaw'] - f[0]['yaw'] - 90
    assert abs(err) < 0.1, err
    info = b.type('info\r')
    assert 'sensors 16/16 sync' in info and 'missed 0 ' in info and 'oooooooo oooooooo' in info, info
    n = len(b.uart)
    b.run(0.1)
    assert len(b.uart) == n and 'ok' not in info
    b.can_rx.append((0x158, struct.pack('<Bi', 1, 450000)))
    b.can_rx.append((0x100, struct.pack('<Bi', 1, 0)))
    b.type('run\r')
    b.run(0.05)
    yaw = parse(frames(b.uart)[-1])['yaw']
    assert abs(yaw - 45) < 0.05, yaw
    return f'16 sensors locked, 200 Hz UART = CAN, 90 deg turn error {err:+.3f} deg\n' + info


def turns_calibration():
    b = Board(motion=lambda t: ((0, 0, 1809 if 3.3 <= t < 5.3 else 0), (0, 0, 1)))  # 1800 deg/s, reads 0.5 % high
    b.run(3.2)
    b.type('zero\r')
    b.run(2.2)
    out = b.type('turns 10\r')
    assert 'ppm' in out and abs(int(out.split()[1]) - 995025) < 150, out
    return out.strip() + ' (0.5 % error, 10 turns)'


def settings_saved():
    b = Board()
    b.run(0.9)
    assert 'error' in b.type('turns 1\r') and 'error' in b.type('rate 333\r')
    b.type('rate 100\r'), b.type('id 200\r'), b.type('save\r')
    p = b.persist
    b2 = Board(persist=p)
    b2.run(1.2)
    info = b2.type('info\r')
    assert 'id 0x200 rate 100' in info, info
    b2.can.clear()
    b2.run(0.5)
    assert {c[1] for c in b2.can} == {0x200, 0x201, 0x202, 0x203} and 196 <= len(b2.can) <= 204, len(b2.can)
    corrupt = dict(p, page=bytes([p['page'][0], p['page'][1], p['page'][2], p['page'][3], 9]) + p['page'][5:])
    b3 = Board(persist=corrupt)
    b3.run(1.0)
    assert 'id 0x150 rate 200' in b3.type('info\r')
    return 'rate and CAN ID kept over reset; corrupted page ignored'


def missing_sensors():
    b = Board(dead=(3, 12))
    b.run(3.1)
    info = b.type('info\r')
    assert 'sensors 14/16 sync' in info and 'oooxoooo ooooxooo' in info and 'calibrated yaw' in info, info
    assert b.led & 2
    b.type('run\r')
    b.run(0.1)
    assert parse(frames(b.uart)[-1])['status'] == 7
    return 'U13 and U24 missing: reported by name, ERR on, still running'


def main_board_only():  # before the sensor board is attached
    b = Board(dead=range(8, 16), motion=spin)
    b.run(3.1)
    b.uart.clear()
    b.run(1.5)
    f = [parse(x) for x in frames(b.uart)]
    err = f[-1]['yaw'] - f[0]['yaw'] - 90
    assert len(f) > 290 and abs(err) < 0.1, (len(f), err)
    info = b.type('info\r')
    assert 'sensors 8/16 sync' in info and 'oooooooo xxxxxxxx' in info, info
    return f'8 of 16 sensors, 90 deg turn error {err:+.3f} deg'


def data_ready_dies():
    b = Board(motion=lambda t: ((0, 0, 30 if t >= 3.1 else 0), (0, 0, 1)))
    b.run(3.1)
    b.type('zero\r'), b.type('run\r')
    b.run(0.5)
    b.imu[0].alive = False
    b.can.clear()
    b.run(1.0)
    y = [(t, struct.unpack('<i', d[:4])[0] * 1e-4) for t, i, d in b.can if i == 0x153]
    rate = (y[-1][1] - y[0][1]) / (y[-1][0] - y[0][0]) * 1e6
    info = b.type('info\r')
    assert abs(rate - 30) < 0.2 and '15/16 FREE' in info, (rate, info)
    return f'U10 dies while turning at 30 deg/s: measured {rate:.2f} deg/s\n' + info


def no_lock():
    b = Board(lock=False)
    b.run(3.4)
    info = b.type('info\r')
    assert 'sensors 16/16 FREE-RUNNING 800Hz' in info and 'calibrated yaw' in info, info
    assert not b.reference() and b.led & 2
    return 'sensors ignore the reference: falls back to free-running, IMU_SYNC released'


def boot():
    p = {'optr': OPTR_FACTORY, 'bkp': 0, 'page': b'\xff' * 2048}
    b = Board(persist=p)
    b.run(0.01)
    assert b.event == 'option bytes' and p['optr'] == OPTR_FACTORY & ~(1 << 26), (b.event, hex(p['optr']))
    b = Board(persist=p)
    b.run(0.9)
    assert b.event is None
    b.type('dfu\r')
    b.run(0.2)
    assert b.event == 'reset' and p['bkp'] == 0xB007F1A5, b.event
    b = Board(persist=p)
    b.u.emu_start(b.pc | 1, SYSMEM + 0x100, count=100000)
    assert b.u.reg_read(UC_ARM_REG_PC) == SYSMEM + 0x100 and b.r32(BKP0R) == 0
    p['bkp'] = 0
    b = Board(persist=p)
    b.button = True
    b.run(0.1)
    assert b.event == 'reset' and p['bkp'] == 0xB007F1A5
    return 'option bytes set once; "dfu" and the button enter the ROM bootloader'


SCENARIOS = [normal, turns_calibration, settings_saved, missing_sensors, main_board_only, data_ready_dies, no_lock, boot]


def attempt(f):
    try:
        return True, f()
    except Exception as e:  # noqa: BLE001
        import traceback
        return False, traceback.format_exc(limit=-3)


if __name__ == '__main__':
    with ProcessPoolExecutor() as pool:
        results = list(pool.map(attempt, SCENARIOS))
    for f, (ok, text) in zip(SCENARIOS, results):
        print('PASS' if ok else 'FAIL', f.__name__, '-', text.strip())
    sys.exit(not all(ok for ok, _ in results))
