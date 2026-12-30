"""Data taken from provisional ORC-CTRL-COMP breakout cape hardware I/O: watchdog/arming GPIO (P8) and PCA9685 I2C2 servos."""

import fcntl
import os
from pathlib import Path
import sys
import time
from typing import Optional

I2C_SLAVE = 0x0703  # Linux ioctl request code for setting 7-bit I2C slave address


class CapeSafetyIO:
    """Drives P8.23 20 Hz window-watchdog heartbeat, P8.16 SW_DISARM#, and reads P8.27 ARMED_MON."""

    def __init__(
        self, mock: bool = True, heartbeat_hz: float = 20.0,
        heartbeat_pin: str = 'P8_23', disarm_pin: str = 'P8_16', armed_pin: str = 'P8_27',
    ):
        self.mock = bool(mock)
        self.pins = {'hb': str(heartbeat_pin), 'disarm': str(disarm_pin), 'armed': str(armed_pin)}  # Linux GPIO line names
        self.hb_half_period_s = 0.5 / max(1.0, float(heartbeat_hz))  # 0.025 s/edge = true 20 Hz square wave
        self._last_hb_s, self.hb_state, self.hb_toggles = -1e9, 0, 0  # last edge time, output level, edge count
        self.disarm_n: int = 0  # SW_DISARM# active-low: 1=permit, 0=software disarm (fail-safe boot)
        self.mock_hw_armed: bool = True  # overrideable in tests to simulate physical ARM switch state
        self._gpiod_lines = {}
        if not self.mock:
            self._init_gpiod()

    def _init_gpiod(self) -> None:
        """Bind BeagleBone AI-64 cape lines via libgpiod; logs and fails closed if unavailable."""
        try:
            import gpiod
            for key, is_out in (('hb', True), ('disarm', True), ('armed', False)):
                label = self.pins[key]
                line = gpiod.find_line(label)
                if line is None:
                    print(f'[cape_io] warning: GPIO line {label} not found; failing safe (disarmed)', file=sys.stderr)
                    continue
                req = gpiod.LINE_REQ_DIR_OUT if is_out else gpiod.LINE_REQ_DIR_IN
                line.request(consumer='arm_hw_daemon', type=req, default_vals=[0])  # start disarmed until first tick.
                self._gpiod_lines[key] = line
        except Exception as exc:
            print(f'[cape_io] warning: libgpiod init failed ({exc}); failing safe (disarmed)', file=sys.stderr)
            self._gpiod_lines = {}

    def tick(self, now_s: float, sw_disarm: bool) -> bool:
        """Emit 20 Hz P8.23 heartbeat, drive P8.16 SW_DISARM#, and return P8.27 ARMED_MON state."""
        if (now_s - self._last_hb_s) >= self.hb_half_period_s:
            self.hb_state, self.hb_toggles, self._last_hb_s = 1 - self.hb_state, self.hb_toggles + 1, now_s
            if 'hb' in self._gpiod_lines:
                self._gpiod_lines['hb'].set_value(self.hb_state)
        self.disarm_n = 0 if sw_disarm else 1
        if 'disarm' in self._gpiod_lines:
            self._gpiod_lines['disarm'].set_value(self.disarm_n)
        if 'armed' in self._gpiod_lines:
            return bool(self._gpiod_lines['armed'].get_value())
        return bool(self.mock_hw_armed) if self.mock else False  # fail closed on hardware when ARMED_MON is unbound

    def close(self) -> None:
        if 'disarm' in self._gpiod_lines:
            try:
                self._gpiod_lines['disarm'].set_value(0)  # assert active-low SW_DISARM# on shutdown
            except Exception:
                pass
        for line in self._gpiod_lines.values():
            try:
                line.release()
            except Exception:
                pass
        self._gpiod_lines.clear()


class Pca9685Servo:
    """Zero-dependency Linux i2c-dev driver for U12 PCA9685 servo controller on P9 I2C2 (0x40)."""

    def __init__(self, bus_num: int = 2, addr: int = 0x40, freq_hz: float = 50.0, mock: bool = True):
        self.freq_hz, self.last_ticks, self._fd = float(freq_hz), {}, None  # channel -> last 12-bit off-tick count
        dev = Path(f'/dev/i2c-{int(bus_num)}')
        if (not mock) and dev.exists():
            try:
                self._fd = os.open(str(dev), os.O_RDWR)
                fcntl.ioctl(self._fd, I2C_SLAVE, int(addr))
                prescale = int(round(25_000_000.0 / (4096.0 * self.freq_hz) - 1.0))
                os.write(self._fd, bytes([0x00, 0x10]))      # MODE1 sleep to set prescaler
                os.write(self._fd, bytes([0xFE, prescale]))  # PRE_SCALE register (~121 for 50 Hz)
                os.write(self._fd, bytes([0x00, 0x20]))      # MODE1 auto-increment + wake
                time.sleep(0.005)                            # >= 500 us oscillator stabilization (datasheet)
                os.write(self._fd, bytes([0x00, 0xA0]))      # MODE1 RESTART + auto-increment
                os.write(self._fd, bytes([0x01, 0x04]))      # MODE2 OUTDRV totem-pole drive
            except OSError as exc:
                print(f'[cape_io] warning: PCA9685 init failed on {dev} ({exc})', file=sys.stderr)
                self.close()

    @property
    def is_open(self) -> bool:
        return self._fd is not None

    def us_to_ticks(self, pulse_us: float) -> int:
        return max(0, min(4095, int(round((float(pulse_us) / (1_000_000.0 / self.freq_hz)) * 4096.0))))

    def set_pulse_us(self, channel: int, pulse_us: float) -> int:
        ticks, ch = self.us_to_ticks(pulse_us), max(0, min(15, int(channel)))
        self.last_ticks[ch] = ticks
        if self._fd is not None:
            try:
                os.write(self._fd, bytes([0x06 + 4 * ch, 0x00, 0x00, ticks & 0xFF, (ticks >> 8) & 0x0F]))
            except OSError:
                pass
        return ticks

    def close(self) -> None:
        if self._fd is not None:
            for fn in (lambda: os.write(self._fd, bytes([0xFD, 0x10])), lambda: os.close(self._fd)):
                try:
                    fn()  # full-off ALL_LED_OFF_H so servos release cleanly, then close fd
                except OSError:
                    pass
            self._fd = None
