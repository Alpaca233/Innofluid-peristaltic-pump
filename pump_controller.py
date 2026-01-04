"""
OEM-AMCB209 Peristaltic Pump Controller

RS485 Modbus RTU control for Innofluid OEM-AMCB209 peristaltic pump.
Supports multiple pumps on a single RS485 bus.
"""

import time
import struct
import threading
from abc import ABC, abstractmethod
from enum import IntEnum
from typing import Optional
from dataclasses import dataclass


class Direction(IntEnum):
    """Pump rotation direction."""
    CLOCKWISE = 1
    COUNTER_CLOCKWISE = -1


class PumpStatus(IntEnum):
    """Pump operation status bits from register 0x0007."""
    IN_PLACE = 0x01
    HOMING_COMPLETE = 0x02
    RUNNING = 0x04
    ALARM = 0x08
    RELEASED = 0x10


@dataclass
class PumpState:
    """Current state of the pump."""
    speed_rpm: float = 0.0
    direction: Direction = Direction.CLOCKWISE
    is_running: bool = False
    is_enabled: bool = True
    has_alarm: bool = False


class ModbusRTU:
    """Modbus RTU protocol helper for CRC calculation and frame building."""

    # Standard Modbus CRC-16 lookup table
    CRC_TABLE = [
        0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
        0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
        0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
        0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
        0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
        0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
        0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
        0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
        0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
        0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
        0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
        0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
        0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
        0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
        0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
        0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
        0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
        0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
        0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
        0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
        0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
        0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
        0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
        0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
        0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
        0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
        0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
        0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
        0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
        0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
        0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
        0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040,
    ]

    @classmethod
    def calculate_crc(cls, data: bytes) -> int:
        """Calculate Modbus CRC-16 checksum."""
        crc = 0xFFFF
        for byte in data:
            crc = (crc >> 8) ^ cls.CRC_TABLE[(crc ^ byte) & 0xFF]
        return crc

    @classmethod
    def build_read_registers(cls, address: int, register: int, count: int) -> bytes:
        """Build a read holding registers (0x03) request."""
        frame = struct.pack('>BBHH', address, 0x03, register, count)
        crc = cls.calculate_crc(frame)
        return frame + struct.pack('<H', crc)

    @classmethod
    def build_write_register(cls, address: int, register: int, value: int) -> bytes:
        """Build a write single register (0x06) request."""
        frame = struct.pack('>BBHH', address, 0x06, register, value & 0xFFFF)
        crc = cls.calculate_crc(frame)
        return frame + struct.pack('<H', crc)

    @classmethod
    def build_write_registers(cls, address: int, register: int, values: list[int]) -> bytes:
        """Build a write multiple registers (0x10) request."""
        count = len(values)
        byte_count = count * 2
        frame = struct.pack('>BBHHB', address, 0x10, register, count, byte_count)
        for val in values:
            frame += struct.pack('>H', val & 0xFFFF)
        crc = cls.calculate_crc(frame)
        return frame + struct.pack('<H', crc)

    @classmethod
    def parse_response(cls, data: bytes) -> tuple[int, int, bytes]:
        """Parse a Modbus response. Returns (address, function_code, payload)."""
        if len(data) < 5:
            raise ValueError("Response too short")

        # Verify CRC
        received_crc = struct.unpack('<H', data[-2:])[0]
        calculated_crc = cls.calculate_crc(data[:-2])
        if received_crc != calculated_crc:
            raise ValueError(f"CRC mismatch: received {received_crc:04X}, calculated {calculated_crc:04X}")

        address = data[0]
        function_code = data[1]

        # Check for error response
        if function_code & 0x80:
            error_code = data[2]
            raise ValueError(f"Modbus error: function {function_code & 0x7F}, error code {error_code}")

        return address, function_code, data[2:-2]


class PumpControllerBase(ABC):
    """Abstract base class for pump controllers."""

    # Modbus register addresses
    REG_JOG_SPEED = 0x001D          # Jog mode speed (0.1 r/min, signed)
    REG_JOG_ACCEL = 0x001E          # Jog mode acceleration time (ms)
    REG_JOG_DECEL = 0x001F          # Jog mode deceleration time (ms)
    REG_MOTION_CMD = 0x0027         # Motion control command register
    REG_AUX_CMD = 0x002D            # Auxiliary control command
    REG_STATUS = 0x0007             # Motion status register
    REG_CURRENT_SPEED = 0x000C      # Current speed (0.1 r/min)

    # Motion command bits
    CMD_POSITION_START = 0x0001     # Bit0: Position mode start
    CMD_SPEED_START = 0x0002        # Bit1: Speed mode start
    CMD_STOP = 0x0100               # Bit8: Normal stop
    CMD_ESTOP = 0x0200              # Bit9: Emergency stop

    # Auxiliary commands
    AUX_RELEASE = 0x0011            # Motor release (disable)
    AUX_ENABLE = 0x0012             # Motor enable
    AUX_CLEAR_ALARM = 0x0021        # Clear alarm
    AUX_CLEAR_POSITION = 0x0031     # Clear current position

    # Pump specifications
    MAX_SPEED_RPM = 150.0
    MIN_SPEED_RPM = 0.1

    def __init__(self, address: int = 1):
        """
        Initialize pump controller.

        Args:
            address: Modbus slave address (1-255, default 1)
        """
        self.address = address
        self._state = PumpState()
        self._lock = threading.Lock()

    @property
    def state(self) -> PumpState:
        """Get current pump state."""
        return self._state

    @abstractmethod
    def _write_register(self, register: int, value: int) -> None:
        """Write a single register."""
        pass

    @abstractmethod
    def _write_registers(self, register: int, values: list[int]) -> None:
        """Write multiple registers."""
        pass

    @abstractmethod
    def _read_register(self, register: int) -> int:
        """Read a single register."""
        pass

    def set_speed(self, speed_rpm: float) -> None:
        """
        Set the pump speed.

        Args:
            speed_rpm: Speed in RPM (0.1 to 150.0). Sign determines direction.
                      Positive = clockwise, Negative = counter-clockwise.
        """
        if abs(speed_rpm) > self.MAX_SPEED_RPM:
            raise ValueError(f"Speed {speed_rpm} exceeds maximum {self.MAX_SPEED_RPM} RPM")

        # Convert to 0.1 r/min units
        speed_raw = int(speed_rpm * 10)

        # Handle signed 16-bit value for negative speeds
        if speed_raw < 0:
            speed_raw = speed_raw & 0xFFFF

        with self._lock:
            self._write_register(self.REG_JOG_SPEED, speed_raw)
            self._state.speed_rpm = abs(speed_rpm)
            self._state.direction = Direction.CLOCKWISE if speed_rpm >= 0 else Direction.COUNTER_CLOCKWISE

    def set_direction(self, direction: Direction) -> None:
        """
        Set the pump direction.

        Args:
            direction: Direction.CLOCKWISE or Direction.COUNTER_CLOCKWISE
        """
        with self._lock:
            current_speed = self._state.speed_rpm
            signed_speed = current_speed * direction
            speed_raw = int(signed_speed * 10)
            if speed_raw < 0:
                speed_raw = speed_raw & 0xFFFF
            self._write_register(self.REG_JOG_SPEED, speed_raw)
            self._state.direction = direction

    def set_acceleration(self, accel_ms: int = 100, decel_ms: int = 100) -> None:
        """
        Set acceleration and deceleration times.

        Args:
            accel_ms: Acceleration time in milliseconds (0-2000)
            decel_ms: Deceleration time in milliseconds (0-2000)
        """
        accel_ms = max(0, min(2000, accel_ms))
        decel_ms = max(0, min(2000, decel_ms))

        with self._lock:
            self._write_registers(self.REG_JOG_ACCEL, [accel_ms, decel_ms])

    def start(self) -> None:
        """Start the pump in speed mode."""
        with self._lock:
            self._write_register(self.REG_MOTION_CMD, self.CMD_SPEED_START)
            self._state.is_running = True

    def stop(self) -> None:
        """Stop the pump with deceleration."""
        with self._lock:
            self._write_register(self.REG_MOTION_CMD, self.CMD_STOP)
            self._state.is_running = False

    def emergency_stop(self) -> None:
        """Emergency stop - immediate stop without deceleration."""
        with self._lock:
            self._write_register(self.REG_MOTION_CMD, self.CMD_ESTOP)
            self._state.is_running = False

    def enable(self) -> None:
        """Enable the motor (lock shaft)."""
        with self._lock:
            self._write_register(self.REG_AUX_CMD, self.AUX_ENABLE)
            self._state.is_enabled = True

    def release(self) -> None:
        """Release/disable the motor (free shaft)."""
        with self._lock:
            self._write_register(self.REG_AUX_CMD, self.AUX_RELEASE)
            self._state.is_enabled = False

    def clear_alarm(self) -> None:
        """Clear any active alarms."""
        with self._lock:
            self._write_register(self.REG_AUX_CMD, self.AUX_CLEAR_ALARM)
            self._state.has_alarm = False

    def run_for_duration(
        self,
        duration_seconds: float,
        speed_rpm: Optional[float] = None,
        blocking: bool = True,
        direction: Optional[Direction] = None
    ) -> Optional[threading.Thread]:
        """
        Run the pump for a specified duration.

        Args:
            duration_seconds: How long to run in seconds
            speed_rpm: Speed in RPM (absolute value, direction set separately or via sign).
                      If None, uses the current speed setting.
            blocking: If True, wait for completion. If False, return immediately.
            direction: Optional direction override

        Returns:
            If non-blocking, returns the thread running the operation.
        """
        if speed_rpm is None:
            # Use current speed and direction
            effective_speed = self._state.speed_rpm * self._state.direction
        elif direction is not None:
            effective_speed = abs(speed_rpm) * direction
        else:
            effective_speed = speed_rpm

        def _run():
            if speed_rpm is not None:
                self.set_speed(effective_speed)
            self.start()
            time.sleep(duration_seconds)
            self.stop()

        if blocking:
            _run()
            return None
        else:
            thread = threading.Thread(target=_run, daemon=True)
            thread.start()
            return thread

    def get_current_speed(self) -> float:
        """Read the current speed from the pump."""
        raw = self._read_register(self.REG_CURRENT_SPEED)
        # Convert from 0.1 r/min to RPM
        return raw / 10.0

    def get_status(self) -> int:
        """Read the status register."""
        return self._read_register(self.REG_STATUS)

    def is_running(self) -> bool:
        """Check if pump is currently running."""
        status = self.get_status()
        return bool(status & PumpStatus.RUNNING)


class RS485PumpController(PumpControllerBase):
    """
    Real pump controller using RS485 serial communication.

    Supports multiple pumps on the same serial bus by using different addresses.
    """

    def __init__(
        self,
        port: str,
        address: int = 1,
        baudrate: int = 115200,
        timeout: float = 0.5,
        shared_serial: Optional['serial.Serial'] = None
    ):
        """
        Initialize RS485 pump controller.

        Args:
            port: Serial port (e.g., '/dev/ttyUSB0' or 'COM3')
            address: Modbus slave address (1-255)
            baudrate: Serial baud rate (default 115200)
            timeout: Read timeout in seconds
            shared_serial: Optional shared serial port for multi-pump setups
        """
        super().__init__(address)

        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial = shared_serial
        self._owns_serial = shared_serial is None
        self._serial_lock = threading.Lock()

    def connect(self) -> None:
        """Open the serial connection."""
        if self._serial is None:
            import serial
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout
            )

    def disconnect(self) -> None:
        """Close the serial connection if we own it."""
        if self._owns_serial and self._serial is not None:
            self._serial.close()
            self._serial = None

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.disconnect()
        return False

    def _send_receive(self, request: bytes, expected_len: int) -> bytes:
        """Send a request and receive response."""
        if self._serial is None:
            raise RuntimeError("Serial port not connected")

        with self._serial_lock:
            self._serial.reset_input_buffer()
            self._serial.write(request)
            self._serial.flush()

            # Wait for response with retries
            time.sleep(0.05)  # 50ms delay for device to process
            response = b''
            retries = 10
            while len(response) < expected_len and retries > 0:
                chunk = self._serial.read(expected_len - len(response))
                if chunk:
                    response += chunk
                else:
                    retries -= 1
                    time.sleep(0.01)

            if len(response) < expected_len:
                raise TimeoutError(f"Incomplete response: got {len(response)} bytes, expected {expected_len}")

            return response

    def _write_register(self, register: int, value: int) -> None:
        """Write a single register."""
        request = ModbusRTU.build_write_register(self.address, register, value)
        response = self._send_receive(request, 8)
        ModbusRTU.parse_response(response)

    def _write_registers(self, register: int, values: list[int]) -> None:
        """Write multiple registers."""
        request = ModbusRTU.build_write_registers(self.address, register, values)
        response = self._send_receive(request, 8)
        ModbusRTU.parse_response(response)

    def _read_register(self, register: int) -> int:
        """Read a single register."""
        request = ModbusRTU.build_read_registers(self.address, register, 1)
        response = self._send_receive(request, 7)
        _, _, payload = ModbusRTU.parse_response(response)
        byte_count = payload[0]
        if byte_count != 2:
            raise ValueError(f"Unexpected byte count: {byte_count}")
        return struct.unpack('>H', payload[1:3])[0]


class RS485PumpBus:
    """
    Manager for multiple pumps on a single RS485 bus.

    Use this when connecting multiple pumps to the same USB-RS485 converter.
    """

    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        timeout: float = 0.5
    ):
        """
        Initialize the RS485 bus.

        Args:
            port: Serial port (e.g., '/dev/ttyUSB0' or 'COM3')
            baudrate: Serial baud rate (default 115200)
            timeout: Read timeout in seconds
        """
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial = None
        self._pumps: dict[int, RS485PumpController] = {}

    def connect(self) -> None:
        """Open the serial connection."""
        import serial
        self._serial = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.timeout
        )

    def disconnect(self) -> None:
        """Close the serial connection."""
        if self._serial is not None:
            self._serial.close()
            self._serial = None

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.disconnect()
        return False

    def get_pump(self, address: int) -> RS485PumpController:
        """
        Get a pump controller for the specified address.

        Args:
            address: Modbus slave address (1-255)

        Returns:
            RS485PumpController instance sharing this bus
        """
        if address not in self._pumps:
            pump = RS485PumpController(
                port=self.port,
                address=address,
                baudrate=self.baudrate,
                timeout=self.timeout,
                shared_serial=self._serial
            )
            self._pumps[address] = pump
        return self._pumps[address]


class SimulatedPumpController(PumpControllerBase):
    """
    Simulated pump controller for testing without hardware.

    Simulates the behavior of a real pump including acceleration/deceleration.
    """

    def __init__(self, address: int = 1, simulate_timing: bool = True):
        """
        Initialize simulated pump controller.

        Args:
            address: Simulated address
            simulate_timing: If True, simulate acceleration/deceleration timing
        """
        super().__init__(address)
        self.simulate_timing = simulate_timing

        self._registers: dict[int, int] = {
            self.REG_JOG_SPEED: 0,
            self.REG_JOG_ACCEL: 100,
            self.REG_JOG_DECEL: 100,
            self.REG_MOTION_CMD: 0,
            self.REG_STATUS: 0,
            self.REG_CURRENT_SPEED: 0,
        }

        self._target_speed = 0.0
        self._current_speed = 0.0
        self._accel_thread: Optional[threading.Thread] = None
        self._running = False
        self._stop_accel = threading.Event()

    def _write_register(self, register: int, value: int) -> None:
        """Simulate writing a register."""
        self._registers[register] = value

        # Handle motion commands
        if register == self.REG_MOTION_CMD:
            if value & self.CMD_SPEED_START:
                self._start_motion()
            elif value & self.CMD_STOP:
                self._stop_motion(emergency=False)
            elif value & self.CMD_ESTOP:
                self._stop_motion(emergency=True)

        # Handle speed setting
        elif register == self.REG_JOG_SPEED:
            # Convert from unsigned 16-bit to signed
            if value > 32767:
                value = value - 65536
            self._target_speed = value / 10.0

        print(f"[SIM Pump {self.address}] Write reg 0x{register:04X} = {value}")

    def _write_registers(self, register: int, values: list[int]) -> None:
        """Simulate writing multiple registers."""
        for i, val in enumerate(values):
            self._registers[register + i] = val
        print(f"[SIM Pump {self.address}] Write regs 0x{register:04X} = {values}")

    def _read_register(self, register: int) -> int:
        """Simulate reading a register."""
        value = self._registers.get(register, 0)

        # Return current simulated speed
        if register == self.REG_CURRENT_SPEED:
            value = int(self._current_speed * 10)
            if value < 0:
                value = value & 0xFFFF

        # Return status
        elif register == self.REG_STATUS:
            value = 0
            if self._running:
                value |= PumpStatus.RUNNING
            if not self._state.is_enabled:
                value |= PumpStatus.RELEASED

        print(f"[SIM Pump {self.address}] Read reg 0x{register:04X} = {value}")
        return value

    def _start_motion(self) -> None:
        """Start simulated motion."""
        self._stop_accel.clear()
        self._running = True
        self._state.is_running = True

        if self.simulate_timing:
            self._accel_thread = threading.Thread(target=self._accelerate, daemon=True)
            self._accel_thread.start()
        else:
            self._current_speed = self._target_speed

        print(f"[SIM Pump {self.address}] Started at target speed {self._target_speed} RPM")

    def _stop_motion(self, emergency: bool = False) -> None:
        """Stop simulated motion."""
        self._stop_accel.set()
        self._running = False
        self._state.is_running = False

        if emergency or not self.simulate_timing:
            self._current_speed = 0.0
        else:
            # Deceleration will be handled by _accelerate thread
            self._target_speed = 0.0

        print(f"[SIM Pump {self.address}] Stopped ({'emergency' if emergency else 'normal'})")

    def _accelerate(self) -> None:
        """Simulate acceleration/deceleration."""
        accel_time = self._registers.get(self.REG_JOG_ACCEL, 100) / 1000.0
        decel_time = self._registers.get(self.REG_JOG_DECEL, 100) / 1000.0

        step_time = 0.01  # 10ms steps

        while not self._stop_accel.is_set():
            speed_diff = self._target_speed - self._current_speed

            if abs(speed_diff) < 0.1:
                self._current_speed = self._target_speed
                if self._target_speed == 0:
                    break
                time.sleep(step_time)
                continue

            # Calculate acceleration rate
            if speed_diff > 0:
                ramp_time = accel_time if accel_time > 0 else 0.1
            else:
                ramp_time = decel_time if decel_time > 0 else 0.1

            rate = abs(self._target_speed) / ramp_time * step_time

            if speed_diff > 0:
                self._current_speed = min(self._current_speed + rate, self._target_speed)
            else:
                self._current_speed = max(self._current_speed - rate, self._target_speed)

            time.sleep(step_time)
