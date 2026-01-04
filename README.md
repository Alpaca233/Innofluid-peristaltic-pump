# OEM-AMCB209 Peristaltic Pump Controller

Python library for controlling Innofluid OEM-AMCB209 peristaltic pumps via RS485 Modbus RTU.

## Features

- Control single or multiple pumps on a shared RS485 bus
- Set speed (0.1-150 RPM) and direction
- Configurable acceleration/deceleration
- Blocking and non-blocking timed operations
- Simulated pump mode for testing without hardware

## Requirements

- Python 3.10+
- `pyserial` for hardware communication

```bash
pip install pyserial
```

## Quick Start

### Single Pump

```python
from pump_controller import RS485PumpController, Direction

with RS485PumpController(port='/dev/ttyUSB0', address=1) as pump:
    pump.set_speed(60.0)           # 60 RPM clockwise
    pump.set_acceleration(200, 200) # 200ms accel/decel
    pump.start()

    # ... do work ...

    pump.stop()
```

### Timed Operation

```python
# Run at 50 RPM for 10 seconds
pump.set_speed(50.0)
pump.run_for_duration(duration_seconds=10.0)

# Or specify speed inline
pump.run_for_duration(duration_seconds=10.0, speed_rpm=50.0)

# Non-blocking with direction override
thread = pump.run_for_duration(
    duration_seconds=5.0,
    speed_rpm=30.0,
    blocking=False,
    direction=Direction.COUNTER_CLOCKWISE
)
# ... do other work ...
thread.join()
```

### Multiple Pumps

```python
from pump_controller import RS485PumpBus

with RS485PumpBus(port='/dev/ttyUSB0') as bus:
    pump1 = bus.get_pump(address=1)
    pump2 = bus.get_pump(address=2)

    pump1.set_speed(40.0)
    pump2.set_speed(60.0)

    pump1.start()
    pump2.start()
```

### Testing Without Hardware

```python
from pump_controller import SimulatedPumpController

pump = SimulatedPumpController(address=1, simulate_timing=True)
pump.set_speed(50.0)
pump.run_for_duration(duration_seconds=2.0)
```

## API Reference

### PumpController Methods

| Method | Description |
|--------|-------------|
| `set_speed(rpm)` | Set speed in RPM. Positive = clockwise, negative = counter-clockwise |
| `set_direction(dir)` | Set direction (`Direction.CLOCKWISE` or `Direction.COUNTER_CLOCKWISE`) |
| `set_acceleration(accel_ms, decel_ms)` | Set ramp times (0-2000ms) |
| `start()` | Start the pump |
| `stop()` | Stop with deceleration |
| `emergency_stop()` | Immediate stop |
| `enable()` | Enable motor (lock shaft) |
| `release()` | Release motor (free shaft) |
| `clear_alarm()` | Clear active alarms |
| `run_for_duration(duration, speed=None, blocking=True, direction=None)` | Run for specified time. If speed is None, uses current pump speed |
| `get_current_speed()` | Read actual speed from pump |
| `is_running()` | Check if pump is running |

### PumpState Properties

Access via `pump.state`:

- `speed_rpm` - Current speed setting
- `direction` - Current direction
- `is_running` - Running state
- `is_enabled` - Motor enabled state
- `has_alarm` - Alarm state

## Running Tests

```bash
# Simulated pump test
python test_pump.py

# Real pump test
python test_pump.py --port /dev/ttyUSB0 --address 1

# Multiple pumps
python test_pump.py --port /dev/ttyUSB0 --addresses 1,2

# Interactive mode
python test_pump.py --port /dev/ttyUSB0 --interactive
```

## Hardware Setup

1. Connect pump to USB-RS485 adapter
2. Set pump Modbus address via DIP switches (default: 1)
3. Default serial settings: 115200 baud, 8N1
4. Ensure proper RS485 termination if using long cables or multiple devices

## License

MIT
