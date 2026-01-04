#!/usr/bin/env python3
"""
Test script for OEM-AMCB209 Peristaltic Pump Controller

This script demonstrates the pump controller functionality using either
a real pump (via RS485) or a simulated pump.

Usage:
    # Test with simulated pump (default):
    python test_pump.py

    # Test with real pump:
    python test_pump.py --port /dev/ttyUSB0 --address 1

    # Test multiple pumps on same bus:
    python test_pump.py --port /dev/ttyUSB0 --addresses 1,2
"""

import argparse
import time
import sys

from pump_controller import (
    SimulatedPumpController,
    RS485PumpController,
    RS485PumpBus,
    Direction,
    PumpControllerBase
)


def test_basic_operations(pump: PumpControllerBase, name: str = "Pump"):
    """Test basic pump operations."""
    print(f"\n{'='*60}")
    print(f"Testing {name} (address {pump.address})")
    print('='*60)

    # Test 1: Set speed
    print("\n[Test 1] Setting speed to 60 RPM (clockwise)...")
    pump.set_speed(60.0)
    print(f"  State: speed={pump.state.speed_rpm} RPM, direction={pump.state.direction.name}")

    # Test 2: Set acceleration
    print("\n[Test 2] Setting acceleration/deceleration to 200ms...")
    pump.set_acceleration(accel_ms=200, decel_ms=200)
    print("  Acceleration parameters set")

    # Test 3: Start pump
    print("\n[Test 3] Starting pump...")
    pump.start()
    print(f"  Running: {pump.state.is_running}")

    # Let it run briefly
    time.sleep(0.5)

    # Test 4: Check if running
    print("\n[Test 4] Checking pump status...")
    try:
        running = pump.is_running()
        print(f"  Hardware reports running: {running}")
    except Exception as e:
        print(f"  (Could not read status: {e})")

    # Test 5: Stop pump
    print("\n[Test 5] Stopping pump...")
    pump.stop()
    print(f"  Running: {pump.state.is_running}")

    time.sleep(0.3)

    # Test 6: Change direction
    print("\n[Test 6] Changing direction to counter-clockwise...")
    pump.set_direction(Direction.COUNTER_CLOCKWISE)
    print(f"  Direction: {pump.state.direction.name}")

    # Test 7: Run for duration (blocking)
    print("\n[Test 7] Running for 1 second at 30 RPM (blocking)...")
    pump.run_for_duration(duration_seconds=1.0, speed_rpm=30.0, blocking=True)
    print("  Completed")

    # Test 8: Run for duration (non-blocking)
    print("\n[Test 8] Running for 2 seconds at 45 RPM (non-blocking)...")
    thread = pump.run_for_duration(
        duration_seconds=2.0,
        speed_rpm=45.0,
        blocking=False,
        direction=Direction.CLOCKWISE
    )
    print("  Started in background, doing other work...")
    time.sleep(0.5)
    print("  Still running in background...")
    if thread:
        thread.join()
    print("  Completed")

    # Test 9: Emergency stop
    print("\n[Test 9] Testing emergency stop...")
    pump.set_speed(100.0)
    pump.start()
    time.sleep(0.2)
    pump.emergency_stop()
    print("  Emergency stop executed")

    print(f"\n{name} tests completed!")


def test_simulated():
    """Test with simulated pump."""
    print("\n" + "="*60)
    print("SIMULATED PUMP TEST")
    print("="*60)

    pump = SimulatedPumpController(address=1, simulate_timing=True)
    test_basic_operations(pump, "Simulated Pump")


def test_single_pump(port: str, address: int):
    """Test with a single real pump."""
    print("\n" + "="*60)
    print(f"REAL PUMP TEST - Port: {port}, Address: {address}")
    print("="*60)

    try:
        with RS485PumpController(port=port, address=address) as pump:
            test_basic_operations(pump, f"Pump at {port}")
    except Exception as e:
        print(f"Error: {e}")
        print("Make sure:")
        print(f"  1. The pump is connected to {port}")
        print(f"  2. The pump address is set to {address}")
        print("  3. You have permission to access the serial port")
        sys.exit(1)


def test_multiple_pumps(port: str, addresses: list[int]):
    """Test multiple pumps on the same RS485 bus."""
    print("\n" + "="*60)
    print(f"MULTI-PUMP TEST - Port: {port}, Addresses: {addresses}")
    print("="*60)

    try:
        with RS485PumpBus(port=port) as bus:
            pumps = [bus.get_pump(addr) for addr in addresses]

            # Test each pump individually
            for i, pump in enumerate(pumps):
                test_basic_operations(pump, f"Pump {i+1}")

            # Test simultaneous operation
            print("\n" + "="*60)
            print("SIMULTANEOUS OPERATION TEST")
            print("="*60)

            print("\nSetting different speeds on each pump...")
            for i, pump in enumerate(pumps):
                speed = 30 + (i * 20)  # 30, 50, 70, etc.
                pump.set_speed(speed)
                print(f"  Pump {pump.address}: {speed} RPM")

            print("\nStarting all pumps...")
            for pump in pumps:
                pump.start()

            time.sleep(2)

            print("\nStopping all pumps...")
            for pump in pumps:
                pump.stop()

            print("\nMulti-pump test completed!")

    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)


def interactive_mode(pump: PumpControllerBase):
    """Interactive control mode for manual testing."""
    print("\n" + "="*60)
    print("INTERACTIVE MODE")
    print("="*60)
    print("Commands:")
    print("  speed <rpm>  - Set speed (negative for reverse)")
    print("  start        - Start pump")
    print("  stop         - Stop pump")
    print("  estop        - Emergency stop")
    print("  cw           - Set direction clockwise")
    print("  ccw          - Set direction counter-clockwise")
    print("  run <sec>    - Run for duration")
    print("  status       - Show current status")
    print("  quit         - Exit")
    print()

    while True:
        try:
            cmd = input(f"pump[{pump.address}]> ").strip().lower()

            if not cmd:
                continue

            parts = cmd.split()
            command = parts[0]

            if command == 'quit' or command == 'exit':
                pump.stop()
                break

            elif command == 'speed':
                if len(parts) < 2:
                    print("Usage: speed <rpm>")
                    continue
                rpm = float(parts[1])
                pump.set_speed(rpm)
                print(f"Speed set to {rpm} RPM")

            elif command == 'start':
                pump.start()
                print("Pump started")

            elif command == 'stop':
                pump.stop()
                print("Pump stopped")

            elif command == 'estop':
                pump.emergency_stop()
                print("Emergency stop!")

            elif command == 'cw':
                pump.set_direction(Direction.CLOCKWISE)
                print("Direction: Clockwise")

            elif command == 'ccw':
                pump.set_direction(Direction.COUNTER_CLOCKWISE)
                print("Direction: Counter-clockwise")

            elif command == 'run':
                if len(parts) < 2:
                    print("Usage: run <seconds>")
                    continue
                duration = float(parts[1])
                print(f"Running for {duration} seconds...")
                pump.run_for_duration(duration, blocking=True)
                print("Done")

            elif command == 'status':
                print(f"  Speed: {pump.state.speed_rpm} RPM")
                print(f"  Direction: {pump.state.direction.name}")
                print(f"  Running: {pump.state.is_running}")
                print(f"  Enabled: {pump.state.is_enabled}")
                try:
                    hw_running = pump.is_running()
                    print(f"  Hardware running: {hw_running}")
                except:
                    pass

            else:
                print(f"Unknown command: {command}")

        except KeyboardInterrupt:
            print("\nInterrupted, stopping pump...")
            pump.stop()
            break
        except Exception as e:
            print(f"Error: {e}")


def main():
    parser = argparse.ArgumentParser(
        description='Test OEM-AMCB209 Peristaltic Pump Controller'
    )
    parser.add_argument(
        '--port', '-p',
        help='Serial port (e.g., /dev/ttyUSB0 or COM3). If not specified, uses simulation.'
    )
    parser.add_argument(
        '--address', '-a',
        type=int,
        default=1,
        help='Modbus address for single pump (default: 1)'
    )
    parser.add_argument(
        '--addresses',
        help='Comma-separated list of addresses for multi-pump test (e.g., 1,2,3)'
    )
    parser.add_argument(
        '--interactive', '-i',
        action='store_true',
        help='Enter interactive mode after tests'
    )
    parser.add_argument(
        '--sim-only',
        action='store_true',
        help='Only run simulation tests'
    )

    args = parser.parse_args()

    # Always run simulation tests first
    test_simulated()

    if args.sim_only:
        print("\nSimulation-only mode, skipping hardware tests.")
        return

    # Run hardware tests if port specified
    if args.port:
        if args.addresses:
            addresses = [int(a.strip()) for a in args.addresses.split(',')]
            test_multiple_pumps(args.port, addresses)
        else:
            test_single_pump(args.port, args.address)

        # Enter interactive mode if requested
        if args.interactive:
            if args.addresses:
                print("Interactive mode not available for multi-pump test")
            else:
                with RS485PumpController(port=args.port, address=args.address) as pump:
                    interactive_mode(pump)
    else:
        print("\nNo serial port specified. Use --port to test with real hardware.")
        print("Example: python test_pump.py --port /dev/ttyUSB0")

        if args.interactive:
            print("\nStarting interactive mode with simulated pump...")
            pump = SimulatedPumpController(address=1)
            interactive_mode(pump)


if __name__ == '__main__':
    main()
