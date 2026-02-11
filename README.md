# TeensyStepper

A high-performance Teensy stepper motor control library with smooth acceleration profiles, trapezoidal motion planning, and interrupt-driven timing.

## Features

- **Acceleration Profiles**: Trapezoidal and triangular motion profiles for smooth, jerk-free acceleration
- **Lookup Table Optimization**: Precomputed timer values eliminate expensive calculations during ISR
- **Direction Control**: Automatic direction switching with datasheet-compliant hold times
- **Position Tracking**: Absolute and relative positioning with offset support
- **Interrupt-Driven**: High-precision timing using Teensy's IntervalTimer
- **Multi-Command Sequencing**: Queue-based command system for complex motion sequences

## Installation

1. Clone or download this library to your Arduino libraries folder:
   ```
   ~/Arduino/libraries/TeensyStepper/
   ```

2. Restart the Arduino IDE

3. Include the library in your sketch:
   ```cpp
   #include <TeensyStepper.h>
   ```

## Quick Start

### Basic Setup

```cpp
#include <TeensyStepper.h>

// Create stepper instance: STEP pin = 2, DIR pin = 3
TeensyStepper stepper(2, 3);

void setup() {
  Serial.begin(115200);
  
  // Configure motion parameters
  // calcTimervalues(velocity, acceleration, min_velocity)
  stepper.calcTimervalues(10000, 100000, 5000);
  
  // Set home position
  stepper.setPosition(0);
}

void loop() {
  // Move to absolute position 1000
  stepper.moveToPosition(1000);
  delay(2000);
  
  // Move to position -500
  stepper.moveToPosition(-500);
  delay(2000);
}
```

### Slow Speed Movement (No Acceleration)

```cpp
void loop() {
  // Move forward at constant slow speed
  if (stepper.moveSlow(5000)) {  // 5000 microsteps/s
    Serial.println("Moving forward");
  }
  delay(3000);
  
  // Stop
  stepper.NotStopp();
  delay(1000);
  
  // Move backward
  stepper.moveSlow(-3000);  // negative = backward
  delay(3000);
  stepper.NotStopp();
}
```

## Public API Reference

### Constructor

```cpp
TeensyStepper(uint8_t stepPin, uint8_t dirPin)
```

Initializes the stepper motor driver interface.

- **stepPin**: GPIO pin connected to stepper driver STEP input
- **dirPin**: GPIO pin connected to stepper driver DIR input

### Motion Control

#### `calcTimervalues()`

```cpp
bool calcTimervalues(uint32_t v, uint32_t a, uint32_t v_min)
```

Precomputes the acceleration/deceleration lookup table for smooth motion profiles.

- **v**: Target velocity in microsteps/second
- **a**: Acceleration in microsteps/second²
- **v_min**: Minimum velocity (optional reference point)
- **Returns**: `true` if parameters valid, `false` if out of range

**Example:**
```cpp
// 10k microsteps/s, 100k acceleration
stepper.calcTimervalues(10000, 100000, 5000);
```

#### `moveToPosition()`

```cpp
void moveToPosition(int32_t pos)
```

Moves stepper to an absolute position with automatic acceleration/deceleration.

Generates a motion sequence with three phases:
1. **Acceleration** - smoothly ramps up speed
2. **Coast** - holds target speed (if distance permits)
3. **Deceleration** - smoothly ramps down to zero

Motion updates immediately if motor is idle, or queues if already moving.

- **pos**: Absolute target position (in microsteps)

**Example:**
```cpp
stepper.moveToPosition(5000);    // Move to position 5000
delay(1000);
stepper.moveToPosition(-2000);   // Move to position -2000
```

#### `moveSlow()`

```cpp
bool moveSlow(int32_t v)
```

Moves stepper at constant velocity without acceleration.

Useful for manual jogging, testing, or precise slow movements.

- **v**: Velocity in microsteps/second
  - Positive = forward direction
  - Negative = backward direction
- **Returns**: `true` if motion started, `false` if motor busy or velocity invalid

**Example:**
```cpp
if (stepper.moveSlow(2000)) {
  Serial.println("Moving at 2000 µsteps/s");
}
```

### Position Management

#### `setPosition()`

```cpp
void setPosition(int32_t pos)
```

Sets the logical home/reference position.

Adjusts the position offset so that the next `getPosition()` call returns the specified value.

- **pos**: Absolute position value to set as home

**Example:**
```cpp
stepper.moveToPosition(1000);
stepper.setPosition(0);  // Redefine current location as origin
```

#### `getPosition()`

```cpp
int32_t getPosition() const
```

Returns the current absolute position including any offset.

- **Returns**: Current position value in microsteps

**Example:**
```cpp
int32_t current = stepper.getPosition();
Serial.println(current);
```

### Motion Commands

#### `NotStopp()`

```cpp
void NotStopp()
```

Stops all motion immediately and resets the command queue.

Disables timer interrupt and clears any pending movement commands.

**Example:**
```cpp
stepper.moveToPosition(10000);
delay(500);
stepper.NotStopp();  // Stop mid-movement
```

## Technical Details

### Motion Profiles

The library supports two motion profile types:

- **Trapezoidal Profile**: Used when distance is large enough
  ```
  Speed
    ^
    |     ╱─────╲
    |    ╱       ╲
    |___╱         ╲___
    └─────────────────> Time
     Accel Coast Decel
  ```

- **Triangular Profile**: Used for shorter distances
  ```
  Speed
    ^
    |      ╱╲
    |     ╱  ╲
    |____╱    ╲___
    └─────────────> Time
     Accel  Decel
  ```

### Timing System

- Uses Teensy's **IntervalTimer** for high-precision timing
- Precomputed lookup table with up to 5000 entries
- Typical ISR execution time: <20 microseconds
- Timer intervals range from microseconds to milliseconds depending on velocity

### Units

- **Position**: microsteps (driver microstep resolution dependent)
- **Velocity**: microsteps/second
- **Acceleration**: microsteps/second²

### Thread Safety

Variables shared between ISR and main code are marked `volatile`:
- `_pos` - position counter
- `_direction` - motor direction
- `_step` - step pin level
- `commands[]` - command queue
- `_command_index` - active command index

## Hardware Requirements

- **Teensy 3.x or Teensy 4.x** microcontroller
- **Stepper motor driver** (e.g., DRV8825, A4988, TMC2209)
  - With STEP and DIR control inputs
- **Stepper motor** rated for your application

### Typical Wiring

```
Teensy Pin 2  ──→ Driver STEP input
Teensy Pin 3  ──→ Driver DIR input
Teensy GND    ──→ Driver GND
```

## Performance Notes

- **Memory**: ~40KB for lookup table + ~200 bytes for object
- **ISR Overhead**: ~1% CPU at 100kHz step rate
- **Maximum Step Rate**: >1MHz (hardware-limited)
- **Acceleration Resolution**: ~5000 intermediate levels

## Troubleshooting

### Motor not moving
- Check STEP and DIR pin connections
- Call `calcTimervalues()` with valid parameters
- Verify driver is enabled and powered

### Jerky motion
- Reduce acceleration value (increase smooth ramping time)
- Check if position target is reachable with current parameters
- Verify stepper motor and driver are properly tuned

### Motor moves wrong direction
- Swap DIR pin logic or reverse the position values
- Check motor winding connections

## Limitations

- Single motor control per instance (create multiple instances for multiple motors)
- Fixed 5000-entry lookup table size
- Requires Teensy platform (uses IntervalTimer hardware)

## License

MIT License - See LICENSE file for details

## Contributing

Contributions welcome! Please:
1. Fork the repository
2. Create a feature branch
3. Submit a pull request with clear descriptions

## Support & Issues

For bugs, questions, or feature requests, please open an issue or contact the maintainer.

---

**Last Updated**: February 2026  
**Version**: 1.0  
**Author**: TeensyStepper Contributors
