#pragma once
#include <Arduino.h>
#include <IntervalTimer.h>

// Drive command structure
struct DriveCommand {
    char type;          // 'a' = accelerate, 'c' = coast, 'd' = decelerate, 'n' = new direction
    int32_t value_i;      // Additional information (speed, acceleration, direction, etc.)
    int32_t value_s;      // Additional information (speed, acceleration, direction, etc.)
};

class TeensyStepper {
public:
    /// @brief Constructor - initializes stepper motor with step and direction pins.
    /// @param stepPin GPIO pin for step pulse signal
    /// @param dirPin GPIO pin for direction control
    TeensyStepper(uint8_t stepPin, uint8_t dirPin);
    /// @brief Destructor - releases timer slot
    ~TeensyStepper();

    /// @brief Calculates and configures acceleration/deceleration timing lookup table.
    /// Precomputes timer values for smooth trapezoidal or triangular motion profiles.
    /// @param v Target velocity in microsteps/second
    /// @param a Acceleration in microsteps/second²
    /// @param v_min Minimum velocity (optional, in microsteps/second)
    /// @return true if valid parameters, false if out of range
    bool calcTimervalues(uint32_t v,uint32_t a,uint32_t v_min);

    /// @brief Sets the logical home position (offset reference).
    /// The internal counter is adjusted so that the next getPosition() call returns this value.
    /// @param pos Desired position value (absolute coordinate)
    void setPosition(int32_t pos);

    /// @brief Moves the stepper to an absolute position with acceleration control.
    /// Generates a motion command sequence using trapezoidal or triangular profiles.
    /// Handles acceleration, coast, deceleration, and direction changes.
    /// Motion starts immediately if the motor is idle.
    /// @param pos Target absolute position
    void moveToPosition(int32_t pos);

    /// @brief Moves the stepper at constant slow speed without acceleration profile.
    /// Useful for manual jog or testing.
    /// @param v Velocity in microsteps/second (positive=forward, negative=backward)
    /// @return true if motion started, false if motor busy or velocity out of range
    bool moveSlow(int32_t v);

    /// @brief Reads the current stepper position including offset.
    /// @return Current absolute position value
    int32_t getPosition() const { return (_pos + _posOffset)/2; }

    /// @brief Stops all motion immediately and resets command queue.
    /// Disables the timer interrupt and clears pending movement commands.
    void NotStopp();

    bool isMoving() const { return commands[_command_index].type != 'n'; } // true if a command is active
    char getCurrentCommandType() const { return commands[_command_index].type; } // returns current command type
    int32_t getCurrentCommandValueI() const { return commands[_command_index].value_i; } // returns current command value
    int32_t getCurrentCommandValueS() const { return commands[_command_index].value_s; } // returns current command secondary value 
    int get_CommandIndex() const { return _command_index; } // returns current command index in queue

private:
    uint8_t _stepPin;                               ///< GPIO pin connected to stepper driver STEP input
    uint8_t _dirPin;                                ///< GPIO pin connected to stepper driver DIR input
    
    /// @brief Inline rounding utility: converts float to nearest integer
    int roundFloat(float value) { return (int)(value + 0.5f); }
    
    /// @brief Sets the motor direction (1 or -1)
    void setDirection(int8_t dir);

    /// @brief Instance-based interrupt service routine handler
    void isrHandler();
    
    // Note: per-instance IntervalTimer is used. Static trampoline functions
    // route hardware timer callbacks to the correct instance.
    
    /// @brief Static trampoline functions for per-instance timer callbacks
    static void trampoline0();
    static void trampoline1();
    static void trampoline2();
    
    /// @brief Maximum number of simultaneous `TeensyStepper` instances supported by trampolines
    static const int MAX_INSTANCES = 3;
    
    /// @brief Static array holding pointers to all active instances (for ISR trampoline routing)
    static TeensyStepper* _instances[MAX_INSTANCES];
    
    /// @brief Trampoline function pointer table indexed by instance
    static void (*const trampoline_table[MAX_INSTANCES])(void);
    
    // ===== Motion Parameters =====
    uint32_t _v_default=10'000;                     ///< Default max velocity (microsteps/s)
    uint32_t _a_default=50'000;                    ///< Default acceleration (microsteps/s²)
    uint32_t _v_min=5000;                           ///< Minimum velocity (flanks/s, ~0.5 µsteps/s)
    uint32_t _v_max=100'000;                        ///< Maximum velocity limit (flanks/s)
    uint32_t _a_max=1'000'000;                      ///< Maximum acceleration limit (flanks/s²)
    
    // ===== Position Tracking =====
    int32_t _posOffset;                             ///< Offset between internal counter and user position
    int32_t _posSoll;                               ///< Target position (intermediate)
    int32_t _remainingSteps;                        ///< Steps left to reach target
    
    // ===== Motion Control =====
    volatile bool _step;                            ///< Step pin logic level (ISR-shared)
    IntervalTimer _timer;                           ///< Per-instance hardware timer
    int8_t _instance_index = -1;                    ///< Index into static trampoline table
    uint16_t lookup_timer[5000];                    ///< Precomputed timer intervals for acceleration ramp
    uint16_t lookup_size;                           ///< Number of valid entries in lookup_timer
    volatile int32_t _pos;                          ///< Current motor position counter (ISR-shared)
    volatile int8_t _direction;                     ///< Current direction: 1 or -1 (ISR-shared)
    uint32_t _v;                                    ///< Active velocity (flanks/s)
    uint32_t _a;                                    ///< Active acceleration (flanks/s²)
    uint16_t _t_min;                                ///< Minimum timer interval at target speed
    volatile DriveCommand commands[10];             ///< Command queue for motion sequencing (ISR-shared)
    volatile uint8_t _command_index;                ///< Current command index in queue (ISR-shared)

    /// @brief Start the per-instance timer with the specified interval (microseconds)
    void startTimer(int microseconds);
    
};
