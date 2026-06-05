#include "TeensyStepper.h"


/* ===== Trampoline table for per-instance timers ===== */
TeensyStepper* TeensyStepper::_instances[TeensyStepper::MAX_INSTANCES] = { nullptr };

// Static trampoline functions (private, class-scoped)
void TeensyStepper::trampoline0() { if (TeensyStepper::_instances[0]) TeensyStepper::_instances[0]->isrHandler(); }
void TeensyStepper::trampoline1() { if (TeensyStepper::_instances[1]) TeensyStepper::_instances[1]->isrHandler(); }
void TeensyStepper::trampoline2() { if (TeensyStepper::_instances[2]) TeensyStepper::_instances[2]->isrHandler(); }

void (*const TeensyStepper::trampoline_table[TeensyStepper::MAX_INSTANCES])(void) = {
    TeensyStepper::trampoline0, TeensyStepper::trampoline1, TeensyStepper::trampoline2
};

/* ===== Constructor ===== 
    Initializes GPIO pins and motion parameters.
    Calls calcTimervalues() to precompute the acceleration lookup table.
    Registers this instance as the interrupt handler callback.
*/
TeensyStepper::TeensyStepper(uint8_t stepPin, uint8_t dirPin)
: _stepPin(stepPin), _dirPin(dirPin) {

    pinMode(_stepPin, OUTPUT);
    pinMode(_dirPin, OUTPUT);
    _pos=0;
    _posOffset=0;
    calcTimervalues(_v_default,_a_default,200);
    digitalWriteFast(_stepPin, LOW);
    _step=false;
    commands[0].type='n'; // initialize command list with no operation
    _command_index=0;
    setDirection(1);
    // register this instance in trampoline table
    _instance_index = -1;
    for (int i = 0; i < MAX_INSTANCES; ++i) {
        if (_instances[i] == nullptr) {
            _instances[i] = this;
            _instance_index = i;
            break;
        }
    }
}

TeensyStepper::~TeensyStepper() {
    // stop timer and free trampoline slot
    _timer.end();
    if (_instance_index >= 0 && _instance_index < MAX_INSTANCES) {
        _instances[_instance_index] = nullptr;
        _instance_index = -1;
    }
}

// start the per-instance timer using the prebuilt trampoline table
void TeensyStepper::startTimer(int microseconds) {
    if (_instance_index < 0 || _instance_index >= MAX_INSTANCES) return;
    _timer.begin(TeensyStepper::trampoline_table[_instance_index], microseconds);
}

/// @brief Sets motor direction with datasheet-required hold time.
/// Skips redundant writes if direction is unchanged.
/// @param dir Direction value: 1 = forward, -1 = backward
void TeensyStepper::setDirection(int8_t dir) {
    if (dir==_direction) return; // no change necessary

    if (dir==1)
    {
        noInterrupts(); // ensure atomic update of direction and pin state
        _direction=1;
        digitalWriteFast(_dirPin, HIGH);
        interrupts();
        delayMicroseconds(3); // Datasheet delay for direction change (have to be longer than 2 mus)
    }
    else
    {
        noInterrupts(); // ensure atomic update of direction and pin state
        _direction=-1;
        digitalWriteFast(_dirPin, LOW);
        interrupts();
        delayMicroseconds(3); // Datasheet delay for direction change (have to be longer than 2 mus)
    }
}

/// @brief Precomputes acceleration/deceleration timing lookup table for smooth ramps.
/// Uses mathematical acceleration profile to generate timer intervals that produce
/// smooth velocity changes. Results are stored in lookup_timer[] for ISR speed.
/// @param v Target velocity in microsteps/s
/// @param a Acceleration in microsteps/s²
/// @param v_min Minimum velocity (optional)
/// @return true if successful, false if parameters out of valid range
bool TeensyStepper::calcTimervalues(uint32_t v,uint32_t a,uint32_t v_min)
{
    // If caller provided a non-zero v_min, update member; otherwise keep existing default
    if (v_min){
         _v_min = v_min * 2; // convert microsteps/s to flanken/s
    }else{
        return false; // v_min is mandatory now
    }
    // Validation of input values
    if (v < _v_min || v > _v_max || a == 0 || a > _a_max) return false;

    _v = v * 2; // convert microsteps/s to flanken/s
    _a = a * 2; // convert microsteps/s² to flanken/s²

    // Use float math and sqrtf for performance on microcontrollers
    // Inline rounding to avoid function call overhead in the hot loop
    lookup_timer[0] = (uint16_t)((1000000.0f / _v_min) + 0.5f); // Timer value for minimum speed
    double tmp_a =lookup_timer[0]/1000000.0d; // Conversion from microseconds to seconds
    double tmp;
    double rest =0.0d;
    _t_min = (uint16_t)((1.0d / (double)_v) * 1000000.0d + 0.5d); // store minimum timer value, avoid expensive calc in ISR

    for (uint16_t i = 1; i < 5000; i++)
    {
        // tmp = (-1 + sqrt(1 + 4*a*tmp_a*tmp_a)) / (2*a*tmp_a)
        //tmp = (-1.0d + sqrt(1.0d + (4.0d * (double)_a * tmp_a * tmp_a))) / (2.0d * (double)_a * tmp_a);
        tmp = (-((double)_a*tmp_a+2/tmp_a) + sqrt(pow(((double)_a*tmp_a+2/tmp_a),2)+8.0d*(double)_a)) / (2.0d * (double)_a);
        
        lookup_timer[i] = (uint16_t)((tmp + rest) * 1000000.0f + 0.5f); // Timer value in microseconds

        // condition to exit the loop if the desired speed is reached
        if (_v < 1.0d / tmp || lookup_timer[i] < _t_min) {
            // adjust last timer value to correct rounding (keep minimal timer)
            lookup_timer[i] = (uint16_t)_t_min;
            lookup_size = i;
            break; // exits the for-loop
        }
        if (i >= 4999)
        {
            lookup_size = 0;
            return false; // velocity too high for the given acceleration
        }
        tmp_a = tmp;
    }

    // optimize lookup table size (guard against underflow)
    while (lookup_size > 0 && lookup_timer[lookup_size] == _t_min)
    {
        lookup_size--;
    }

    return true;

}

/// @brief Sets the logical home/reference position.
/// Adjusts the position offset so that the next getPosition() call equals pos.
/// @param pos Absolute position value to set
void TeensyStepper::setPosition(int32_t pos) {
    _posOffset=pos*2-_pos;
}

/// @brief Moves stepper at constant slow speed without acceleration ramp.
/// Suitable for manual jogging or slow testing movements.
/// @param v Velocity in microsteps/s (positive=forward, negative=backward)
/// @return true if motion started, false if motor busy or velocity invalid
bool TeensyStepper::moveSlow(int32_t v){
    noInterrupts(); // ensure atomic update of direction and pin state
    v*=2; // convert microsteps/s to flanken/s
    if (commands[_command_index].type!='n')
    {
        interrupts();
        return false; // motor is busy
    }
    if ((uint32_t)abs(v)>_v_min || v==0){
        interrupts();
        return false; // speed too high
    }
   if (v<0){
        setDirection(-1);
    } else {
        setDirection(1);
    }
    commands[0].type='m';
    _command_index=0;
    startTimer(roundFloat(1000000.0f/abs(v)));
    _step=!_step;
    digitalWriteFast(_stepPin, _step);
    _pos+=_direction;
    interrupts();
    return true;
}

/// @brief Stops all motion immediately.
/// Disables timer interrupt and resets command queue to idle state.
void TeensyStepper::NotStopp(){
    noInterrupts();
    _timer.end();
    commands[0].type='n'; // set command to no operation
    _command_index=0;
    interrupts();
}   

void TeensyStepper::moveToPosition(int32_t pos) {
    // --- KRITISCHER BEREICH ANFANG ---
    // Wir sperren die Interrupts sofort, damit der Timer-Interrupt 
    // keine halbfertig geschriebenen Befehls-Queues liest.
    noInterrupts();     

    _posSoll=pos*2-_posOffset;
    int32_t value_i=commands[_command_index].value_i; // current timer index
    switch (commands[_command_index].type)
    {
    case 's':
    /* set direction */
    // we doesn't know the new direcktion yet, so we have to wait
   
    // kritischer Code hier
    commands[0].type='w';
    _command_index=0;
  
    value_i=0; 
        // continue with next case, like a start at acceleration with index 0
    case 'a':
        /* accelerate */
        
        
        // check if we can reach the target position without changing direction
        if(_direction*(_direction*(value_i+2)+_pos)<=_direction*_posSoll){ //commands[_command_index].value_i+2 = remaining steps to standstill
            // no direction change necessary
            _remainingSteps=abs(_posSoll-_pos);

            // check if there will be a coast phase
            if (_remainingSteps>2*lookup_size-(value_i+2)){
            
                // trapezoidal profile
                
                commands[0].value_i=value_i; //from current element of lookup table
                if (commands[0].value_i < 0) commands[0].value_i = 0; // Unterlauf-Schutz

                commands[0].value_s=lookup_size; // to the end of the lookup table
                commands[0].type='a'; // accelerate set typ at last to not interfere with isr
                _command_index=0;
                commands[1].type='c'; // coast
                commands[1].value_s=_remainingSteps-2*(lookup_size+2)+(value_i);
                if (commands[1].value_s < 0) commands[1].value_s = 0; // Unterlauf-Schutz

                commands[2].type='d'; // decelerate
                commands[2].value_i=lookup_size;
                commands[2].value_s=0;
                
                commands[3].type='n'; // no operation
        
            }else{
                // triangular profile
                
                commands[0].value_i=value_i;
                if (commands[0].value_i < 0) commands[0].value_i = 0; // Unterlauf-Schutz

                commands[0].value_s=(_remainingSteps+value_i)/2-2; // lookup table index start at 0
                if (commands[0].value_s < 0) commands[0].value_s = 0; // Unterlauf-Schutz

                commands[0].type='a'; // accelerate set typ at last to not interfere with isr
                _command_index=0;
                commands[1].type='d'; // decelerate
                commands[1].value_i=(_remainingSteps+value_i)-4-commands[0].value_s;
                if (commands[1].value_i < 0) commands[1].value_i = 0; // Unterlauf-Schutz

                commands[1].value_s=0;
                commands[2].type='n'; // no operation
            }

        }
        else{
            // direction change necessary
            commands[0].type='d'; // decelerate
            commands[0].value_i=value_i-1;
            if (commands[0].value_i < 0) commands[0].value_i = 0; // Unterlauf-Schutz

            commands[0].value_s=0;
            _command_index=0;
            commands[1].type='s'; // set direction

            _remainingSteps=abs(_posSoll-(_pos+_direction*(value_i+2))); // calculate remaining steps after deceleration and direction change
            // check if there will be a coast phase
            if (_remainingSteps>2*lookup_size){

                // trapezoidal profile
                commands[2].type='a'; // accelerate 
                commands[2].value_i=0; //from element 0 of lookup table
                commands[2].value_s=lookup_size; // to the end of the lookup table
                commands[3].type='c'; // coast
                commands[3].value_s=_remainingSteps-2*(lookup_size+2);
                if (commands[3].value_s < 0) commands[3].value_s = 0; // Unterlauf-Schutz

                commands[4].type='d'; // decelerate
                commands[4].value_i=lookup_size;
                commands[4].value_s=0;
                commands[5].type='n'; // no operation
                
            }else{
                // triangular profile
                commands[2].type='a'; // accelerate 
                commands[2].value_i=0;
                commands[2].value_s=(_remainingSteps-2)/2; // lookup table index start at 0
                if (commands[2].value_s < 0) commands[2].value_s = 0; // Unterlauf-Schutz
                
                commands[3].type='d'; // decelerate
                commands[3].value_i=(_remainingSteps-2)-commands[2].value_s;
                if (commands[3].value_i < 0) commands[3].value_i = 0; // Unterlauf-Schutz

                commands[3].value_s=0;
                commands[4].type='n'; // no operation
            }
            
        }
        break;
    
    case 'c':
        /* coast */
        // check if we can reach the target position without changing direction
        if(_direction*(_direction*lookup_size+_pos)<=_direction*_posSoll){ 
            // no direction change necessary
            _remainingSteps=abs(_posSoll-_pos);

            // End of trapezoidal profile
                        
            commands[0].type='c'; // coast
            commands[0].value_s=_remainingSteps-lookup_size-3;
            if (commands[0].value_s < 0) commands[0].value_s = 0; // Unterlauf-Schutz

            _command_index=0;
            commands[1].type='d'; // decelerate
            commands[1].value_i=lookup_size;
            commands[1].value_s=0;
            commands[2].type='n'; // no operation
        
            

        }
        else{
            // direction change necessary
            commands[0].type='d'; // decelerate
            commands[0].value_i=lookup_size;
            commands[0].value_s=0;
            _command_index=0;
            _remainingSteps=abs(_posSoll-(_pos+_direction*(lookup_size)))+1; // calculate remaining steps after deceleration 
            commands[1].type='s'; // set direction

            
            // check if there will be a coast phase
            if (_remainingSteps>2*lookup_size){

                // trapezoidal profile
                commands[2].type='a'; // accelerate 
                commands[2].value_i=0; //from element 0 of lookup table
                commands[2].value_s=lookup_size; // to the end of the lookup table
                commands[3].type='c'; // coast
                commands[3].value_s=_remainingSteps-2*(lookup_size);
                if (commands[3].value_s < 0) commands[3].value_s = 0; // Unterlauf-Schutz

                commands[4].type='d'; // decelerate
                commands[4].value_i=lookup_size;
                commands[4].value_s=0;
                commands[5].type='n'; // no operation
                
            }else{
                // triangular profile
                commands[2].type='a'; // accelerate 
                commands[2].value_i=0;
                commands[2].value_s=(_remainingSteps)/2; // lookup table index start at 0
                if (commands[2].value_s < 0) commands[2].value_s = 0; // Unterlauf-Schutz

                commands[3].type='d'; // decelerate
                commands[3].value_i=(_remainingSteps)-commands[2].value_s;
                if (commands[3].value_i < 0) commands[3].value_i = 0; // Unterlauf-Schutz

                commands[3].value_s=0;
                commands[4].type='n'; // no operation
            }
            
        }
        break;

    case 'd':
        /* decelerate */
        
        
        // check if we can reach the target position without changing direction
        if(_direction*(_direction*(value_i+2)+_pos)<=_direction*_posSoll){ //commands[_command_index].value_i+2 = remaining steps to standstill
            // no direction change necessary
            _remainingSteps=abs(_posSoll-_pos);

            // check if there will be a coast phase
            if (_remainingSteps>2*lookup_size-(value_i+2)){
            
                // trapezoidal profile
                commands[0].type='a'; // accelerate 
                commands[0].value_i=value_i; //from current element of lookup table
                if (commands[0].value_i < 0) commands[0].value_i = 0; // Unterlauf-Schutz

                commands[0].value_s=lookup_size; // to the end of the lookup table
                _command_index=0;
                commands[1].type='c'; // coast
                commands[1].value_s=_remainingSteps-2*(lookup_size+2)+(value_i);
                if (commands[1].value_s < 0) commands[1].value_s = 0; // Unterlauf-Schutz

                commands[2].type='d'; // decelerate
                commands[2].value_i=lookup_size;
                commands[2].value_s=0;
                
                commands[3].type='n'; // no operation
        
            }else{
                // triangular profile
                commands[0].type='a'; // accelerate 
                commands[0].value_i=value_i;
                if (commands[0].value_i < 0) commands[0].value_i = 0; // Unterlauf-Schutz

                commands[0].value_s=(_remainingSteps+value_i)/2-2; // lookup table index start at 0
                if (commands[0].value_s < 0) commands[0].value_s = 0; // Unterlauf-Schutz
                
                _command_index=0;
                commands[1].type='d'; // decelerate
                commands[1].value_i=(_remainingSteps+value_i)-4-commands[0].value_s;
                if (commands[1].value_i < 0) commands[1].value_i = 0; // Unterlauf-Schutz

                commands[1].value_s=0;
                commands[2].type='n'; // no operation
            }

        }
        else{
            // direction change necessary
            commands[0].type='d'; // decelerate
            commands[0].value_i=value_i-1;
            if (commands[0].value_i < 0) commands[0].value_i = 0; // Unterlauf-Schutz

            commands[0].value_s=0;
            _command_index=0;
            commands[1].type='s'; // set direction

            _remainingSteps=abs(_posSoll-(_pos+_direction*(value_i+2))); // calculate remaining steps after deceleration and direction change
            // check if there will be a coast phase
            if (_remainingSteps>2*lookup_size){

                // trapezoidal profile
                commands[2].type='a'; // accelerate 
                commands[2].value_i=0; //from element 0 of lookup table
                commands[2].value_s=lookup_size; // to the end of the lookup table
                commands[3].type='c'; // coast
                commands[3].value_s=_remainingSteps-2*(lookup_size+1);
                if (commands[3].value_s < 0) commands[3].value_s = 0; // Unterlauf-Schutz

                commands[4].type='d'; // decelerate
                commands[4].value_i=lookup_size;
                commands[4].value_s=0;
                commands[5].type='n'; // no operation
                
            }else{
                // triangular profile
                commands[2].type='a'; // accelerate 
                commands[2].value_i=0;
                commands[2].value_s=(_remainingSteps-2)/2; // lookup table index start at 0
                if (commands[2].value_s < 0) commands[2].value_s = 0; // Unterlauf-Schutz

                commands[3].type='d'; // decelerate
                commands[3].value_i=(_remainingSteps-2)-commands[2].value_s;
                if (commands[3].value_i < 0) commands[3].value_i = 0; // Unterlauf-Schutz

                commands[3].value_s=0;
                commands[4].type='n'; // no operation
            }
            
        }
        break;

    case 'n':
        if(true){
        _remainingSteps=abs(_posSoll - _pos);
        //Serial.println(_remainingSteps);
        if(_remainingSteps<4){
          interrupts();
          return;
        }  // already at position, or too close for a movement
    // ( shut be not smaller than 4, because of the algorithm of the triangular profile)
    
        if (_posSoll>_pos){setDirection(1);}
        else{setDirection(-1);}

        // check if there will be a coast phase
        if (_remainingSteps>2*lookup_size){

        // trapezoidal profile
        commands[0].type='a'; // accelerate 
        commands[0].value_i=0; //from element 0 of lookup table
        commands[0].value_s=lookup_size; // to the end of the lookup table
        commands[1].type='c'; // coast
        commands[1].value_s=_remainingSteps-2*(lookup_size+2);
        if (commands[1].value_s < 0) commands[1].value_s = 0; // Unterlauf-Schutz

        commands[2].type='d'; // decelerate
        commands[2].value_i=lookup_size;
        commands[2].value_s=0;
        commands[3].type='n'; // no operation
        
        }else{
        // triangular profile
        commands[0].type='a'; // accelerate 
        commands[0].value_i=0;
        commands[0].value_s=(_remainingSteps-2)/2; // lookup table index start at 0
        if (commands[0].value_s < 0) commands[0].value_s = 0; // Unterlauf-Schutz

        commands[1].type='d'; // decelerate
        commands[1].value_i=(_remainingSteps-2)-commands[0].value_s-1;
        if (commands[1].value_i < 0) commands[1].value_i = 0; // Unterlauf-Schutz
        
        commands[1].value_s=0;
        commands[2].type='n'; // no operation
    }
    _command_index=0; // reset command index
    startTimer(lookup_timer[commands[0].value_i]);
    _step=!_step;
    digitalWriteFast(_stepPin, _step);
    _pos+=_direction;
    commands[_command_index].value_i++; // next timer value index

    _timer.update(lookup_timer[commands[_command_index].value_i]);
    commands[_command_index].value_i++; // next timer value index
    // Wichtig: Interrupts wieder einschalten vor dem vorzeitigen Return!
    interrupts();
    return;
    }
    default:
        break;
    }
    interrupts();
    
}
// (static trampoline-based ISRs are used; per-instance trampolines call isrHandler)
void TeensyStepper::isrHandler() {
    noInterrupts();
    _step=!_step;
    digitalWriteFast(_stepPin, _step);
    _pos+=_direction;

    bool restart = false;
    do{
        switch (commands[_command_index].type)
        {
        case 'w':
            /* wait */
            _step = !_step; // no step in wait state
            _pos -= _direction;
            _timer.update(10); // wait for 10 microseconds
            // fall through to 'a' intentionally
        case 'a':
            /* accelerate */
            // work at the active command
            if (commands[_command_index].value_i<=commands[_command_index].value_s){
                _timer.update(lookup_timer[commands[_command_index].value_i]);
                commands[_command_index].value_i++; // next timer value index
                interrupts();
                return;
            } else {
                // command finished, shift commands
                _command_index++;
                restart = true;
            }
            break;

        case 'c':
            /* coast */
            if (commands[_command_index].value_s>0){
                _timer.update(_t_min);
                commands[_command_index].value_s--;
                interrupts();
                return;
            } else {
                // command finished, shift commands
                _command_index++;
                restart = true;
            }
            break;

        case 'd':
            /* decelerate */
            if (commands[_command_index].value_i>=commands[_command_index].value_s){
                _timer.update(lookup_timer[commands[_command_index].value_i]);
                commands[_command_index].value_i--; // next timer value index
                interrupts();
                return;
            } else {
                // command finished, shift commands
                _command_index++;
                // if next command is 'n' or 's', handle accordingly
                if (commands[_command_index].type == 'n') { interrupts(); return; }
                if (commands[_command_index].type == 's') { _timer.update(6); interrupts();  return; }
                restart = true;
            }
            break;

        case 's':
            /* set direction */
            if (_direction == 1) {
                digitalWriteFast(_dirPin, LOW);
            } else {
                digitalWriteFast(_dirPin, HIGH);
            }
            _direction = -_direction;
            // shift commands
            _step = !_step; // no step after direction change
            _pos -= _direction;
            _command_index++;
            restart = true;
            break;

        case 'm':
            /* move */
            break;

        case 'n':
            // no operation, stop the timer
            _timer.end();
            interrupts();
            return;

        default:
            break;
        }
    } while (restart);
    interrupts();
    return;
    
    
}


