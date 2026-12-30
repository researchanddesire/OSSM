/**
 *   Patterns of the StrokeEngine
 *   A library to create a variety of stroking motions with a stepper or servo
 * motor on an ESP32. https://github.com/theelims/StrokeEngine
 *
 * Copyright (C) 2021 theelims <elims@gmx.net>
 *
 * This software may be modified and distributed under the terms
 * of the MIT license.  See the LICENSE file for details.
 */

#pragma once

#include <Arduino.h>
#include <math.h>

#include "PatternMath.h"

// Print some debug informations over Serial, in development builds only: the
// patterns print on every stroke.
#ifdef VERSIONDEV
#define DEBUG_PATTERN
#endif

#ifndef STRING_LEN
#define STRING_LEN \
    64  // Bytes used to initialize char array. No path, topic, name, etc.
        // should exceed this value
#endif

/**************************************************************************/
/*!
  @brief  struct to return all parameters FastAccelStepper needs to calculate
  the trapezoidal profile.
*/
/**************************************************************************/
typedef struct {
    int stroke;  //!< Absolute and properly constrainted target position of a
                 //!< move in steps
    int speed;   //!< Speed of a move in Steps/second
    int acceleration;  //!< Acceleration to get to speed or halt
    bool skip;  //!< no valid stroke, skip this set an query for the next -->
                //!< allows pauses between strokes
} motionParameter;

/**************************************************************************/
/*!
  @class Pattern
  @brief  Base class to derive your pattern from. Offers a unified set of
          functions to store all relevant paramteres. These function can be
          overridenid necessary. Pattern should be self-containted and not
          rely on any stepper/servo related properties. Internal book keeping
          is done in steps. The translation from real word units to steps is
          provided by the StrokeEngine. Also the sanity check whether motion
          parameters are physically possible are done by the StrokeEngine.
          Imposible motion commands are clipped, cropped or adjusted while
          still having a smooth appearance.
*/
/**************************************************************************/
class Pattern {
  public:
    //! Constructor
    /*!
      @param str String containing the name of a pattern
    */
    Pattern(const char *str) {
        // Bounded copy: a name longer than the buffer is cut short.
        strncpy(_name, str != nullptr ? str : "", sizeof(_name) - 1);
        _name[sizeof(_name) - 1] = '\0';
    }

    //! Virtual destructor for proper polymorphic cleanup
    virtual ~Pattern() = default;

    //! Set the time a normal stroke should take to complete
    /*!
      @param speed time of a full stroke in [sec]
    */
    virtual void setTimeOfStroke(float speed) { _timeOfStroke = speed; }

    //! Set the maximum stroke a pattern may have
    /*!
      @param stroke stroke distance in Steps
    */
    virtual void setStroke(int stroke) { _stroke = stroke; }

    //! Set the maximum depth a pattern may have
    /*!
      @param stroke stroke distance in Steps
    */
    virtual void setDepth(int depth) { _depth = depth; }

    //! Sensation is an additional parameter a pattern can take to alter its
    //! behaviour
    /*!
      @param sensation Arbitrary value from -100 to 100, with 0 beeing neutral
    */
    virtual void setSensation(float sensation) { _sensation = sensation; }

    //! Retrives the name of a pattern
    /*!
      @return c_string containing the name of a pattern
    */
    char *getName() { return _name; }

    //! Calculate the position of the next stroke based on the various
    //! parameters
    /*!
      @param index index of a stroke. Increments with every new stroke. A
      setting that arrives on the way asks for the same index once more: that
      is still the same stroke.
      @return Set of motion parameteres like speed, acceleration & position
    */
    virtual motionParameter nextTarget(unsigned int index) {
        _index = index;
        return _nextMove;
    }

    //! Communicates the maximum possible speed and acceleration limits of the
    //! machine to a pattern.
    /*!
      @param maxSpeed maximum speed which is possible. Higher speeds get
      truncated inside StrokeEngine anyway.
      @param maxAcceleration maximum possible acceleration. Get also truncated,
      if impossible.
      @param stepsPerMM
    */
    virtual void setSpeedLimit(unsigned int maxSpeed,
                               unsigned int maxAcceleration,
                               unsigned int stepsPerMM) {
        _maxSpeed = maxSpeed;
        _maxAcceleration = maxAcceleration;
        _stepsPerMM = stepsPerMM;
    }

  protected:
    // Until StrokeEngine hands over its settings, a pattern asked for a
    // target makes no stroke: no stroke length, no depth, and the stroke time
    // StrokeEngine uses at a speed setting of 0. No pattern divides by the
    // stroke or the depth.
    int _stroke = 0;
    int _depth = 0;
    float _timeOfStroke = 120.0f;
    float _sensation = 0.0;
    int _index = -1;
    char _name[STRING_LEN];
    motionParameter _nextMove = {0, 0, 0, false};
    int _startDelayMillis = 0;
    int _delayInMillis = 0;
    unsigned int _maxSpeed = 0;
    unsigned int _maxAcceleration = 0;
    unsigned int _stepsPerMM = 0;

    // Strokes play between here and the depth. One that is longer than the
    // depth is cut off at 0 by StrokeEngine: a pattern that plays a part of
    // the stroke takes that part of what is left.
    int _rear() const { return _stroke < _depth ? _depth - _stroke : 0; }
    int _window() const { return _depth - _rear(); }

    /*!
      @brief Start a delay timer which can be polled by calling
      _isStillDelayed(). Uses internally the millis()-function.
    */
    void _startDelay() { _startDelayMillis = millis(); }

    /*!
      @brief Update a delay timer which can be polled by calling
      _isStillDelayed(). Uses internally the millis()-function.
      @param delayInMillis delay in milliseconds
    */
    void _updateDelay(int delayInMillis) { _delayInMillis = delayInMillis; }

    /*!
      @brief Poll the state of a internal timer to create pauses between
      strokes. Uses internally the millis()-function.
      @return True, if the timer is running, false if it is expired.
    */
    bool _isStillDelayed() {
        return (millis() > (_startDelayMillis + _delayInMillis)) ? false : true;
    }
};

/**************************************************************************/
/*!
  @brief  Simple Stroke Pattern. It creates a trapezoidal stroke profile
  with 1/3 acceleration, 1/3 coasting, 1/3 deceleration. Sensation has
  no effect.
*/
/**************************************************************************/
class SimpleStroke : public Pattern {
  public:
    SimpleStroke(const char *str) : Pattern(str) {}

    void setTimeOfStroke(float speed = 0) {
        // In & Out have same time, so we need to divide by 2
        _timeOfStroke = 0.5 * speed;
    }

    motionParameter nextTarget(unsigned int index) {
        // maximum speed of the trapezoidal motion
        _nextMove.speed = int(1.5 * _stroke / _timeOfStroke);

        // acceleration to meet the profile
        _nextMove.acceleration = int(3.0 * _nextMove.speed / _timeOfStroke);

        // odd stroke is moving out
        if (index % 2) {
            _nextMove.stroke = _depth - _stroke;

            // even stroke is moving in
        } else {
            _nextMove.stroke = _depth;
        }

        _index = index;
        return _nextMove;
    }
};

/**************************************************************************/
/*!
  @brief  Simple pattern where the sensation value can change the speed
  ratio between in and out. Sensation > 0 make the in move faster (up to 5x)
  giving a hard pounding sensation. Values < 0 make the out move going
  faster. This gives a more pleasing sensation. The time for the overall
  stroke remains the same.
*/
/**************************************************************************/
class TeasingPounding : public Pattern {
  public:
    TeasingPounding(const char *str) : Pattern(str) {}
    void setSensation(float sensation) {
        _sensation = sensation;
        _updateStrokeTiming();
    }
    void setTimeOfStroke(float speed = 0) {
        _timeOfStroke = speed;
        _updateStrokeTiming();
    }
    motionParameter nextTarget(unsigned int index) {
        // odd stroke is moving out
        if (index % 2) {
            // maximum speed of the trapezoidal motion
            _nextMove.speed = int(1.5 * _stroke / _timeOfOutStroke);

            // acceleration to meet the profile
            _nextMove.acceleration =
                int(3.0 * float(_nextMove.speed) / _timeOfOutStroke);
            _nextMove.stroke = _depth - _stroke;
            // even stroke is moving in
        } else {
            // maximum speed of the trapezoidal motion
            _nextMove.speed = int(1.5 * _stroke / _timeOfInStroke);

            // acceleration to meet the profile
            _nextMove.acceleration =
                int(3.0 * float(_nextMove.speed) / _timeOfInStroke);
            _nextMove.stroke = _depth;
        }
        _index = index;
        return _nextMove;
    }

  protected:
    float _timeOfFastStroke = 1.0;
    float _timeOfInStroke = 1.0;
    float _timeOfOutStroke = 1.0;
    void _updateStrokeTiming() {
        // calculate the time it takes to complete the faster stroke
        // Division by 2 because reference is a half stroke
        _timeOfFastStroke = (0.5 * _timeOfStroke) /
                            fscale(0.0, 100.0, 1.0, 5.0, abs(_sensation), 0.0);
        // positive sensation, in is faster
        if (_sensation > 0.0) {
            _timeOfInStroke = _timeOfFastStroke;
            _timeOfOutStroke = _timeOfStroke - _timeOfFastStroke;
            // negative sensation, out is faster
        } else {
            _timeOfOutStroke = _timeOfFastStroke;
            _timeOfInStroke = _timeOfStroke - _timeOfFastStroke;
        }
#ifdef DEBUG_PATTERN
        Serial.println("TimeOfInStroke: " + String(_timeOfInStroke));
        Serial.println("TimeOfOutStroke: " + String(_timeOfOutStroke));
#endif
    }
};

/**************************************************************************/
/*!
  @brief  Robot Stroke Pattern. Sensation controls the acceleration of the
  stroke. Positive value increase acceleration until it is a constant speed
  motion (feels robotic). Neutral is equal to simple stroke (1/3, 1/3, 1/3).
  Negative reduces acceleration into a triangle profile.
*/
/**************************************************************************/
class RoboStroke : public Pattern {
  public:
    RoboStroke(const char *str) : Pattern(str) {}

    void setTimeOfStroke(float speed = 0) {
        // In & Out have same time, so we need to divide by 2
        _timeOfStroke = 0.5 * speed;
    }

    void setSensation(float sensation = 0) {
        _sensation = sensation;
        // scale sensation into the range [0.05, 0.5] where 0 = 1/3
        if (sensation >= 0) {
            _x = fscale(0.0, 100.0, 1.0 / 3.0, 0.5, sensation, 0.0);
        } else {
            _x = fscale(0.0, 100.0, 1.0 / 3.0, 0.05, -sensation, 0.0);
        }
#ifdef DEBUG_PATTERN
        Serial.println("Sensation:" + String(sensation, 0) + " --> " +
                       String(_x, 6));
#endif
    }

    motionParameter nextTarget(unsigned int index) {
        // maximum speed of the trapezoidal motion
        float speed = float(_stroke) / ((1 - _x) * _timeOfStroke);
        _nextMove.speed = int(speed);

        // acceleration to meet the profile
        _nextMove.acceleration = int(speed / (_x * _timeOfStroke));

        // odd stroke is moving out
        if (index % 2) {
            _nextMove.stroke = _depth - _stroke;

            // even stroke is moving in
        } else {
            _nextMove.stroke = _depth;
        }

        _index = index;
        return _nextMove;
    }

  protected:
    float _x = 1.0 / 3.0;
};

/**************************************************************************/
/*!
  @brief  Like Teasing or Pounding, but every second stroke is only half the
  depth. The sensation value can change the speed ratio between in and out.
  Sensation > 0 make the in move faster (up to 5x) giving a hard pounding
  sensation. Values < 0 make the out move going faster. This gives a more
  pleasing sensation. The time for the overall stroke remains the same for
  all strokes, even half ones.
*/
/**************************************************************************/
class HalfnHalf : public Pattern {
  public:
    HalfnHalf(const char *str) : Pattern(str) {}
    void setSensation(float sensation) {
        _sensation = sensation;
        _updateStrokeTiming();
    }
    void setTimeOfStroke(float speed = 0) {
        _timeOfStroke = speed;
        _updateStrokeTiming();
    }
    motionParameter nextTarget(unsigned int index) {
        // check if this is the very first
        if (index == 0) {
            // pattern started for the very fist time, so we start gentle with a
            // half move
            _half = true;
        } else if (index % 2 == 0 && int(index) != _index) {
            // every second move is half. A setting that arrives on the way
            // asks for the same index again: that is still the same move.
            _half = !_half;
        }

        // set-up the stroke length
        int stroke = _stroke;
        if (_half == true) {
            // half the stroke length
            stroke = _stroke / 2;
        }

        // odd stroke is moving out
        if (index % 2) {
            // maximum speed of the trapezoidal motion
            _nextMove.speed = int(1.5 * stroke / _timeOfOutStroke);

            // acceleration to meet the profile
            _nextMove.acceleration =
                int(3.0 * float(_nextMove.speed) / _timeOfOutStroke);
            _nextMove.stroke = _depth - _stroke;
            // even stroke is moving in
        } else {
            // maximum speed of the trapezoidal motion
            _nextMove.speed = int(1.5 * stroke / _timeOfInStroke);

            // acceleration to meet the profile
            _nextMove.acceleration =
                int(3.0 * float(_nextMove.speed) / _timeOfInStroke);
            _nextMove.stroke = _rear() + (_half ? _window() / 2 : _window());
        }
        _index = index;
        return _nextMove;
    }

  protected:
    float _timeOfFastStroke = 1.0;
    float _timeOfInStroke = 1.0;
    float _timeOfOutStroke = 1.0;
    bool _half = true;
    void _updateStrokeTiming() {
        // calculate the time it takes to complete the faster stroke
        // Division by 2 because reference is a half stroke
        _timeOfFastStroke = (0.5 * _timeOfStroke) /
                            fscale(0.0, 100.0, 1.0, 5.0, abs(_sensation), 0.0);
        // positive sensation, in is faster
        if (_sensation > 0.0) {
            _timeOfInStroke = _timeOfFastStroke;
            _timeOfOutStroke = _timeOfStroke - _timeOfFastStroke;
            // negative sensation, out is faster
        } else {
            _timeOfOutStroke = _timeOfFastStroke;
            _timeOfInStroke = _timeOfStroke - _timeOfFastStroke;
        }
#ifdef DEBUG_PATTERN
        Serial.println("TimeOfInStroke: " + String(_timeOfInStroke));
        Serial.println("TimeOfOutStroke: " + String(_timeOfOutStroke));
#endif
    }
};

/**************************************************************************/
/*!
  @brief  The insertion depth ramps up gradually with each stroke until it
  reaches its maximum. It then resets and restars. Sensations controls how
  many strokes there are in a ramp.
*/
/**************************************************************************/
class Deeper : public Pattern {
  public:
    Deeper(const char *str) : Pattern(str) {}

    void setTimeOfStroke(float speed = 0) {
        // In & Out have same time, so we need to divide by 2
        _timeOfStroke = 0.5 * speed;
    }

    void setSensation(float sensation) {
        _sensation = sensation;

        // maps sensation to useful values [2,22] with 12 beeing neutral
        if (sensation < 0) {
            _countStrokesForRamp = map(sensation, -100, 0, 2, 11);
        } else {
            _countStrokesForRamp = map(sensation, 0, 100, 11, 32);
        }
#ifdef DEBUG_PATTERN
        Serial.println("_countStrokesForRamp: " + String(_countStrokesForRamp));
#endif
    }

    motionParameter nextTarget(unsigned int index) {
        // Every stroke in goes one part deeper than the one before, and after
        // the deepest the ramp begins again. A new sensation changes the size
        // of the parts to come: the ramp goes on from the depth it has
        // reached. The same index once more is still the same stroke.
        if (index % 2 == 0 && int(index) != _index) {
            const float part = 1.0f / _countStrokesForRamp;
            _reached = index == 0 || _reached >= 1.0f ? part : _reached + part;
            if (_reached > 0.99f) _reached = 1.0f;
        }
        int amplitude = int(_stroke * _reached);
#ifdef DEBUG_PATTERN
        Serial.println("amplitude: " + String(amplitude));
#endif

        // maximum speed of the trapezoidal motion
        _nextMove.speed = int(1.5 * amplitude / _timeOfStroke);

        // acceleration to meet the profile
        _nextMove.acceleration = int(3.0 * _nextMove.speed / _timeOfStroke);

        // odd stroke is moving out
        if (index % 2) {
            _nextMove.stroke = _depth - _stroke;

            // even stroke is moving in
        } else {
            _nextMove.stroke = _rear() + int(_window() * _reached);
        }

        _index = index;
        return _nextMove;
    }

  protected:
    int _countStrokesForRamp = 2;
    // The part of the stroke that the last stroke in went. At 1 the next one
    // begins a ramp.
    float _reached = 1.0f;
};

/**************************************************************************/
/*!
  @brief  Pauses between a series of strokes.
  The number of strokes ramps from 1 stroke to 5 strokes and back. Sensation
  changes the length of the pauses between stroke series.
*/
/**************************************************************************/
class StopNGo : public Pattern {
  public:
    StopNGo(const char *str) : Pattern(str) {}

    void setTimeOfStroke(float speed = 0) {
        // In & Out have same time, so we need to divide by 2
        _timeOfStroke = 0.5 * speed;
    }

    void setSensation(float sensation) {
        _sensation = sensation;

        // maps sensation to a delay from 100ms to 10 sec
        _updateDelay(map(sensation, -100, 100, 100, 10000));
    }

    motionParameter nextTarget(unsigned int index) {
        // maximum speed of the trapezoidal motion
        _nextMove.speed = int(1.5 * _stroke / _timeOfStroke);

        // acceleration to meet the profile
        _nextMove.acceleration = int(3.0 * _nextMove.speed / _timeOfStroke);

        // A setting that arrives on the way asks for the running move once
        // more. The move takes the setting, but it is no new stroke.
        if (int(index) == _index && _nextMove.skip == false) {
            _nextMove.stroke = index % 2 ? _depth - _stroke : _depth;
            return _nextMove;
        }

        // adds a delay after each series of strokes. A longer delay set in
        // the middle of a series is for the next pause and stops nothing now.
        if (_isPausing) _isPausing = _isStillDelayed();
        if (_isPausing == false) {
            // odd stroke is moving out
            if (index % 2) {
                _nextMove.stroke = _depth - _stroke;

                if (_strokeIndex >= _strokeSeriesIndex) {
                    // Reset stroke index to 1
                    _strokeIndex = 0;

                    // change count direction once we reached the maximum number
                    // of strokes
                    if (_strokeSeriesIndex >= _numberOfStrokes) {
                        _countStrokesUp = false;
                    }

                    // change count direction once we reached one stroke
                    // counting down
                    if (_strokeSeriesIndex <= 1) {
                        _countStrokesUp = true;
                    }

                    // increment or decrement strokes counter
                    if (_countStrokesUp == true) {
                        _strokeSeriesIndex++;
                    } else {
                        _strokeSeriesIndex--;
                    }

                    // start delay after having moved out
                    _startDelay();
                    _isPausing = true;
                }

                // even stroke is moving in
            } else {
                _nextMove.stroke = _depth;
                // Increment stroke index by one
                _strokeIndex++;
            }
            _nextMove.skip = false;
        } else {
            _nextMove.skip = true;
        }

        _index = index;

        return _nextMove;
    }

  protected:
    int _numberOfStrokes = 5;
    int _strokeSeriesIndex = 1;
    int _strokeIndex = 0;
    bool _countStrokesUp = true;
    bool _isPausing = false;
};

/**************************************************************************/
/*!
  @brief  Sensation reduces the effective stroke length while keeping the
  stroke speed constant to the full stroke. This creates interesting
  vibrational pattern at higher sensation values. With positive sensation the
  strokes will wander towards the front, with negative values towards the back.
*/
/**************************************************************************/
class Insist : public Pattern {
  public:
    Insist(const char *str) : Pattern(str) {}

    void setSensation(float sensation) {
        _sensation = sensation;

        // make invert sensation and make into a fraction of the stroke distance
        _strokeFraction = (100 - abs(sensation)) / 100.0f;

        _strokeInFront = (sensation > 0) ? true : false;

        _updateStrokeTiming();
    }

    void setTimeOfStroke(float speed = 0) {
        // In & Out have same time, so we need to divide by 2
        _timeOfStroke = 0.5 * speed;
        _updateStrokeTiming();
    }

    void setDepth(int depth) {
        _depth = depth;
        _updateStrokeTiming();
    }

    void setStroke(int stroke) {
        _stroke = stroke;
        _updateStrokeTiming();
    }

    motionParameter nextTarget(unsigned int index) {
        // acceleration & speed to meet the profile
        _nextMove.acceleration = _acceleration;
        _nextMove.speed = _speed;

        if (_strokeInFront) {
            // odd stroke is moving out
            if (index % 2) {
                _nextMove.stroke = _depth - _realStroke;

                // even stroke is moving in
            } else {
                _nextMove.stroke = _depth;
            }

        } else {
            // odd stroke is moving out
            if (index % 2) {
                _nextMove.stroke = _rear();

                // even stroke is moving in
            } else {
                _nextMove.stroke = _rear() + _realStroke;
            }
        }

        _index = index;

        return _nextMove;
    }

  protected:
    int _speed = 0;
    int _acceleration = 0;
    int _realStroke = 0;
    float _strokeFraction = 1.0;
    bool _strokeInFront = false;
    void _updateStrokeTiming() {
        // maximum speed of the longest trapezoidal motion (full stroke)
        _speed = int(1.5 * _stroke / _timeOfStroke);

        // Acceleration to hold 1/3 profile with fractional strokes. At either
        // end of the sensation no stroke is left to divide by: the move that
        // still leads there is made like a full stroke.
        const float fraction = _strokeFraction > 0 ? _strokeFraction : 1.0f;
        _acceleration = int(3.0 * _speed / (_timeOfStroke * fraction));

        // Calculate fractional stroke length
        _realStroke = int((float)_window() * _strokeFraction);
    }
};
