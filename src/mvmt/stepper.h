#ifndef STEPPER_H_
#define STEPPER_H_

#include <FastAccelStepper.h>

/**
 * @brief A class that wraps FastAccelStepper for interruption of the movement.
 */
class Stepper {
public:
  /* Defined enumeration for clarity. */
  enum Direction { Forward = 1, Backward = -1 };

private:
  FastAccelStepper *hdl_;
  int32_t current_, end_;
  bool stopped_;
  int32_t currentReq_;

public:
  /* Defined speed and accelerations for the stepper. */
  static const uint16_t SPEED_HZ = 3000;
  static const uint16_t STEP_ACCEL = 2000;

  Stepper(FastAccelStepperEngine *engine, uint8_t stepPin, uint8_t dirPin);
  /* Uninitialized */
  Stepper();

  /**
   * @brief Gets the direction of the currently requested movement.
   * @return Either forward or backward depending on the direction.
   */
  Direction direction() const;

  /* See MovementHandler documentation for methods below. */
  void stop();
  void resume();
  bool isStopped() const;
  void move(int32_t steps);

  /* Return -1 if no request has been processed. It's the ID of the request. */
  int32_t currentRequest() const;

  /* Position of the inner fast accel stepper. */
  int32_t position() const;

  bool finished();
};

#endif /* STEPPER_H_ */
