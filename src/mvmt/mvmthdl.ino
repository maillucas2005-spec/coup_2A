#include "detector.h"
#include "esp32-hal-gpio.h"
#include "esp32-hal.h"
#include "mvmthdl.h"
#include "req.h"
#include "stepper.h"
#include <cmath>
#include <variant>

MovementHandler::MovementHandler() {
  engine_ = FastAccelStepperEngine();
  engine_.init();
  stepperL_ = Stepper(&engine_, 16, 4);
  stepperR_ = Stepper(&engine_, 5, 17);
  curDetector_ = 0;
  detectors_ = {Detector(34), Detector(36, true), Detector(35),
                Detector(39, true)};
  lastPing_ = 0;
  curRequest_ = -1;
  pinMode(DEPLOY_PIN, OUTPUT);
  pinMode(RETRACT_PIN, OUTPUT);
}

bool MovementHandler::frontDetector(uint8_t index) { return index < 2; }

int32_t MovementHandler::distToSteps(float dist) {
  constexpr float wheel_perimeter = M_PI * WHEEL_DIAMETER;
  constexpr float dstep = wheel_perimeter / STEPS_PER_ROTATION;
  float steps = dist / dstep;
  return roundf(steps);
}

/* Can be used when the robot is stopped during its movement.
 * Shouldn't be used with rotation though. */
float MovementHandler::stepsToDist(int32_t steps) {
  constexpr float wheel_perimeter = M_PI * WHEEL_DIAMETER;
  constexpr float dstep = wheel_perimeter / STEPS_PER_ROTATION;
  return (float)steps * dstep;
}

void MovementHandler::moveSteps(int32_t steps) {
  steps *= MICROSTEPS;
  reqs_.emplace_back(Steps{MvmtKind::Translation, steps});
}

void MovementHandler::rotateSteps(int32_t steps) {
  steps *= MICROSTEPS;
  reqs_.emplace_back(Steps{MvmtKind::Rotation, steps});
}

void MovementHandler::moveDist(float dist, bool update) {
  if (update) {
    posX_ += dist * std::cosf(angle_ac * M_PI / 180.f);
    posY_ += dist * std::sinf(angle_ac * M_PI / 180.f);
  }
  moveSteps(distToSteps(dist));
}

void MovementHandler::rotate(float angle, bool update) {
  /* Convert the angle to a distance to be traveled by the bot. */
  float perimeter = WHEEL_DISTANCE * 2.0 * M_PI;
  float dist = perimeter / 2.0 * (angle / 360.0);
  int32_t steps = distToSteps(dist);
  if (update)
    angle_ac += angle;
  rotateSteps(steps);
}

float sign(float x) { return 1 - 2 * std::signbit(x); }
void MovementHandler::rotateTo(float angle_aim, Stepper::Direction dir) {
  angle_aim = 90.f - angle_aim;
  angle_aim += 180.0f * (dir == Stepper::Backward);
  float rotation = std::fmodf(angle_aim - angle_ac, 360.f);
  if (std::fabs(rotation) > 180.0)
    rotation -= 360.f * sign(rotation);
  rotate(rotation, false);
  angle_ac += rotation;
}

float MovementHandler::calcRotation(float dx, float dy) {
  float delta_angle = 0.0;
  /* Check for negligible distances. */
  if (std::fabs(dx) > MOVE_MIN_DIST || std::fabs(dy) > MOVE_MIN_DIST) {
    delta_angle = std::atanf(dy / dx) * (180.0 / M_PI);
    if (signbit(dx))
      delta_angle -= 180.0;
  }
  return delta_angle;
}

void MovementHandler::goTo(float xAim, float yAim, Stepper::Direction dir) {
  float dx = xAim - posX_;
  float dy = yAim - posY_;

  float angle = calcRotation(dx, dy);
  rotateTo(angle, dir);
  float inv = dir == Stepper::Backward ? -1.f : 1.f;
  moveDist(inv * std::sqrt(dx * dx + dy * dy), false);
  posX_ = xAim;
  posY_ = yAim;
}
void MovementHandler::stop() {
  stepperL_.stop();
  stepperR_.stop();
}

void MovementHandler::resume() {
  stepperL_.resume();
  stepperR_.resume();
}

uint32_t MovementHandler::leftInQueue() const {
  return reqs_.size() - curRequest_ - 1;
}

void MovementHandler::process() {
  /* TODO: Find another condition than a finished stepper. */
  const uint64_t now = millis();
  if (finishedReq(now) && leftInQueue() != 0) {
    curRequest_++;
    Request r = reqs_[curRequest_];
    // Serial.printf("launching req #%d\r\n", curRequest_);
    /* Used to check on r kind. */
    std::visit(
        [this, now](auto &&arg) {
          using T = std::decay_t<decltype(arg)>;
          if constexpr (std::is_same<T, Steps>()) {
            Steps &s = arg;
            stepperL_.move(s.n * leftFactor(s.k));
            stepperR_.move(s.n);
          } else if constexpr (std::is_same<T, ClawAction>()) {
            delayStart_ = now;
          } else if constexpr (std::is_same<T, Delay>()) {
            Delay &d = arg;
            delayStart_ = now;
          } else if constexpr (std::is_same<T, PistonAction>()) {
            PistonAction p = arg;
            delayStart_ = now;
            uint8_t highPin =
                p == PistonAction::Deploy ? DEPLOY_PIN : RETRACT_PIN;
            uint8_t lowPin =
                p == PistonAction::Deploy ? RETRACT_PIN : DEPLOY_PIN;
            digitalWrite(highPin, HIGH);
            digitalWrite(lowPin, LOW);
          }
        },
        r.req);
  }
  cycleDetector(now);
  handleCollisions();
  maybeResume();
  resetCollisions();
  timeOut(now);
}

bool MovementHandler::isStopped() const {
  return stepperL_.isStopped() && stepperR_.isStopped();
}

using Direction = Stepper::Direction;
Stepper::Direction MovementHandler::direction() const {
  if (stepperL_.direction() == Direction::Forward &&
      stepperR_.direction() == Direction::Backward) {
    return Direction::Backward;
  } else
    return Direction::Forward;
}

void MovementHandler::cycleDetector(const uint64_t now) {
  /* Asynchronous way of updating the detectors. */
  if (now >= lastPing_ + DETECTOR_DELAY_MS) {
    lastPing_ = now;
    float dbg = detectors_[curDetector_].getDistance();
    curDetector_ = (curDetector_ + 1) % detectors_.size();
  }
}

void MovementHandler::handleCollisions() {
  for (uint8_t i = 0; i < 4; i++) {
    // Serial.printf("%f ", detectors_[i].cachedDistance());
    if (!detectors_[i].hasCollision())
      continue;

    if (frontDetector(i) && direction() == Stepper::Forward) {
      frontCollision_ = true;
      stop();
    } else if (!frontDetector(i) && direction() == Stepper::Backward) {
      backCollision_ = true;
      stop();
    }
  }
}

void MovementHandler::resetCollisions() {
  /* Used to actualize them again. */
  frontCollision_ = false;
  backCollision_ = false;
}

void MovementHandler::maybeResume() {
  if (!frontCollision_ && direction() == Stepper::Forward)
    resume();
  if (!backCollision_ && direction() == Stepper::Backward)
    resume();
}

void MovementHandler::startTimer() {
  if (startTime_ == 0)
    startTime_ = millis();
}

void MovementHandler::timeOut(const uint64_t now) {
  if (now >= startTime_ + TIMEOUT_MS) {
    while (true)
      ;
  }
}

void MovementHandler::movePiston(bool deploy) {
  PistonAction p = deploy ? PistonAction::Deploy : PistonAction::Retract;
  reqs_.emplace_back(p);
}

void MovementHandler::wait(uint32_t ms) {
  Delay d = {ms};
  reqs_.emplace_back(d);
}

bool MovementHandler::finishedReq(uint64_t now) {
  if (curRequest_ < 0 || curRequest_ >= reqs_.size())
    return true;
  Request r = reqs_[curRequest_];
  bool res = std::visit(
      [this, now](auto &&arg) {
        using T = std::decay_t<decltype(arg)>;
        if constexpr (std::is_same<T, Steps>()) {
          return stepperL_.finished();
        } else if constexpr (std::is_same<T, Delay>()) {
          Delay &d = arg;
          return now >= delayStart_ + d.ms;
        } else if constexpr (std::is_same<T, ClawAction>()) {
          return now >= delayStart_ + 1000;
        } else if constexpr (std::is_same<T, PistonAction>()) {
          bool cond = now >= delayStart_ + 2000;
          if (cond) {
            digitalWrite(DEPLOY_PIN, LOW);
            digitalWrite(RETRACT_PIN, LOW);
          }
          return cond;
        } else {
          return true;
        }
      },
      r.req);
  return res;
}
