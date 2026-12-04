#ifndef REQ_H_
#define REQ_H_
#include <cstdint>
#include <variant>

static constexpr uint16_t STEPS_PER_ROTATION = 200;
static constexpr uint16_t MICROSTEPS = 8;
static constexpr float WHEEL_DIAMETER = 7.32;
static constexpr float WHEEL_DISTANCE = 18.5;

/* Forward definition. */
class MovementHandler;
enum class MvmtKind {
  Rotation, /* Steps are of the same size. */
  Translation
};

int leftFactor(MvmtKind k);

struct Steps {
  MvmtKind k;
  std::int32_t n;
};

struct Move {
  MvmtKind k;
  float by;

  Steps toSteps() const;
};

/* These one can't be directly calculated. */
struct GoTo {
  float x, y;
};

struct RotateTo {
  float degrees;
};

enum class ClawAction { Open, Close };
enum class PistonAction { Deploy, Retract };

struct Delay {
  uint32_t ms;
};

/* This will be clearer than "using Request = ..." */
struct Request {
  std::variant<Steps, Move, GoTo, RotateTo, ClawAction, Delay, PistonAction>
      req;
};

#endif /* REQ_H_ */
