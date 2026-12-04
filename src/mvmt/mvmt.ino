#include "mvmthdl.h"
#include "stepper.h"
#include <Arduino.h>

MovementHandler hdl = MovementHandler();
int coter = 1;
void setup() {
  Serial.begin(115200);
  pinMode(22, INPUT_PULLUP);
  coter = digitalRead(22) == 0 ? 1 : -1;
  // setup_pince();
  while (!Serial)
    ;
  pinMode(14, OUTPUT);
  pinMode(27, OUTPUT);
  pinMode(13, OUTPUT);
  // pinMode(25, OUTPUT);
  // pinMode(26, OUTPUT);
}

struct Coo {
  float x;
  float y;
  Stepper::Direction dir;
};

bool done = false;
using Stepper::Forward, Stepper::Backward;
static const Coo coos[] = {
    {0.0, 92.9, Forward},        {-17.5, 92.9, Forward},
    {-17.5, 25.1, Backward},     {-17.5, 46.4, Forward},
    {20.9253, 145.97, Forward},  {91.206, 145.97, Backward},
    {77.0603, 145.97, Forward},  {17.4963, 93.9283, Forward},
    {92.276, 93.9283, Backward}, {-4.0, 93.9, Forward},
    {-4.0, -4.0, Backward}};
void loop() {

  if (!done) {
    done = true;
    if (false)
      for (int i = 0; i < 11; i++)
        hdl.goTo(coos[i].x * coter, coos[i].y, coos[i].dir);

    // hdl.goTo(5.0, 5.0);
    // hdl.goTo(0.0, 5.0);
    // hdl.movePiston(true);
    // hdl.goTo(0.0, 0.0);
    // hdl.movePiston(false);
    // hdl.rotateTo(90.0);
    hdl.goTo(coter * 0.0, 97.4, Forward);
    hdl.goTo(coter * -18.6, 97.4, Forward);
    hdl.goTo(coter * -18.6, 38.7, Backward);
    hdl.goTo(coter * -18.6, 45.0, Forward);
    hdl.goTo(coter * 38.3, 163.2, Forward);
    hdl.goTo(coter * 91.68, 169.2, Forward);
    hdl.goTo(coter * 89.0, 169.2, Backward);
    hdl.goTo(coter * -0.53, 173.0, Backward);
    hdl.goTo(coter * -29.4, 173.0, Backward);
    hdl.movePiston(true);
    hdl.goTo(coter * -20, 173.0, Forward);
    hdl.goTo(coter * 35, 172.5, Forward);
    hdl.movePiston(false);
    hdl.goTo(coter * 40.1,108.2,Forward);
    hdl.goTo(coter * 90.9,108.2,Forward);
    hdl.goTo(coter * -0.2,108.2,Backward);
    hdl.goTo(coter * -0.2,14.3,Forward);
  }

  hdl.process();
}
