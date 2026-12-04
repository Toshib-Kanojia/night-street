// The numbers on the garage's spec sheet, worked out from the same PhysCarSetup the physics is built from (so every part
// that changes the car changes them): peak power, cornering grip, weight, top speed and the 0-100 km/h time.
// They are estimates from a straight-line model of the drivetrain (carstats.cpp), not measurements of the physics.
#pragma once
struct PhysCarSetup;
struct CarStats { float ps = 0, grip = 0, kg = 0, top = 0, t100 = 0; };   // PS, lateral g at 100 km/h, kg, km/h, seconds
CarStats carStats(const PhysCarSetup &s);
