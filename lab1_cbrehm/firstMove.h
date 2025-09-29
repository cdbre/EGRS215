//Name: Edoardo Sarda
//Course Name: EGRS215
//Date: 4/19/2023 -- Modified 09/11/25 by Cole Brehm
//Header File Name: FirstMove.h

//////////////////////
// DONT CHANGE
//////////////////////

// header declaration
#ifndef FIRSTMOVE_H
#define FIRSTMOVE_H

// included header files
#include <Servo.h>
#include <Romi32U4Motors.h>
#include <Romi32U4Encoders.h>
#include <Arduino.h>
#include "detect.h"
#include <Romi32U4.h>

// function prototypes
void Forward(double x_ref, double y_ref);

void Backward(double x_ref, double y_ref);

void Heading(double psi_ref);

void Drive(double v, double omega);

void DeadReckoning();

int irDetect(int irLedPin, int irReceiverPin, long frequency);

int irDistance(int irLedPin, int irReceiverPin);

#endif