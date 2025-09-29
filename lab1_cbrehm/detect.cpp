//Name: Edoardo Sarda
//Course Name: EGRS215
//Date: 4/19/2023 -- Modified 09/11/25 by Cole Brehm
//cpp File Name: detect.cpp

// included header file
#include "detect.h"

//Lab number
const int lab_num = 0;

//Function name: Detect
//Return: true (object detected --> robot will stop Forward motion), false (object not detected will not stop Forward motion)
//Passed: void
//Purpose: General custom function to stop the robot from continuing the forward motion based on a condition (e.g. whiskers pressed, Infrared detected object, etc.)
bool Detect() {
  //add condition to stop forward motion. An example of such is given below.
  if (digitalRead(3)) {
    return true;    //object detected --> robot will stop Forward motion
  }
  else{
    return false;   //object not detected will not stop Forward motion
  }
  return false;
}