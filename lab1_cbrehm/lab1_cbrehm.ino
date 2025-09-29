//Name: Edoardo Sarda
//Course Name: EGRS215
//Date: 4/19/2023 -- Modified 09/11/25 by Cole Brehm
//Sketch Name: FirstMove

#include "firstMove.h"
#include "detect.h"

//Function name: setup
//Return: void
//Passed: void
//Purpose: Runs at beginning of program and sets up serial monitor, servos, encoders and ....(add whatever necessary)
void setup() {
  delay(2500);
  Serial.begin(9600);
  pinMode(3,OUTPUT);
  //Encoder and motor setup
  Romi32U4Encoders::init();
  Romi32U4Motors::setSpeeds(0, 0);

  //ADD YOUR CODE HERE
  

}

//Function name: loop
//Return: void
//Passed: void
//Purpose: Loops continuously. ...(add whatever necessary for the application)
void loop() {
  //ADD YOUR CODE HERE
  Forward(0,0);


}

