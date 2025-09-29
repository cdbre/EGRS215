//Name: Edoardo Sarda
//Course Name: EGRS215
//Date: 4/19/2023 -- Modified 09/11/25 by Cole Brehm
//cpp File Name: FirstMove.cpp

//////////////////////
// DONT CHANGE
//////////////////////

//included header files
#include "firstMove.h"
#include "detect.h"

//CONSTANTS
double ECNT_2_REV = 1437.09;  //Number of encoder counts per revolution
double WHEEL_R = 35 / 25.4;   //Radius of wheel in inches
double L = 5.521;             //Distance between wheels in inches

//GLOBAL VARIABLES
//MR starting pose
double x = 0.0;
double y = 0.0;
double psi = 0;

//Controller Gains
double Kw = 7;  //turning speed gain
double Kv = 5;  //forward speed gain

//Desired linear and angular velocities (in inches/sec and rad/sec)
double w_des = 0.0;
double v_des = 0.0;

//Maximum linear and angular velocities (in inches/sec and rad/sec)
//Experimentally obtained. Higher velocities did not perform as well. Can adjust as needed
double v_max = 25;  //meaningless (should be 25)
double w_max = 18;  //meaningless (should be 18)

//Time
int Ts = 50;  //Position update rate

//Encoder Feedback
int16_t LeftEncoder_Cnt = 0;   //Left encoder counts
int16_t RightEncoder_Cnt = 0;  //Right encoder counts

//LEDs
const int led_left = 12;   //Pin 12 used for left LED
const int led_right = 13;  //Pin 13 used for right LED
const int led_3 = 2;       //Pin 2 used for 3rd LED

//Whiskers and IRreceiver
const int whiskerIR_left = 3;   //Pin 3 is used to detect when an object is on the left side of the robot (right mounted whisker is pressed or IR sensor sees light return)
const int whiskerIR_right = 5;  //Pin 5 is used to detect when an object is on the right side of the robot (left mounted whisker is pressed or IR sensor sees light return)

//IR emitter (LED)
const int IRled_left_US = 1;   //Pin 1 is used to emit IR light on the left side of the robot or for the push button
const int IRled_right_PB = 0;  //Pin 0 is used to emit IR light on the right side of the robot or for the ultrasonic pinger

//Pushbuttons connected internally in the Romi
const int PB_A = 14;          //Pin 14 is used for push button labled A on the board
const int PB_B = 30;          //Pin 30 is used for push button labled B on the board
const int PB_C = 17;          //Pin 17 is used for push button labled C on the board

//Other pins connected internally in the Romi and respective functions
//Pin 6 is connected to the buzzer
//Pin 7, 8 are connected to the encoders for position feedback
//Pin 9,10 are connected to the servos for speed control
//Pin 15,16 are connectred to the sevos for direction control

//Miscellaeous
int k = 0;    //Counter
int dir = 0;  //Direction variable. 0 = Forward, 1 = Backward

//Function name: Forward
//Return: void
//Passed: x_ref, y_ref - desired MR position in (x,y). Units are inches.
//Purpose: Moves MR forward to specified position
void Forward(double x_ref, double y_ref) {
  //Condition to check if MR is requested to drive forward infinitely (forever)
  bool foreverFwd = false;
  if ((x_ref == 0) && (y_ref == 0)) {
    foreverFwd = true;
    x_ref = x + 10;  //Place x_ref 10 inches in front of whereever the robot is, so the robot starts moving
  }

  //Loop until MR is within 1 inch of desired position
  while (sqrt(pow((y_ref - y), 2) + pow((x_ref - x), 2)) > 1) {
    //Reference heading
    double psi_ref = atan2((y_ref - y), (x_ref - x));
    //PI Wrap
    while (psi_ref > PI) {
      psi_ref = psi_ref - (2 * PI);
    }
    while (psi_ref < -PI) {
      psi_ref = psi_ref + (2 * PI);
    }

    //Control Outputs
    w_des = Kw * (psi_ref - psi);                                  //Control output 1: desired angular velocity
    v_des = Kv * sqrt(pow((y_ref - y), 2) + pow((x_ref - x), 2));  //Control output 2: desired linear velocity

    //Speed thresholds
    if (v_des > v_max) {
      v_des = v_max;
    } else if (v_des < -v_max) {
      v_des = -v_max;
    }
    //Angular velocity thresholds
    if (w_des > w_max) {
      w_des = w_max;
    } else if (w_des < -w_max) {
      w_des = -w_max;
    }

    dir = 0;                      //Forward
    Drive(v_des, w_des);          //Odometry and PWM calculations
    DeadReckoning();  //MR position estimate using encoder feedback

    //if requested to move forward forever, make x_ref 10 inches in front of whereever the robot is
    if (foreverFwd == true)
      x_ref = 10 + x;
    ///////////////////////////////////////////////
    //if an object is detected, then stop motion immediately, by setting desired pose = to actual pose.
    //the detection method is based on lab_num(4-->whiskers, 5-->whiskers and push button, 6-->IR, 8-->US)
    //if an invalif lab_num is sent (default), nothing will be detected (always false
    if (Detect()) {
      x_ref = x;
      y_ref = y;
      psi_ref = psi;
    }
    ////////////////////////////////////////////////////////////////////////////////////////
  }

  //Reset variables
  x = 0.0;
  y = 0.0;
  psi = 0.0;

  LeftEncoder_Cnt = Romi32U4Encoders::getCountsAndResetLeft();
  RightEncoder_Cnt = Romi32U4Encoders::getCountsAndResetRight();
  Romi32U4Motors::setSpeeds(0, 0);  //Stop

}  //End of Forward

//Function name: Backward
//Return: void
//Passed: x_ref, y_ref - desired MR position in (x,y). Units are inches.
//Purpose: Moves MR backward to specified position
void Backward(double x_ref, double y_ref) {
  //Negate to drive backwards
  x_ref = -x_ref;
  y_ref = -y_ref;

  //Loop until MR is within 1 inch of desired position
  while (sqrt(pow((y_ref - y), 2) + pow((x_ref - x), 2)) > 1) {
    //Reference heading
    double psi_ref = atan2((y_ref - y), (x_ref - x)) + PI;
    //PI Wrap
    while (psi_ref > PI) {
      psi_ref = psi_ref - (2 * PI);
    }
    while (psi_ref < -PI) {
      psi_ref = psi_ref + (2 * PI);
    }

    //Control Outputs
    w_des = Kw * (psi_ref - psi);                                   //Control output 1: desired angular velocity
    v_des = -Kv * sqrt(pow((y_ref - y), 2) + pow((x_ref - x), 2));  //Control output 2: desired linear velocity

    //Speed thresholds
    if (v_des > v_max) {
      v_des = v_max;
    } else if (v_des < -v_max) {
      v_des = -v_max;
    }
    //Angular velocity thresholds
    if (w_des > w_max) {
      w_des = w_max;
    } else if (w_des < -w_max) {
      w_des = -w_max;
    }

    dir = 1;                      //Backward
    Drive(v_des, w_des);          //Odometry and PWM calculations
    DeadReckoning();  //MR position estimate using encoder feedback
  }

  //Reset variables
  x = 0.0;
  y = 0.0;
  psi = 0.0;

  LeftEncoder_Cnt = Romi32U4Encoders::getCountsAndResetLeft();
  RightEncoder_Cnt = Romi32U4Encoders::getCountsAndResetRight();
  Romi32U4Motors::setSpeeds(0, 0);  //Stop

}  //End of Backward

// heading
void Heading(double psi_ref) {
  double Kw_new;                   //adjusted proportional gain for angular speed
  psi_ref = psi_ref * (PI / 180);  //Convert to radians

  //PI Wrap
  while (psi_ref > PI) {
    psi_ref = psi_ref - (2 * PI);
  }
  while (psi_ref < -PI) {
    psi_ref = psi_ref + (2 * PI);
  }

  //adjust proportional gain for large rotations! Larger rotations require lower gain
  if ((psi_ref > PI / 2) || (psi_ref < -PI / 2))
    Kw_new = Kw - 2;
  else
    Kw_new = Kw;

  //Loop until MR is within 0.07 rad of desired orientation
  while (abs(psi_ref - psi) > 0.07) {

    //Control Outputs
    w_des = Kw_new * (psi_ref - psi);

    //Angular velocity thresholds
    if (w_des > w_max) {
      w_des = w_max;
    } else if (w_des < -w_max) {
      w_des = -w_max;
    }

    Drive(0, w_des);
    DeadReckoning();
  }

  //Reset variables
  x = 0.0;
  y = 0.0;
  psi = 0.0;

  LeftEncoder_Cnt = Romi32U4Encoders::getCountsAndResetLeft();
  RightEncoder_Cnt = Romi32U4Encoders::getCountsAndResetRight();
  Romi32U4Motors::setSpeeds(0, 0);  //Stop
} // end heading

//Function name: Drive
//Return: void
//Passed: v, omega - desired linear and angular velocities. Units are in/s and rad/s respectively
//Purpose: Sets speed values based on desired velocities
void Drive(double v, double omega) {
  //LOCAL VARIABLES
  double omegaL, omegaR;                               //Angular velocities
  double R;                                            //Turning Radius
  double spdL_avg = 0.0, spdR_avg = 0.0;               //Average speed values over time
  double spdL[10] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };  //Left wheel speed array
  double spdR[10] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };  //Right wheel speed array

  //Initializing speed vectors based on direction
  if (dir == 0) {
    for (int m = 0; m < 10; m++) {
      spdL[m] = 140;
      spdR[m] = 140;
    }
  } else if (dir == 1) {
    for (int m = 0; m < 10; m++) {
      spdL[m] = -140;
      spdR[m] = -140;
    }
  }

  //Speed Calculations
  //  Case 1: Omega is not 0
  //  Case 2: Omega is approximately 0
  if (abs(omega) >= 0.0001) {
    R = v / omega;

    //Rotational velocity RPM calculations
    omegaL = omega * (R - L / 2) * 60.0 / (2 * PI * WHEEL_R);  //Left wheel
    omegaR = omega * (R + L / 2) * 60.0 / (2 * PI * WHEEL_R);  //Right wheel

    //Calculate speed values to pass to setSpeeds function
    //******************    UPDATE FOLLOWING COEFFICIENTS WITH DATA FOR YOUR MR *******************************
    spdL[k] = 1.4718 * omegaL - 0.94;
    spdR[k] = 1.4689 * omegaR + 4.8902;
    //**********************************************************************************************************
  } else {
    //Setting speed value based on previous speed values
    for (int j = 0; j < 10; j = j + 1) {
      spdL_avg = spdL_avg + spdL[j];
      spdR_avg = spdR_avg + spdR[j];
    }
    spdL[k] = spdL_avg / 10;
    spdR[k] = spdR_avg / 10;
  }

  //Speed Thresholds based on control signal obtained experimentally (see excell spreadsheet)
  if (abs(spdL[k]) > abs(spdR[k])) {  //left is dominant
    if (spdL[k] > 300) {
      spdR[k] = 300 * spdR[k] / spdL[k];
      spdL[k] = 300;
    } else if (spdL[k] < -300) {
      spdR[k] = -300 * spdR[k] / spdL[k];
      spdL[k] = -300;
    }
  } else {  //right is dominant
    if (spdR[k] > 300) {
      spdL[k] = 300 * spdL[k] / spdR[k];
      spdR[k] = 300;
    } else if (spdR[k] < -300) {
      spdL[k] = -300 * spdL[k] / spdR[k];
      spdR[k] = -300;
    }
  }

  Romi32U4Motors::setSpeeds(spdL[k], spdR[k]);  //Set speeds

  Serial.println(spdL[k]);
  Serial.println(spdR[k]);
  //Update Counter
  k = k + 1;
  if (k > 9) {
    k = 0;
  }

  delay(Ts);  //Update rate

}  //End of Drive

//Function name: DeadReckoning
//Return: void
//Passed: v, omega - desired linear and angular velocities. Units are in/s and rad/s respectively
//Purpose: Obtain position estimate using encoder feedback
void DeadReckoning() {
  //LOCAL VARIABLES
  double alpha_L, alpha_R;
  double d_L, d_R;
  double d_psi, d_D;

  //Encoder Feedback
  LeftEncoder_Cnt = Romi32U4Encoders::getCountsAndResetLeft();
  RightEncoder_Cnt = Romi32U4Encoders::getCountsAndResetRight();

  //How far the wheel rotated in this iteration
  alpha_L = (LeftEncoder_Cnt / ECNT_2_REV) * 2 * PI;
  alpha_R = (RightEncoder_Cnt / ECNT_2_REV) * 2 * PI;

  //Distance and rotation traversed in this iteration
  d_L = alpha_L * (WHEEL_R);
  d_R = alpha_R * (WHEEL_R);
  d_psi = (d_R - d_L) / L;
  d_D = (d_R + d_L) / 2;

  //Pose estimate
  psi = psi + d_psi;
  x = x + (d_D / Ts) * cos(psi) * Ts;
  y = y + (d_D / Ts) * sin(psi) * Ts;

  //Ensure psi is between -180 and 180 degrees
  while (psi > PI) {
    psi = psi - (2 * PI);
  }
  while (psi < -PI) {
    psi = psi + (2 * PI);
  }
  //Serial monitor update
  // Serial.print ("x =");
  // Serial.print (x);
  // Serial.print ("   y =");
  // Serial.print (y);
  // Serial.print ("   psi =");
  // Serial.println (psi);
  // Serial.println(" ");

}  //End of DeadReckoning

//Function name: irDetect
//Return: 1 (no detect) or 0 (detect)
//Passed: irLedPin, irReceiverPin, frequency - Infrared emitter pin, infrared receiver pin, frequency of infrared pulse in milliseconds
//Purpose: Detecting objects using infrared sensor (non-contact)
int irDetect(int irLedPin, int irReceiverPin, long frequency) {
  tone(irLedPin, frequency, 8);         // IRLED 38 kHz for at least 1 ms
  delay(1);                             // Wait 1 ms
  int ir = digitalRead(irReceiverPin);  // IR receiver -> ir variable
  delay(1);                             // Down time before recheck
  noTone(irLedPin);
  return ir;  // Return 1 no detect, 0 detect
}

//Function name: PING_Distance
//Return: distance to detected object in inches
//Passed: pingPin - Ultrosonic sound emitter pin
//Purpose: Detecting distance to objects using ultrasonic sensor (non-contact)
unsigned int PING_Distance(int pingPin) {
  unsigned int duration, inches;

  pinMode(pingPin, OUTPUT);    // Set pin to OUTPUT
  digitalWrite(pingPin, LOW);  // Ensure pin is low
  delayMicroseconds(2);
  digitalWrite(pingPin, HIGH);        // Start ranging
  delayMicroseconds(5);               //   with 5 microsecond burst
  digitalWrite(pingPin, LOW);         // End ranging
  pinMode(pingPin, INPUT);            // Set pin to INPUT
  duration = pulseIn(pingPin, HIGH);  // Read echo pulse
  inches = duration / 74 / 2;         // Convert to inches
  return (inches);
} //  end irDetect

//Function name: irDistance
//Return: distance to detected object in tunable zones (0-5)
//Passed: irLedPin, irReceiverPin - Infrared emitter pin, infrared receiver pin
//Purpose: Detecting distance to objects using infrared sensor (non-contact)
int irDistance(int irLedPin, int irReceiverPin) {
  int i, distance = 0;
  long frequency = 38000;
  for (i = 0; i < 5; i++) {
    tone(irLedPin, frequency, 8);         // IRLED 38 kHz for at least 1 ms
    delay(1);                             // Wait 1 ms
    int ir = digitalRead(irReceiverPin);  // IR receiver -> ir variable
    delay(1);                             // Down time before recheck
    distance += ir;
    frequency += 2500;
  }
  noTone(irLedPin);
  return distance;
} // end irDistance
