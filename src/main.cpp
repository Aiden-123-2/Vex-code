#include "vex.h"

using namespace vex;

//motor and controller setup
int autonSelected = 0;
int totalAutons = 4;
motor leftFront(PORT11, ratio18_1 ,false);        //left motors
motor leftBack(PORT12,  ratio18_1 ,false);
motor rightFront(PORT13,  ratio18_1 ,true);      //right motors
motor rightBack(PORT14,  ratio18_1 ,true);      //right motors are reversed because they are on the opposite side of the robot

motor_group leftDrive = {leftFront, leftBack};      //grouped together since motors on the same side should move the same direction
motor_group rightDrive = {rightFront, rightBack};
int drivePower = 100;

motor intakeMotor(PORT15);

motor armMotor(PORT16, true);
bool armExtended = false;      //tracks if the arm is extended or not
int armPower = 40;

motor clawMotor(PORT17, true);
bool clawOpen = false;          //tracks if the claw is open or not

motor liftLeft(PORT18);
motor liftRight(PORT19, true);
motor_group liftMotors = {liftLeft, liftRight};
int liftPower = 100;       //power to run the lift motors at
const int liftMaxHeight = 1800;
int intakeModeHeight = 320;
int lastIntakeHeight;

motor monitoredMotors[] = {leftFront, leftBack, rightFront, rightBack, intakeMotor, armMotor, clawMotor, liftLeft, liftRight};  //array of motors to be monitored for overheating

int motorCount = sizeof(monitoredMotors) / sizeof(monitoredMotors[0]);  //number of motors to be monitored for overheating

char lastBuffer[64] = "";  //buffer to store the last temperature readings to prevent spamming the controller screen with the same message
int selected = 1;
bool speedChanged = true;
int lastBatteryLevel = -1;
int intake = 0;
bool intakeMode = false;
bool toggleMode = false;
bool clawClosing = false;
long unsigned int closingTime = 0;

controller Controller1;

brain Brain;

//debounce variables
bool buttonAPressed = false;
bool buttonBPressed = false;
bool buttonUpPressed = false;
bool buttonDownPressed = false;
bool buttonRightPressed = false;
bool buttonLeftPressed = false;
bool buttonXPressed = false;
bool buttonYPressed = false;
bool buttonR2Pressed = false;
bool buttonL2Pressed = false;

int screen = 1;
int lastScreen = screen;

const int DEADZONE = 10;    //Area that the joysticks must be outside of to register movement. Used to prevent accidental movement when the joysticks are near the center.

void toggleArm() {
  toggleMode = false;
  if (armExtended) {
    armMotor.spinToPosition(0, degrees, armPower, velocityUnits::pct, false);
  }
  else {
    armMotor.spinToPosition(90, degrees, armPower + 30, velocityUnits::pct, false);
  }
  armExtended = !armExtended;
}

void toggleClaw(bool blocking) {
  if (clawOpen) {
  clawOpen = false;
  clawMotor.spin(reverse, 100, velocityUnits::pct);
    if (blocking) {
      wait(230, msec);
      clawMotor.stop();
    }
    else {
      clawClosing = true;
      closingTime = Brain.Timer.time(msec);
    }
  }

  else {
    clawOpen = true;
    clawClosing = false;
    clawMotor.spinToPosition(160, degrees, 100, velocityUnits::pct, false);
  }
}

void toggleIntakeMode() {
  if (intakeMode) {
    intakeMotor.spin(reverse, 100, percent);
    wait(160, msec);
    intakeMotor.stop();

    if (clawOpen) {
      toggleClaw(true);
    }

    liftMotors.spinToPosition(500, degrees, 100, velocityUnits::pct, true);
    if (!armExtended) {
      toggleArm();
    }
  }

  else {
    liftMotors.spinToPosition(intakeModeHeight, degrees, 100, velocityUnits::pct, true);
    if (armExtended) {
      toggleArm();
    }
    
    if (!clawOpen) {
      toggleClaw(false);
    }
    intake = 1;
  }
  intakeMode = !intakeMode;
}


int applyScaling(int value) {    //Applying the deadzone to joystick values
  float scaled = 0.0f;   //variable to store the scaled value of the joystick
  
  if (abs(value) <= DEADZONE) {     //If joystick is within the deadzone, return 0 to prevent movement
    return 0;
  }
  else{
    if (value > 0) {      //If joystick is outside of the deadzone, scale the value to be between 0 and 100 or 0 and -100 depending on the direction of the joystick
      scaled = (value - DEADZONE) * 100.0f / (100.0f - DEADZONE);  // scale the value to be between 0 and 100
    }
    else{
      scaled = (value + DEADZONE) * 100.0f / (100.0f - DEADZONE);  // scale the value to be between 0 and -100
    }
  }

  scaled /= 100.0f;  // scale the value to be between 0 and 1.0 or 0 and -1.0
  float curved = (0.3f * scaled) + (0.7f * scaled * scaled * scaled);  // apply a cubic and linear blend to the value to make it less sensitive at low speeds and more sensitive at high speeds
  return curved * 100;  // scale the value back to be between 0 and 100 or 0 and -100
}

bool wasPressed(bool isPressing, bool &flag) {  //function to check if a button was pressed and released
  if (isPressing) {
    if (!flag) {
      flag = true;
      return true;  //button was pressed
    }
  }
  else {
    flag = false;  //button was released
  }
  return false;  //button was not pressed
}

void controlMotorSpeeds()  {
  static int count = 0;
  if (wasPressed(Controller1.ButtonLeft.pressing(), buttonLeftPressed)) {
    selected++;
    if (selected > 3) {
      selected = 1;
    }
   
    speedChanged = true;
  }

  if (wasPressed(Controller1.ButtonUp.pressing(), buttonUpPressed)) {  //if button up is pressed and released, increase the lift speed by 1
    if (selected == 1) liftPower++;
    if (selected == 2) armPower++;
    if (selected == 3) drivePower++;
    speedChanged = true;
  }

  else if (Controller1.ButtonUp.pressing()) {
    count++;
    if (count % 2 == 0) {
      if (selected == 1) liftPower++;
      if (selected == 2) armPower++;
      if (selected == 3) drivePower++;
      speedChanged = true;
    }
  }

  else if (wasPressed(Controller1.ButtonDown.pressing(), buttonDownPressed)) {
    if (selected == 1) liftPower--;
    else if (selected == 2) armPower--;
    else if (selected == 3) drivePower--;
    speedChanged = true;
  }
  
  else if (Controller1.ButtonDown.pressing()) {
    count++;
    if (count % 3 == 0) {
      if (selected == 1) liftPower--;
      if (selected == 2) armPower--;
      if (selected == 3) drivePower--;
      speedChanged = true;
    }
  }

  else {
    count = 0;
  }

  liftPower = (liftPower > 100) ? 100 : (liftPower < 20) ? 20 : liftPower;
  armPower = (armPower > 100) ? 100 : (armPower < 20) ? 20 : armPower;
  drivePower = (drivePower > 100) ? 100 : (drivePower < 20) ? 20 : drivePower;

  if (speedChanged) {
    Controller1.Screen.clearScreen();

    Controller1.Screen.setCursor(1, 1);
    Controller1.Screen.print("%sLift Power: %d%%", (selected == 1) ? ">" : "", liftPower);

    Controller1.Screen.setCursor(2, 1);
    Controller1.Screen.print("%sArm Power: %d%%", (selected == 2) ? ">" : "", armPower);

    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("%sDrive Power: %d%%", (selected == 3) ? ">" : "", drivePower);

    speedChanged = false;
  }
}


void monitorMotorTemps() {
  char buffer[64] = "";  //buffer to store the displayed message
  char motorTemp[8] = "";

  for (int i = 0; i < motorCount; i++) {
    double temp = monitoredMotors[i].temperature(celsius);  //get the temperature of the motor in celsius
    snprintf(motorTemp, sizeof(motorTemp), "%d° ", (int)temp);  //convert the temperature to a string
    strcat(buffer, motorTemp);
  }

  if (strcmp(buffer, lastBuffer) != 0) {        //If current buffer is different from last buffer, print new buffer and update last buffer
    strcpy(lastBuffer, buffer);
    char line1[20] = "";
    strncpy(line1, buffer, 19);
    line1[19] = '\0';  //ensure that the strings are null terminated

    char line2[20] = "";
    strncpy(line2, buffer + 19, 19);
    line2[19] = '\0';
    
    Controller1.Screen.clearLine(1);
    Controller1.Screen.clearLine(2);
    Controller1.Screen.setCursor(1, 1);
    Controller1.Screen.print("%s", line1);
    Controller1.Screen.setCursor(2, 1);
    Controller1.Screen.print("%s", line2);
  }
}


void monitorBattery() {
  int batteryLevel = Brain.Battery.capacity(percentUnits::pct);    //get the battery percentage

  if (batteryLevel != lastBatteryLevel) {             //check if battery level has changed since last check
    lastBatteryLevel = batteryLevel;          //update the last battery level to the current battery level
    Controller1.Screen.clearLine(3);
    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("Battery: %d%%", batteryLevel);    //display the battery percentage on the controller screen
  }
}

void displayScreen() {
  lastScreen = screen;
  
  if (wasPressed(Controller1.ButtonRight.pressing(), buttonRightPressed)) {  //if button right is pressed and released, go to the next screen
    screen++;
    if (screen > 3) {   //if the screen number is greater than 2, reset it to 1
      screen = 1;
    }
    lastIntakeHeight = 0;
  }

  if (screen == 1) {
    if (screen != lastScreen) {
      speedChanged = true;
    }
    controlMotorSpeeds();
  }

  else if (screen == 2) {
    if (screen != lastScreen) {
      Controller1.Screen.clearScreen();
      lastBuffer[0] = '\0';
      lastBatteryLevel = -1;
    }

    monitorMotorTemps();
    monitorBattery();
  }
  else if (screen == 3) {
    if (wasPressed(Controller1.ButtonLeft.pressing(), buttonLeftPressed)) {
      intakeModeHeight = liftMotors.position(degrees);
    }
    if (intakeModeHeight != lastIntakeHeight) {
      lastIntakeHeight = intakeModeHeight;
      Controller1.Screen.clearScreen();
      Controller1.Screen.setCursor(1, 1);
      Controller1.Screen.print("IntakeMode Height:");
      Controller1.Screen.setCursor(2, 1);
      Controller1.Screen.print(intakeModeHeight);
    }
  }
}

// A global instance of the competition
competition Competition;


/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*---------------------------------------------------------------------------*/



// ---- Robot measurements ----

const int FLIP_DIRECTION = 1;   // -1 = lift goes DOWN to flip. If it flips the wrong way, change to 1

const double WHEEL_DIAMETER = 3.25;
const double GEAR_RATIO = 60.0 / 36.0;   // 36 on motor, 60 on wheel
const double TRACK_WIDTH = 12.75;

double inchesToDegrees(double inches) {
  return inches / (WHEEL_DIAMETER * 3.14159) * 360.0 * GEAR_RATIO;
}

void driveInches(double inches, int maxSpeed) {
  double target = inchesToDegrees(inches);
  leftDrive.resetPosition();
  rightDrive.resetPosition();
  
  double kP = 0.4;  // how strongly it slows down near the target
  int elapsed = 0;        // timer
  double tolerance = 5.0;

  int timeout = (int)std::max(2000.0, (fabs(inches) * 500.0) + 1000.0);      // set a timeout based on the target distance to prevent getting stuck

  while (elapsed < timeout) {
    double travelled = (leftDrive.position(degrees) + rightDrive.position(degrees)) / 2.0;
    double error = target - travelled;

    if (fabs(error) < tolerance) break;        // if close enough then slow down for not tipping 

    double speed = error * kP;
    if (speed > maxSpeed) speed = maxSpeed;
    if (speed < -maxSpeed) speed = -maxSpeed;
    if (fabs(speed) < 5) speed = (speed > 0) ? 5 : -5;  // minimum speed to prevent stalling

    leftDrive.spin(forward, speed, percent);
    rightDrive.spin(forward, speed, percent);
    wait(10, msec);
    elapsed += 10;
  }

  leftDrive.stop(brake);
  rightDrive.stop(brake);
}
void flipToggle(double toggleDegrees, int speed) {
  double motorDegrees = toggleDegrees/1.5;          // 1:1.5
  double start = liftMotors.position(degrees);                      // start show what position it is at right now
  double target = start + FLIP_DIRECTION * motorDegrees;                                            //min and max of the lift
  if (target > liftMaxHeight) target = liftMaxHeight;

  liftMotors.spinToPosition(target, degrees, speed, velocityUnits::pct, true);     //assingitto the lfit so it will move
  wait(150, msec);
}
void turnDegrees(double angle, int maxSpeed) {
  // how many motor degrees each side needs to turn
  double target = inchesToDegrees(TRACK_WIDTH * 3.14159 * (-angle) / 360.0);
  leftDrive.resetPosition();
  rightDrive.resetPosition();

  double kP = 0.4;   // how strongly it slows down near the target
  int elapsed = 0;         // timer
  double tolerance = 5.0;

  int timeout = (int)std::max(1500.0, (fabs(angle) * 20.0) + 1000.0);      // set a timeout based on the target distance to prevent getting stuck

  while (elapsed < timeout) {
    //how far 
    double travelled = (leftDrive.position(degrees) - rightDrive.position(degrees)) / 2.0;
    double error = target - travelled;  // each drives the same amount

    // close
    if (fabs(error) < tolerance) break;

      //far = fast close = slow down
    double speed = error * kP;
    if (speed >  maxSpeed) speed =  maxSpeed;       //condiitons
    if (speed < -maxSpeed) speed = -maxSpeed;
    if (fabs(speed) < 5) speed = (speed > 0) ? 5 : -5;  // minimum speed to prevent tipping over

    leftDrive.spin(forward, speed, percent);
    rightDrive.spin(reverse, speed, percent);      //assign the value to each
    wait(10, msec);
    elapsed += 10;
  }

  leftDrive.stop(brake);
  rightDrive.stop(brake);
}




void drawAutonSelector(int autonSelected) {
  Brain.Screen.clearScreen();
  Brain.Screen.setFont(monoL);
  driveInches(6.5, 40);   // 6.5 tested 
   

// place cone same for everyside 
  liftMotors.spinToPosition(600, degrees, 100, velocityUnits::pct, false);
  armMotor.spinToPosition(90, degrees, 100, velocityUnits::pct, true);             
  liftMotors.spinToPosition(600, degrees, 100, velocityUnits::pct, true);
  if (!clawOpen) toggleClaw(true);
    wait(250, msec);
    armMotor.spinToPosition(0, degrees, 100, velocityUnits::pct, false);
    liftMotors.spinToPosition(290, degrees, 100, velocityUnits::pct, true);
  armExtended = false;
  driveInches(-2.5, 40);
  
  if (autonSelected == 0) {
    Brain.Screen.setFillColor(red);
    Brain.Screen.drawRectangle(0, 0, 480, 240);
    Brain.Screen.printAt(40, 120, "0: RED LEFT");
                     
    turnDegrees(105.0, 50);      // turn to run along the wall
    driveInches(28, 60);                  
    turnDegrees(-15.0 , 40);      // to go parrels
    driveInches(6, 60);                   //line upa and move forward to reacht the toggle

    flipToggle(120, 60);    // red: 2 times fliping  blue : 1 time 
    driveInches(-4, 50);                  // back off so nothing touches the Toggle  or get lose mark
    
    
    
  }

    else if (autonSelected == 1) {
    Brain.Screen.setFillColor(red);
    Brain.Screen.drawRectangle(0, 0, 480, 240);
    Brain.Screen.printAt(40, 120, "1: RED RIGHT");
    turnDegrees(75, 50);      
    driveInches(-28, 60);                  
    turnDegrees(15.0 , 40);      
    driveInches(-6, 60);                   

    flipToggle(120, 60);    
    driveInches(4, 50);                  //
  } 

  else if (autonSelected == 2) {
    Brain.Screen.setFillColor(blue);
    Brain.Screen.drawRectangle(0, 0, 480, 240);
    Brain.Screen.printAt(40, 120, "2: BLUE LEFT");
      turnDegrees(105.0, 50);     
    driveInches(28, 60);                  
    turnDegrees(-15.0 , 40);     
    driveInches(6, 60);                   
    flipToggle( 480, 60);   
    driveInches(-4, 50);                 
  } 

  else if (autonSelected == 3) {
    Brain.Screen.setFillColor(blue);
    Brain.Screen.drawRectangle(0, 0, 480, 240);
    Brain.Screen.printAt(40, 120, "3: BLUE RIGHT");
    turnDegrees(75, 50);      
    driveInches(-28, 60);                  
    turnDegrees(15.0 , 40);      
    driveInches(-6, 60);                  

    flipToggle( 480, 60);   
    driveInches(4, 50);                 
    
  }
}
/*---------------------------------------------------------------------------*/
/*                              Autonomous Task                              */
/*---------------------------------------------------------------------------*/
void pre_auton(void) {
  clawMotor.spin(reverse, 50, percent);
  int timeout = 0;
  wait(100, msec);  //wait for the claw to start closing before checking velocity

  liftMotors.resetPosition();
  liftMotors.setStopping(hold);

  while (fabs(clawMotor.velocity(rpm)) > 0.1 && timeout < 100) {    //wait until the claw is fully closed or a timeout of 2 seconds is reached to prevent the robot from getting stuck
    wait(20, msec);  //wait for the claw to fully close
    timeout++;
  }
  clawMotor.setMaxTorque(40, percent);
  clawMotor.setStopping(hold);
  clawMotor.resetPosition();
  clawOpen = false;

  armMotor.resetPosition();
  armMotor.setStopping(hold);
  armExtended = false;


  leftDrive.setStopping(brake);
  rightDrive.setStopping(brake);

  


  while (Competition.isEnabled() == false) {
    if (wasPressed(Controller1.ButtonA.pressing(), buttonAPressed)) {
      autonSelected = (autonSelected + 1) % totalAutons;
    }
    wait(20, msec);
  }
}
void autonomous(void) {
  leftDrive.setStopping(brake);
  rightDrive.setStopping(brake);

  liftMotors.spinToPosition(intakeModeHeight, degrees, 100, velocityUnits::pct, true);
  armMotor.spinToPosition(20, degrees, 100, velocityUnits::pct, true);
  armExtended = true;
  toggleIntakeMode();
  drawAutonSelector(1);    //change the number here in auto

  Controller1.Screen.clearScreen();
  Controller1.Screen.setCursor(1, 1);
  Controller1.Screen.print(">Lift Power: %d%%", liftPower);
  Controller1.Screen.setCursor(2, 1);
  Controller1.Screen.print("Arm Power: %d%%", armPower);
  Controller1.Screen.setCursor(3, 1);
  Controller1.Screen.print("Drive Power: %d%%", drivePower);
}


/*---------------------------------------------------------------------------*/
/*                              User Control Task                            */
/*---------------------------------------------------------------------------*/

void usercontrol(void) {
  buttonAPressed = false;
  buttonBPressed = false;
  buttonUpPressed = false;
  buttonDownPressed = false;
  buttonRightPressed = false;
  buttonLeftPressed = false;
  buttonXPressed = false;
  buttonYPressed = false;
  buttonR2Pressed = false;
  buttonL2Pressed = false;
  
  bool liftWasMoving = true;  //variable to track if the lift was moving in the last iteration of the loop

  while (true) {
    int forwardSpeed = applyScaling(Controller1.Axis3.position());  // front and backward
    int turnSpeed = applyScaling(Controller1.Axis1.position());     //left and right 
        
    int leftSpeed = forwardSpeed - turnSpeed;            //calculate the power to use in the left side 
    int rightSpeed = forwardSpeed + turnSpeed;           //calculate the power to use in the right side

    int maxSpeed = std::max(abs(leftSpeed), abs(rightSpeed));  //find the maximum speed of the two sides
    if (maxSpeed > drivePower) {     //if the maximum speed is greater than 100, scale both sides down to be within the range of -100 to 100
      leftSpeed = leftSpeed * drivePower / maxSpeed;
      rightSpeed = rightSpeed * drivePower / maxSpeed;
    }

    leftDrive.spin(forward, leftSpeed, percent);          //spin the left side motors at the calculated speed
    rightDrive.spin(forward, rightSpeed, percent);        //spin the right side motors at the calculated speed


    if (wasPressed(Controller1.ButtonX.pressing(), buttonXPressed)) {
      toggleIntakeMode();
    }

    if (Controller1.ButtonL2.pressing()) {
      intake = -1;
    }
    else if (intakeMode) {
      intake = intake == -1 ? 1 : intake;
      intake = wasPressed(Controller1.ButtonR2.pressing(), buttonR2Pressed) ? intake == 1 ? 0 : 1 : intake;
    }
    else {
      intake = 0;
    }

    intakeMotor.spin(forward, intake * 100, percent);


    int lift = Controller1.ButtonR1.pressing() - Controller1.ButtonL1.pressing();
    lift *= liftPower;     //scale the lift value to run the motor at the set speed
    
    if (lift == 0) {    //if the lift was moving in the last iteration of the loop, stop the lift motors and hold their position
        if (liftWasMoving) {
          liftMotors.stop(hold);     //if neither button is pressed, hold the lift in place
          liftWasMoving = false;    //set the variable to false since the lift is no longer moving
        }
    }
    else if ((lift > 0 && liftMotors.position(degrees) < liftMaxHeight) || (lift < 0 && liftMotors.position(degrees) > 0)) {
      liftMotors.spin(forward, lift, percent);
      liftWasMoving = true;    //if the lift is moving, set the variable to true
    }
    else {
      liftMotors.stop();
    }


    if (wasPressed(Controller1.ButtonA.pressing(), buttonAPressed) && liftLeft.position(degrees) >= intakeModeHeight) {  //if button A is pressed and released and the lift is above a certain height, toggle the arm position
      toggleArm();
    }


    if (wasPressed(Controller1.ButtonB.pressing(), buttonBPressed)) {  //if button B is pressed and released, toggle the claw position
      toggleClaw(false);
    }


    if (clawClosing && Brain.Timer.time(msec) - closingTime >= 230) {
      clawMotor.stop();
      clawClosing = false;
    }


    if (wasPressed(Controller1.ButtonY.pressing(), buttonYPressed)) {       //Using claw as toggle mechanism
      if (toggleMode) {
        liftMotors.spinToPosition(750, degrees, 100, velocityUnits::pct, false);
        armMotor.spinToPosition(120, degrees, 100, velocityUnits::pct, false);
      }

      else {
        liftMotors.spinToPosition(600, degrees, 100, velocityUnits::pct, false);
        
        armMotor.spinToPosition(90, degrees, 100, velocityUnits::pct, false);

        if (!clawOpen) {
          toggleClaw(false);
        }
      }
      toggleMode = !toggleMode;
      armExtended = true;
    }
    

    if (armExtended && toggleMode) {
      if (liftMotors.position(degrees) > 900) {
        armMotor.spinToPosition(95, degrees, 100, velocityUnits::pct, false);
      }
      else {
        armMotor.spinToPosition(90, degrees, 100, velocityUnits::pct, false);
      }
    }

    displayScreen();

    wait(20, msec);
  }
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();

  while (true) {
    wait(100, msec);
  }
}
