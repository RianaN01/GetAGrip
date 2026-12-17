 #include <Math.h> // Used for Inverse Kinematics - might be used

// These libraries share the same functions for controlling Servos - do not use both at the same time, to avoid errors

//#include <Servo.h>
#include <MobaTools.h>

// Define Potentiometer Pins - Only used for Potentiometer Testing, unnecessary for primitive control

#define BA_POT A0
#define SH_POT A1
#define EL_POT A2
#define GR_POT A3

// Define custom speed variable for arms

#define ARMSPEED 60
#define GRIPSPEED 90

// The line blow initialises the Servo objects in code, use only 1 library at a time.

// Servo base, shoulder, elbow, gripper; // Servo pins
MoToServo base, shoulder, elbow, gripper; // Moba Servo pins

const float L1 = 125.0; // upper arm length mm
const float L2 = 98.0; // forearm length mm

void setup() {
  Serial.begin(9600); // Rate of baud used for communication - set as 9600.
  
  // Attach the servo motors to the correct PWM pins - works regardless of servo library
  base.attach(9);
  shoulder.attach(10);
  elbow.attach(11);
  gripper.attach(3);

  // Moba Tools Only - Comment out if using regular servo library
  base.setSpeed(ARMSPEED);
  shoulder.setSpeed(ARMSPEED);
  elbow.setSpeed(ARMSPEED);
  gripper.setSpeed(GRIPSPEED);
  
  // Delay in milliseconds to give time for everything to initialise.
  delay(500);

  // Initial gripper test - used to see if setup() successfully completes and to check if gripper orientation is correct.
  gripper.write(10); delay(2000); Serial.println("Gripper moved to 10");
  gripper.write(90); delay(2000); Serial.println("Gripper moved to 90");
}

// Custom Inverse Kinematics Function - used to calculate the required servo angles to move the arm within a 3D space
bool inverseKinematics(float x, float y, float z, float &a0, float &a1, float &a2) {
  
  a0 = degrees(atan2(y, x));   // Base angle

  float r = sqrt(x*x + y*y);   // Project to 2D

  float c2 = (r*r + z*z - L1*L1 - L2*L2) / (2*L1*L2);   // Project to 2D
  if (abs(c2) > 1.0) return false; // unreachable

  float s2 = sqrt(1.0 - c2*c2); // elbow-up
  a2 = degrees(atan2(s2, c2));   // elbow angle

  float k1 = L1 + L2*c2;
  float k2 = L2*s2;
  a1 = degrees(atan2(z, r) - atan2(k2, k1)); // shoulder angle

  // Clamp to servo physical limits
  a0 = constrain(a0, 0, 180);
  a1 = constrain(a1, 0, 180);
  a2 = constrain(a2, 0, 180);
  return true;
}

// Custom function used alongisde the Inverse Kinematics to move arm within constrained 3D space to an extent
void moveTo(float x, float y, float z) {
  float a0, a1, a2;
  if (inverseKinematics(x, y, z, a0, a1, a2)) {
    base.write((int)a0);
    shoulder.write((int)a1);
    elbow.write((int)a2);
    Serial.print("Moved: ");
    Serial.print(a0); Serial.print(" ");
    Serial.print(a1); Serial.print(" ");
    Serial.println(a2);
  } else { Serial.println("Target out of reach!"); }
}


void loop() {

  //##########################################################################################################################################
  // The lines below are used to move the servos and print their angles manually when using potentiometer controls - unneccessary for primitive arm control

  //base.write(map(analogRead(BA_POT), 0, 1023, 0, 180)); Serial.print(map(analogRead(BA_POT), 0, 1023, 0, 180)); Serial.print(" | ");
  //shoulder.write(map(analogRead(SH_POT), 0, 1023, 0, 180));  Serial.print(map(analogRead(SH_POT), 0, 1023, 0, 180));  Serial.print(" | ");
  //elbow.write(map(analogRead(EL_POT), 0, 1023, 0, 180));  Serial.print(map(analogRead(EL_POT), 0, 1023, 0, 180));  Serial.print(" | ");
  //gripper.write(map(analogRead(GR_POT), 0, 1023, 0, 180));  Serial.println(map(analogRead(GR_POT), 0, 1023, 0, 180)); delay(500);

  //##########################################################################################################################################
  // The lines below make use of the Inverse Kinematics to move the arm within constrained 3D space to an extent - specifying an x, y, z coordinate

  //moveTo(50, 20, 50); delay(2000);
  //moveTo(100, 50, 100);  delay(2000);
  //moveTo(160, 0, 60); delay(2000);
  //moveTo(100, 100, 100); delay(2000);
  //moveTo(20, 20, 20);  delay(2000);

  //##########################################################################################################################################
  // If you want to manually move the arm via setting each servo - probably use the lines below
  // Specify values between 0-180 for angle. Larger values may be interpreted as pulse width microseconds, similar to using .writeMicroseconds(value)

  //gripper.write(10); delay(2000); Serial.println("Gripper moved to 10");

  //base.write(0); Serial.println("Arm BASE moved to 90 degrees"); delay(500);
  //shoulder.write(150); Serial.println("Arm SHOULDER moved to 150 degrees");  delay(500);
  //elbow.write((120)); Serial.println("Arm ELBOW moved to 90 degrees");  delay(500);

  //base.write(120); Serial.println("Arm BASE moved to 120 degrees"); delay(500);
  //shoulder.write(150); Serial.println("Arm SHOULDER moved to 150 degrees");  delay(500);
  //elbow.write((150)); Serial.println("Arm ELBOW moved to 150 degrees");  delay(500);

  //gripper.write(90); delay(2000); Serial.println("Gripper moved to 90");

  //##########################################################################################################################################
  // Finale - a test to pick up an object
  
  base.write(180); Serial.println("BASE moved to 180");
  shoulder.write(128); Serial.println("SHOULDER moved to 128");
  elbow.write((86)); Serial.println("ELBOW moved to 86");
  gripper.write((25)); Serial.println("GRIPPER moved to 61");

  delay(3000);

  base.write(180); Serial.println("BASE moved to 180");
  shoulder.write(15); Serial.println("SHOULDER moved to 15");
  elbow.write((113)); Serial.println("ELBOW moved to 113");
  gripper.write((0)); Serial.println("GRIPPER moved to 0");

  delay(3000);

  base.write(180); Serial.println("BASE moved to 180");
  shoulder.write(81); Serial.println("SHOULDER moved to 81");
  elbow.write((124)); Serial.println("ELBOW moved to 124");
  gripper.write((89)); Serial.println("GRIPPER moved to 89");

  delay(3000);

  base.write(180); Serial.println("BASE moved to 180");
  shoulder.write(94); Serial.println("SHOULDER moved to 94");
  elbow.write((106)); Serial.println("ELBOW moved to 106");
  gripper.write((25)); Serial.println("GRIPPER moved to 12");

  delay(3000);

  base.write(100); Serial.println("BASE moved to 150");
  shoulder.write(60); Serial.println("SHOULDER moved to 60");
  elbow.write((180)); Serial.println("ELBOW moved to 180");
  gripper.write((25)); Serial.println("GRIPPER moved to 30");

  delay(3000);
}
