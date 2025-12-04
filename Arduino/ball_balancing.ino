#include <stdint.h> 
#include "TouchScreen.h"
#include <Servo.h>

#define YP A2  // Y plus. must be an analog pin, use "An" notation!
#define XM A3  // X minus. must be an analog pin, use "An" notation!
#define YM 8   // Y minus. can be a digital pin
#define XP 9   // X plus. can be a digital pin

// full dimensions of screen is 165x105mm. 
float setpointX = 0; // x setpoint in mm. let center of screen = (0,0). bottom left edge = (-82.5,-52.5)
float setpointY = 0; // y setpoint in mm
const float width = 172; // x direction
const float height = 130; // y direction (mm) 
float time, timePrev;
float errorX, errorY, previousErrorX, previousErrorY;
TSPoint p; // current point of touchscreen
float Px, Ix, Dx, Py, Iy, Dy; // pid values for each axis
int numValidPoints = 0; // number of consecutive valid points. used to discard random measurements that may swing the motors
int numInvalidPoints = 0; // number of consecutive no-touch points. if crosses a threshold, motors are reset

/////////////////PID CONSTANTS/////////////////
const double Kpx = .55;
const double Kix = 0.05; //.1
const double Kdx = .275; //.25

const double Kpy = .35;
const double Kiy = 0.05;
const double Kdy = .16; //.15
///////////////////////////////////////////////

// SERVOS (doesn't need pwm pins)
const int xServoPin = 6;
const int yServoPin = 11;
Servo xServo;
Servo yServo;
const int flatXAngle = 95;
const int flatYAngle = 88;

// initialize touchscreen
// resistance across x is 274 ohms (measured)
TouchScreen ts = TouchScreen(XP, YP, XM, YM, 500);

const int pointsPerCycle = 150;
float radialVelocity = 1; // rotations per second
int index = 0;
float trajectoryUpdateTime, lastTrajectoryUpdateTime;

// input smoothing
const int inputWindowSize = 10;
float filteredX = 0, previousFilteredX = 0;
float filteredY = 0, previousFilteredY = 0;
float sumX = 0;
float sumY = 0;
float readingsX[inputWindowSize];
float readingsY[inputWindowSize];


int mode = 0;   // set point Center (0, 0)

void setup() {
  Serial.begin(9600); // is this needed at a diff baud?
  xServo.attach(xServoPin);
  yServo.attach(yServoPin);

  // TODO: write the servos to their starting points (flat). determine what the starting points should be
  xServo.write(flatXAngle); // might not be 90
  yServo.write(flatYAngle);
  time = millis();
  lastTrajectoryUpdateTime = millis();
//  setpointX = 30;
}

void loop() {
  // read time
  time = millis();
  float dt = (time - timePrev) / 1000; // get to seconds from milliseconds

  updateSetpoint();

  if (dt > 0.02) {    // tempo di campionamento 20 ms
    timePrev = time;  
    // read current position
    // get x and y position of ball on touchscreen
    p = ts.getPoint();
  
    // nothing is touching, discard this point
      if(p.z == 0) {
    //    Serial.println("discarded");
        numValidPoints = 0;
        numInvalidPoints++;
    //    Serial.print("invalid points count: "); Serial.println(numInvalidPoints);
      } else {
        numValidPoints++;
        numInvalidPoints = 0; // reset to zero because we have a a valid point now
      }
    
      // reset motors if not long enough
      if(numInvalidPoints >= 100) {
        xServo.write(flatXAngle);
        yServo.write(flatYAngle);
        Ix = 0; // reset integrals
        Iy = 0;
        return;
      }
    
     if(numInvalidPoints >= 300) {
        // not sure if this does anything
        xServo.detach();
        yServo.detach();
      }
    
      // wait for accumulation of readings to do something
      if(numValidPoints < 3) {
        return;
      }
  
      // valid point, continue
      if (p.z >= 10) {
      // convert readings to mm
      float x = map(p.x, 0, 1024, -width/2, width/2); // x is 165 mm wide
      float y = map(p.y, 0, 1024, -height/2, height/2); // y is 105mm wide
  //    Serial.println(x);
  
      sumX = sumX - readingsX[0]; // subtract oldest reading
      for(int i = 0; i< inputWindowSize - 1; i++) {
        // shift each reading to the left
        readingsX[i] = readingsX[i+1];
      }
      readingsX[inputWindowSize -1] = x; // add newest reading to history
      sumX = sumX + x;
      filteredX = sumX/inputWindowSize; // average 
  //    Serial.print(x); Serial.print(",");Serial.println(filteredX);
  
      sumY = sumY - readingsY[0]; // subtract oldest reading
      for(int i = 0; i< inputWindowSize - 1; i++) {
        // shift each reading to the left
        readingsY[i] = readingsY[i+1];
      }
      readingsY[inputWindowSize -1] = y; // add newest reading to history
      sumY = sumY + y;
      filteredY = sumY/inputWindowSize; // average 
  
      // calculate error
      errorX = setpointX - filteredX;
      errorY = setpointY - filteredY;
      // calculate x and y motor PID independently
      Px = Kpx*errorX;
      // only add integral if nearby to target
  //    if (abs(errorX) <= 30 ) {
        Ix += Kix*errorX*dt;
  //    } 
  //    else {
  //      Ix = 0;
  //    }
  //    if( (errorX > 0) != (previousErrorX > 0)) { // if crossed y axis
  //      Ix = 0;
  //    }
      Ix = clip2(Ix, -10, 10);
      //Dx = Kdx*(errorX-previousErrorX)/dt;
      Dx = Kdx*(filteredX - previousFilteredX)/dt;

      float PIDx = Px+Ix+Dx;
    
      Py = Kpy*errorY;
  //    if(abs(errorY) <= 30 ) {
        Iy += Kiy*errorY*dt;
  //    }
  //    else {
  //      Iy = 0;
  //    }
      Iy = clip2(Iy, -height/2, height/2);
      //Dy = Kdy*(errorY-previousErrorY)/dt;
      Dy = Kdy*(filteredY - previousFilteredY)/dt;
      float PIDy = Py+Iy+Dy;
      Serial.print(Py); Serial.print(","); Serial.print(Iy); Serial.print(","); Serial.println(Dy);

      // transform and output based on PID output
      int xOutput = int(round(map(PIDx, -width/2, width/2, -50, 50))); 
      int yOutput = int(round(map(PIDy, -height/2, height/2, -40, 40)));
      xOutput = clip(xOutput,-50,50);
      yOutput = clip(yOutput,-40,40);

      // --- INIZIO CODICE TRACKING PLOT (8 Valori) ---
      // Ordine dati: 
      // 1. Ref_X, 2. Pos_X, 3. PID_X, 4. Servo_X
      // 5. Ref_Y, 6. Pos_Y, 7. PID_Y, 8. Servo_Y
      
      Serial.print(setpointX); Serial.print(",");
      Serial.print(filteredX); Serial.print(","); // Posizione filtrata pallina
      Serial.print(PIDx);      Serial.print(",");
      Serial.print(xOutput);   Serial.print(",");
      
      Serial.print(setpointY); Serial.print(",");
      Serial.print(filteredY); Serial.print(","); // Posizione filtrata pallina
      Serial.print(PIDy);      Serial.print(",");
      Serial.println(yOutput); // println finale per chiudere la riga
      // --- FINE CODICE TRACKING PLOT ---

/*
      // --- INIZIO PID TUNING PLOT (12 Valori) ---
      // Formato: 
      // X: Setpoint, Posizione, P, I, D, OutputServo
      // Y: Setpoint, Posizione, P, I, D, OutputServo
      
      // Dati Asse X
      Serial.print(setpointX); Serial.print(",");
      Serial.print(filteredX); Serial.print(",");
      Serial.print(Px);        Serial.print(","); // Azione Proporzionale
      Serial.print(Ix);        Serial.print(","); // Azione Integrale
      Serial.print(Dx);        Serial.print(","); // Azione Derivativa
      Serial.print(xOutput);   Serial.print(","); // Angolo Attuato
      
      // Dati Asse Y
      Serial.print(setpointY); Serial.print(",");
      Serial.print(filteredY); Serial.print(",");
      Serial.print(Py);        Serial.print(","); 
      Serial.print(Iy);        Serial.print(","); 
      Serial.print(Dy);        Serial.print(","); 
      Serial.println(yOutput); // println finale
      // --- FINE PID TUNING PLOT ---
*/

      xServo.write(flatXAngle + xOutput);
      yServo.write(flatYAngle + yOutput);
      // set this for the next loop
      previousErrorX = errorX;
      previousErrorY = errorY;
      previousFilteredX = filteredX;
      previousFilteredY = filteredY;
    }
  }
}

// setpoint draw a circle
// radius (mm)
// take an index and number of points, then calculate x and y setpoint based on index and trig
// so for index 1 and num points = 100, 1/100*360 = angle in degrees. calculate based on that
// how many indices should there be for a reasonable rotation rate?
void circle(float radius, int i) {
    float angle = float(i)/pointsPerCycle * M_PI * 2;
    setpointX = radius * cos(angle);
    setpointY = radius * sin(angle);
}

void ellipse(float a, float b, int i) {
    float angle = float(i)/pointsPerCycle * M_PI * 2;
    setpointX = a * cos(angle);
    setpointY = b * sin(angle);
}

void line(float length, int i) {
  if (i < pointsPerCycle/2) {
    setpointX = index/length/2;
  } else {
    setpointX = -index/length/2;
  }
  setpointY = 0;
}

int cornerIndex = 1;
void fourCorners(float l) {
  // todo
  float w = 32;
  float h = 13;
  switch(cornerIndex) {
    case 1:
      // quad 1
      setpointX = w;
      setpointY = h;
      break;
    case 2:
      setpointX = -w;
      setpointY = h;
      break;
    case 3:
      setpointX = -w;
      setpointY = -h;
      break;
    case 4:
      setpointX = w;
      setpointY = -h;
      break;
  }
  cornerIndex++;
  if(cornerIndex > 4) cornerIndex = 1; // reset back to beginning
}

void updateSetpoint() {
  float dt = (time - lastTrajectoryUpdateTime)/1000;
  float updateIncrement = 1/radialVelocity/pointsPerCycle;

  switch(mode) {
    case 0:
      // center
      setpointX = 0;
      setpointY = 0;
      break;
    case 1:
      // circle
      if (dt > updateIncrement) {
        circle(10, index); // set setpoint to circle trajectory
        lastTrajectoryUpdateTime = time;
        index+=int(round(dt/updateIncrement)); // often dt is larger than the ideal update time (skipping updates)
        // bc of this, update index to nearest integer. this avoids artificially lowering the angular velocity.
        if (index > pointsPerCycle) {
          index = 0;
        }
      }
      break;
    case 2:
      // four corners
      if(dt > 2) {
        fourCorners(30);
        lastTrajectoryUpdateTime = time;
      }
      break;
    case 3:
      // ellipse
      if (dt > 1/radialVelocity/pointsPerCycle) {
        ellipse(15,10, index); // set setpoint to circle trajectory
        lastTrajectoryUpdateTime = time;
        index+=int(round(dt/updateIncrement)); // if dt is more than the update time, then increments index by more than 1 
        if (index > pointsPerCycle) {
          index = 0;
        }
      }
      break;
    default:
      setpointX = 0;
      setpointY = 0;
      break;
  }
}


// helper
int clip(int value, int minimum, int maximum) {
  if (value > maximum) {
    return maximum;
  }
  if (value < minimum) {
    return minimum;
  }
  return value;
}

// helper
float clip2(float value, float minimum, float maximum) {
  if (value > maximum) {
    return maximum;
  }
  if (value < minimum) {
    return minimum;
  }
  return value;
}
