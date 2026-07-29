#include <TM1637Display.h>
#include <EEPROM.h>
#include <avr/wdt.h>


#define NUMSAMPLES 50
#define CLK 8
#define DIO 9
TM1637Display display(CLK, DIO);

// --- Pin Definitions ---
const int buttonUp = 2;
const int buttonDown = 3;
const int buttonConfirm = 4;
const int thermistorPin = A0;

// --- NTC3950 Parameters ---
const float SERIES_RESISTOR = 10000.0; 
const float NOMINAL_RESISTANCE = 10000.0; 
const float NOMINAL_TEMPERATURE = 25.0; 
const float B_COEFFICIENT = 3950.0;

// --- Thermostat State Variables ---
float targetTemp = 22.0;       
float currentTemp = 0.0;
bool isHeatingMode = true;     
float hysteresis = 1.0;
bool isRelayOn = false;

// --- PID controls--- 

float Kp = 20.0 ;
float Ki = 0.5;
float Kd = 1.0;
float error=0;
float integral=0;
float derivative=0;
float previousError=0;
float pidOutput=0;

// --- Non-Blocking Timer Variables ---
unsigned long previousMillis = 0;
const long sensorInterval = 1000; 

// --- Inputs and Confirmation Global Variables ---
bool input = false;
bool confirm = false;
float target = 25.0;

// =================================================
   //                SEGMENTS                  //
// =================================================

const uint8_t SEG_HEAT[] = {
  SEG_B | SEG_C | SEG_E | SEG_F | SEG_G,           // H
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G,           // E
  SEG_A | SEG_B | SEG_C | SEG_E | SEG_F | SEG_G,   // A
  SEG_D | SEG_E | SEG_F | SEG_G                    // t
};

const uint8_t SEG_COOL[] = {
  SEG_A | SEG_D | SEG_E | SEG_F,                   // C
  SEG_C | SEG_D | SEG_E | SEG_G,                   // o
  SEG_C | SEG_D | SEG_E | SEG_G,                   // o
  SEG_D | SEG_E | SEG_F                            // L
};

const uint8_t SEG_OFF[] = {
  0x00,                                            // (Blank space)
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F,   // O
  SEG_A | SEG_E | SEG_F | SEG_G,                   // F
  SEG_A | SEG_E | SEG_F | SEG_G                    // F
};

const uint8_t SEG_MENU[] = {
  SEG_A | SEG_C | SEG_E | SEG_F | SEG_G,           // M
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G,           // E
  SEG_A | SEG_B | SEG_C | SEG_E | SEG_F,           // N
  SEG_C | SEG_D | SEG_E                            // U
};

const uint8_t SEG_CTR[] = {
  0x00,
  SEG_A | SEG_D | SEG_E | SEG_F,                   // C
  SEG_D | SEG_E | SEG_F | SEG_G,                   // t
  SEG_E | SEG_G,                                   // r 
  0x00                                             // Blank
};

const uint8_t SEG_TIME[] = {
  SEG_D | SEG_E | SEG_F | SEG_G,                   // t
  SEG_B | SEG_C | SEG_D | SEG_E | SEG_G,           // I 
  SEG_A | SEG_B | SEG_C | SEG_E | SEG_F,           // n 
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G            // E
};

const uint8_t SEG_SET[] = {
  SEG_A | SEG_C | SEG_D | SEG_F | SEG_G,           // S
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G,           // E
  SEG_D | SEG_E | SEG_F | SEG_G,                   // t
  0x00                                             // Blank fourth digit
};

const uint8_t SEG_TEMP[] = {
  SEG_D | SEG_E | SEG_F | SEG_G,                   // t
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G,           // E
  SEG_A | SEG_B | SEG_C | SEG_E | SEG_F,           // n 
  SEG_A | SEG_B | SEG_C | SEG_E | SEG_F | SEG_G    // P
};

const uint8_t SEG_LINES[] = {
  SEG_D | SEG_G, // Digit 1
  SEG_D | SEG_G, // Digit 2
  SEG_D | SEG_G, // Digit 3
  SEG_D | SEG_G  // Digit 4
};

const uint8_t SEG_DONE[] = {
  SEG_B | SEG_C | SEG_D | SEG_E | SEG_G,           // d
  SEG_C | SEG_D | SEG_E | SEG_G,                   // o
  SEG_A | SEG_B | SEG_C | SEG_E | SEG_F,           // n
  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G            // E
};

const uint8_t SEG_DON[] = {
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F,   // O
  SEG_C | SEG_D | SEG_E | SEG_G,                   // r
  SEG_B | SEG_C | SEG_D | SEG_E | SEG_G,           // d
  SEG_E | SEG_G                                    // r 
};

const uint8_t SEG_ORDR[] = {
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F,   // O
  SEG_C | SEG_D | SEG_E | SEG_G,                   // r
  SEG_B | SEG_C | SEG_D | SEG_E | SEG_G,           // d
  SEG_E | SEG_G                                    // r 
};



const uint8_t SEG_ERROR[]
{ //ERRR

  SEG_A | SEG_D | SEG_E | SEG_F | SEG_G,           // E
  SEG_C | SEG_D | SEG_E | SEG_G,                   // r
  SEG_C | SEG_D | SEG_E | SEG_G,                   // r
  SEG_C | SEG_D | SEG_E | SEG_G                    // r
};

const uint8_t SEG_BLANK[] = { 
  0x00, 0x00, 0x00, 0x00 
};

const uint8_t SEG_DASH[] = {
  0x40, 0x40, 0x40, 0x40 
};

  // =================================================
   //                Aux: Screen Drawer             //
// =================================================
                              //L : Logo
                              //M : Menu word
                              // Set 
                              //Temp
                              //Time
void DrawScreen(char state)  
{
  display.clear();
  if(state == 'W') //Welcome Screen
  {
    display.setSegments(SEG_CTR);
    Serial.println("[SCREEN] Ctr");
    delayWithWatchdog(2000);
  }

  if(state == 'M')
  {
    display.setSegments(SEG_MENU);
    Serial.println("[SCREEN] MENU");
    delayWithWatchdog(2000);
  }

  if (state == 'T')
  {
    display.setSegments(SEG_TIME);
    Serial.println("[SCREEN] TIME");
    delayWithWatchdog(2000);
  }

  if (state == 'S') 
  {
    display.setSegments(SEG_SET);
    Serial.println("[SCREEN] SET");
    delayWithWatchdog(2000);
  }

  if(state == 'P')
  {
    display.setSegments(SEG_TEMP);
    Serial.println("[SCREEN] TEMP");
    delayWithWatchdog(2000);
  } 

  if(state == 'N')
  {
     display.setSegments(SEG_LINES);
     Serial.println("[SCREEN] LINES");
    delayWithWatchdog(2000);
  }
  
  if (state == 'E')  //EXIT 
  {
    display.setSegments(SEG_BLANK);
    Serial.println("[SCREEN] BLANK");
    delayWithWatchdog(2000);
  }


  if(state == 'e') //ERROR
  {
    display.setSegments(SEG_ERROR);
    Serial.println("[SCREEN] ERROR");
    delayWithWatchdog(2000);
  }

  if(state == 'D')
  {
    display.setSegments(SEG_DON);
    Serial.println("[SCREEN] DONE");
    delayWithWatchdog(2000);
  }

  if(state == 'O')
  {
    display.setSegments(SEG_ORDR);
    Serial.println("[SCREEN] ORDR");
    delayWithWatchdog(2000);
  }

  if (state == 'A')
  {
    display.setSegments(SEG_DASH);
    Serial.println("[SCREEN] DASH");
    delayWithWatchdog(5000);
  }
}




void delayWithWatchdog(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    wdt_reset(); // Keep resetting the watchdog during long waits
    delay(10);
  }
}

int Disp_Duration(char state,int time=0, int temp=0)
{
  // we write another state to show Temprature and time temprature on the left side of the : and the time left on the 
  //right side and once the timer ends we write done and nothing else gets displayed on the screen

  if(time == 0 && temp == 0) return -1;
  if(state == 'G') //duration :: GO
  {
    int combined = (time*100)+temp;
    display.showNumberDecEx(combined);
    delayWithWatchdog(5000);
  }

  else if(state == 'D')
  {
    DrawScreen('D');
    delayWithWatchdog(5000);
    display.clear();
  }
  return 0;
}

void setup() {
  Serial.begin(9600);
  EEPROM.get(0,targetTemp);

  //Edge case check if EEPROM
  if(isnan(targetTemp) || targetTemp<0.0 || targetTemp>50.0 )
  {
    targetTemp = 22.0;
  }


  wdt_enable(WDTO_2S);  


  // ADAFRUIT REQUIREMENT: Connect 3.3V to AREF pin!
  analogReference(EXTERNAL); 

  display.setBrightness(7, true); // True forces the display ON
  DrawScreen('A');

  pinMode(buttonUp, INPUT_PULLUP);
  pinMode(buttonDown, INPUT_PULLUP);
  pinMode(buttonConfirm, INPUT_PULLUP);
  DrawScreen('W');
  Serial.println("System Initialized...");
}

 // =================================================
   //     Buttons inputs and confirmation          //
// =================================================


int IO()
{
  int localTarget = 0;
  input = true;
  confirm = true;
  display.showNumberDec((int)localTarget);
  
  // Send initial 0 to Python
  Serial.print("[SCREEN] ");
  Serial.println(localTarget);

  while (input)
  {
    // ---> NEW: LISTEN TO PYTHON VIRTUAL BUTTONS <---
    if (Serial.available() > 0) {
      String pyCommand = Serial.readStringUntil('\n');
      pyCommand.trim(); 
      
      if (pyCommand == "UP") {
         localTarget += 10;
         display.showNumberDec((int)localTarget);  
         Serial.print("[SCREEN] "); 
         Serial.println(localTarget);
      }
      else if (pyCommand == "DOWN") {
         localTarget -= 10;
         if(localTarget < 0) localTarget = 0; 
         display.showNumberDec((int)localTarget);
         Serial.print("[SCREEN] "); 
         Serial.println(localTarget);
      }
      else if (pyCommand == "OK") {
         display.setSegments(SEG_LINES);
         Serial.println("[SCREEN] ----"); 
         delayWithWatchdog(500);
         EEPROM.put(0, localTarget);
         input = false; // Exit the loop!
      }
    }

    // ---> EXISTING: LISTEN TO PHYSICAL BREADBOARD BUTTONS <---
    if(input == true) 
    {
      if (digitalRead(buttonUp) == LOW) 
      {
         localTarget += 10;  
         display.showNumberDec((int)localTarget); 
         Serial.print("[SCREEN] ");
         Serial.println(localTarget);
         delayWithWatchdog(250);
      }
      else if (digitalRead(buttonDown) == LOW)
      {
        localTarget -= 10;
        if(localTarget < 0) localTarget = 0; 
        display.showNumberDec((int)localTarget);
        Serial.print("[SCREEN] ");
        Serial.println(localTarget);
        delayWithWatchdog(250);
      }
    }

    if(confirm == true && input == true)
    {
      if (digitalRead(buttonConfirm) == LOW)  
      {
         display.setSegments(SEG_LINES);
         Serial.println("[SCREEN] ----");
         delayWithWatchdog(500);
         
         while(digitalRead(buttonConfirm) == LOW) {delayWithWatchdog(10);} 
         input = false; 
      }
    }
  }
  return localTarget;
}

// =================================================
   //                 Chronologicals            //
// =================================================

void loop() {
  static int step = 0;
  static int time = 0;
  static int temp = 0;
  static unsigned long endTime = 0;


  wdt_reset();

  if (step == 0) {
    Serial.println("[STATE] 0: Displaying Menu Header");
    //firstly, word menu shows
    DrawScreen('M');
    step = 2; // AI: Skips the time menu completely
  }
  else if (step == 1) {
    Serial.println("[STATE] 1: Waiting for TIME input...");
    //secondly, the time word will show followed by blank then entering the input
    DrawScreen('T');
    time = IO(); 
    Serial.print("Time confirmed: ");
    Serial.println(time);
    step = 2;
  }
  else if (step == 2) {
    Serial.println("[STATE] 2: Waiting for TEMP input...");
    //thirdly, we ask user to prompt the temperature
    DrawScreen('P');
    temp = IO(); // then to cofirm
    targetTemp = temp;
    Serial.print("Temp confirmed: ");
    Serial.println(targetTemp);
    
    // Safety check so time is never 0
    //******if (time <= 0) time = 1; 
    
    // AI: Completely disabled the timer end calculation
    // endTime = millis() + ((unsigned long)time * 1000);
    DrawScreen('E');
    
    Serial.println("[STATE] 3: Timer and Sensor Logic Active");
    step = 3;
  }

  else if (step == 3) {
    //fourthly we use millis to claculate the time it finishes and during that time if we ever got over the temperature 
    //fifthly, once it finishes it draws we show ORDER  to indicate that the ORDER is already finished
    //fourthly we use millis to claculate the time it fin   ishes and during that time if we ever got over the temperature we show DONE 
    // Implement fourthly in the same newbie style I am doin

   // =================================================
   //               SENSORS AND HYSTRI LOGIC           //
// =================================================
    unsigned long currentMillis = millis();
    
    // AI: Commented out the timer expiration check
    // if (currentMillis < endTime) {
      if (currentMillis - previousMillis >= sensorInterval) {
        float dt = (currentMillis-previousMillis) /1000.0;
        //division handling
        if(dt==0)
        {
          dt=1;
        }
        previousMillis = currentMillis;
        
        currentTemp = getTemperature(thermistorPin);

        //target: 25 
        //currentTemp : 22
        error = targetTemp-currentTemp;
        integral +=error *dt;
        derivative=error-previousError;
        previousError=error;

        if(integral>100.0)
        {
          integral=100.0;
        }
        if(integral < -100.0)
        {
          integral = -100;
        }


         pidOutput = (Kp*error) + (Ki*integral) + (Kd*derivative);
        //Output Clamped
        if(pidOutput<0.0)
        {
          pidOutput = 0.0;
        }
        else if(pidOutput>100.0)
        {
          pidOutput = 100.0;
        }
        
        // Evaluate Hysteresis
        if (isHeatingMode) {
          if (currentTemp <= (targetTemp - hysteresis)) {
            isRelayOn = true;  
          } 
          else if (currentTemp >= targetTemp) {
            isRelayOn = false; 
          }
        } 
        else { // Cooling mode
          if (currentTemp >= (targetTemp + hysteresis)) {
            isRelayOn = true;  
          } 
          else if (currentTemp <= targetTemp) {
            isRelayOn = false; 
          }
        }

        // Print to Serial Monitor
        Serial.print("[STATUS] Room: "); 
        Serial.print(currentTemp);
        Serial.print(" C | Target: "); 
        Serial.print(targetTemp);
        Serial.println(isRelayOn ? " | Relay: ON" : " | Relay: OFF");
       
        // Update the TM1637 Display based on Relay State
        // we write another state to show Temprature and time temprature on the left side of the : and the time left on the right side
      
        //REMAINING TIME VALUE 

        //*****int timeLeft = (endTime - currentMillis) / 1000; 
        //*****if (timeLeft > 99) timeLeft = 99; // Cap at 99 so it fits on 2 digits
        
        //PIDOUTPUT VALUE
        int tempInt = (int)currentTemp;
        if(pidOutput > 99) pidOutput = 99;
        // Convert the 0-100% PID output into an 8-bit PWM value (0-255)
        int pwmValue = map((int)pidOutput, 0, 100, 0, 255);

        // Send the power pulse to the MOSFET Gate on Pin 6
        analogWrite(6, pwmValue);
        
        int combinedData = (tempInt * 100) + pidOutput;
        //

        Serial.print("[SCREEN] ");
        // --------> AI <--------
        // --- ADD THIS TO SEND TO PYTHON ---
        Serial.print("[SCREEN] ");
        Serial.print(tempInt);
        Serial.print(":"); // Add the colon
        // --
        // ***********Temperatuer
        //***********if (timeLeft < 10) Serial.print("0"); // Leading zero for single digits
        //***********Serial.println(timeLeft);
        if(pidOutput<10)
        {
          Serial.print("0");
        }
        Serial.println(pidOutput);
        // 0b01000000 turns on the Colon!
        display.showNumberDecEx(combinedData, 0b01000000, true);
      }
    // AI: Commented out the 'else' DONE logic and its braces
    // } //***else {
      // and once the timer ends we write done and nothing else gets displayed on the screen
      //*****display.setSegments(SEG_DONE);
      //*****while(true) {
        // Infinite loop so nothing else is displayed until Arduino is restarted!
        //***delayWithWatchdog(1000);
      //***}
    // }
  }
}

// =================================================
   //               MATH CALC FN            //
// =================================================

float getTemperature(int pin) {
  uint8_t i;
  float average_adc = 0;
  // Take samples in a row to average out the USB voltage ripple
  for (i = 0; i < NUMSAMPLES; i++) {
    // INVERTED ADC: Flips the direction so heating increases the value
    average_adc += (1023.0 - analogRead(pin));
    delayWithWatchdog(10);

  }
  average_adc /= NUMSAMPLES;
  
  if (average_adc <= 0) return 0; 
  if (average_adc >= 1023) return 999; 

  // ==========================================
  // ADAFRUIT THERMISTOR LOGIC
  // ==========================================
  
  // Convert the value to resistance
  float resistance = 1023.0 / average_adc - 1.0;
  resistance = SERIES_RESISTOR / resistance;
  
  // Steinhart-Hart Equation
  float temp = resistance / NOMINAL_RESISTANCE;       
  temp = log(temp);                                
  temp /= B_COEFFICIENT;                                
  temp += 1.0 / (NOMINAL_TEMPERATURE + 273.15); 
  temp = 1.0 / temp;                  
  temp -= 273.15;  

  // ==========================================
  // LOW PASS FILTER (Smoothing)
  // ==========================================
  
  static float xn1 = 25.0; 
  static float yn1 = 25.0;
  static bool firstRun = true;

  if (firstRun) {
    xn1 = temp;
    yn1 = temp;
    firstRun = false;
  }
  float filteredTemp = (0.969 * yn1) + (0.0155 * temp) + (0.0155 * xn1);
  xn1 = temp;
  yn1 = filteredTemp;

  // =================================================
  //               Sensor Fault Detection         
  // =================================================
  // Operation Range: 0°C to 100°C
  if (filteredTemp < 0.0 || filteredTemp > 100.0) // failure state
  {
    analogWrite(6, 0); // mosfet pin OFF
    isRelayOn = false;
    DrawScreen('E'); // display error to user (fixed casing)
    Serial.println("[SCREEN] ERROR! Sensor Fault Detected"); // fixed casing
    return -999.0; // fixed missing semicolon & return type
  }
  
  return filteredTemp;
}
