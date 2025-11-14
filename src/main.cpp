#include <Arduino.h>
/* Pro Micro Test Code
   by: Nathan Seidle
   modified by: Jim Lindblom
   SparkFun Electronics
   date: September 16, 2013
   license: Public Domain - please use this code however you'd like.
   It's provided as a learning tool.

   This code is provided to show how to control the SparkFun
   ProMicro's TX and RX LEDs within a sketch. It also serves
   to explain the difference between Serial.print() and
   Serial1.print().
*/

static const uint16_t DEBOUNCE_MS = 6;

// Scan timing
static const uint16_t SCAN_SETTLE_US = 5; // time to allow signals to settle after switching column
static const uint32_t SCAN_CYCLE_TARGET_US = 1000; // ~1 kHz full-matrix scan target (best-effort)
static const int NUM_ROW = 8;
static const int NUM_COL = 13;

// 8x13 keyboard matrix - QWERTY layout
String keyboard[NUM_ROW][NUM_COL] = {
    // Col: 0    1    2    3    4    5    6    7    8    9    10   11   12
    {"U", "Y", "T", "TAB", "F5", "R", "E", "Q", "", "W", "F13", "I", "O"}, // Row 0
    {"LINEINSCHAR", "", "NUM4", "SPACE", "F16", "NUMDOT", "-", "FUNC", "PREV", "F8", "P", "NUM9", "HOME"}, // Row 1
    {"2", "RIGHT", "NUM1", "BACK", "F12", "NUM5", "INSERT", "CAPS", "[", "RSHIFT", "", "LEFT", "DEL"}, // Row 2
    {"8", "7", "6", "1", "F4", "5", "4", "2", "-", "3", "=", "9", "0"}, // Row 3
    {"SCRNCLRLINE", "SETUP", "NUM7", "F10", "F9", "NUM6", "BREAK", "Esc", ";", "`", "F14", "\\", "PRINTSEND"}, // Row 4
    {"DOWN", "", "NUM0", "F1", "F3", "DEL", "ENTER", "F2", "]", "UP", "NUM8", ",", "RETURN"}, // Row 5
    {"<", "M", "N", "Z", "F7", "B", "V", "X", "'", "C", "F15", ".", "?"}, // Row 6
    {"H", "G", "F", "CTRL", "F6", "L", "D", "A", "", "S", "F11", "J", "K"} // Row 7
};

int RXLED = 17; // The RX LED has a defined Arduino pin
// Note: The TX LED was not so lucky, we'll need to use pre-defined
// macros (TXLED1, TXLED0) to control that.
// (We could use the same macros for the RX LED too -- RXLED1,
//  and RXLED0.)

int ROW_BIT2_C = 2; //C
int ROW_BIT1_B = 3; //B
int ROW_BIT0_A = 4; //A
int COL_BIT3_A = 5; //A
int COL_BIT5_1C2C = 6; //1C,2C
int COL_BIT6_1G2G = 7; //1G,2G
int COL_BIT4_B = 8; //B
int KEY_RETURN = 9;


// LED for visual feedback (Teensy 4.1 onboard LED is 13)
static const uint8_t LED_PIN = 13;

// State storage
static bool stableState[NUM_ROW][NUM_COL]; // debounced stable state (true=pressed)
static bool lastReadState[NUM_ROW][NUM_COL]; // last instantaneous read state
static uint32_t lastChangeMs[NUM_ROW][NUM_COL]; // last time the instantaneous state changed

// Track which column is currently driven
static int activeCol = -1;

// Convert decimal number to binary boolean array
// bits: number of bits in the array (e.g., 8 for byte, 16 for int)
// value: the decimal number to convert
// result: boolean array to store the binary representation (LSB at index 0)
void decimalToBinary(int value, bool result[], int bits) {
    for (int i = 0; i < bits; i++) {
        result[i] = (value >> i) & 0x01; // Extract bit i
    }
}

static const int NUM_ROW_BITS = 3;
static const int NUM_COL_BITS = 4;

boolean rowAddress[NUM_ROW_BITS] = {false, false, false};
boolean colAddress[NUM_COL_BITS] = {false, false, false, false};

void setup() {
    Serial.println("Initialize Serial Monitor");
    Serial.begin(9600); //This pipes to the serial monitor
    delay(500);

    pinMode(KEY_RETURN, INPUT_PULLUP); //
    pinMode(ROW_BIT0_A, OUTPUT); //
    pinMode(ROW_BIT1_B, OUTPUT); //
    pinMode(ROW_BIT2_C, OUTPUT); //
    pinMode(COL_BIT3_A, OUTPUT); //
    pinMode(COL_BIT4_B, OUTPUT); //
    pinMode(COL_BIT5_1C2C, OUTPUT); //
    pinMode(COL_BIT6_1G2G, OUTPUT); //

    pinMode(RXLED, OUTPUT); // Set RX LED as an output
    // digitalWrite(RXLED, HIGH);
}

static bool readKeyPressed() {
    return digitalRead(KEY_RETURN) == LOW;
}


void loop() {
    const uint32_t nowMs = millis();

    for (int col = 0; col < NUM_COL; col++) {
        decimalToBinary(col, colAddress, NUM_COL_BITS);
        digitalWrite(COL_BIT3_A, colAddress[0]);
        digitalWrite(COL_BIT4_B, colAddress[1]);
        digitalWrite(COL_BIT5_1C2C, colAddress[2]);
        digitalWrite(COL_BIT6_1G2G, colAddress[3]);
        // Serial.println("A:" + String(colAddress[0]) + ", B:"
        //                + String(colAddress[1])
        //                + ", 1C2C:"
        //                + String(colAddress[2])
        //                + ", 1G2G:"
        //                + String(colAddress[3]));
        for (int row = 0; row < NUM_ROW; row++) {
            decimalToBinary(row, rowAddress, NUM_ROW_BITS);
            digitalWrite(ROW_BIT0_A, rowAddress[0]);
            digitalWrite(ROW_BIT1_B, rowAddress[1]);
            digitalWrite(ROW_BIT2_C, rowAddress[2]);
            // Serial.println("A:" + String(rowAddress[0]) + ", B:"
            //                + String(rowAddress[1])
            //                + ", C:"
            //                + String(rowAddress[2]));
            const bool instantPressed = readKeyPressed();

            if (instantPressed != lastReadState[row][col]) {
                lastReadState[row][col] = instantPressed;
                lastChangeMs[row][col] = nowMs;
            } else {
                if (nowMs - lastChangeMs[row][col] > DEBOUNCE_MS) {
                    if (stableState[row][col] != instantPressed) {
                        stableState[row][col] = instantPressed;
                        if (instantPressed) {
                            Serial.print(F("Pressed key="));
                            Serial.print(keyboard[row][col]);
                            Serial.print(F(" (r="));
                            Serial.print(row);
                            Serial.print(F(" c="));
                            Serial.print(col);
                            Serial.println(F(")"));
                        } else {
                            Serial.print(F("Released key="));
                            Serial.print(keyboard[row][col]);
                            Serial.print(F(" r="));
                            Serial.print(row);
                            Serial.print(F(" c="));
                            Serial.print(col);
                            Serial.println(F(")"));
                        }
                    }
                    digitalWrite(RXLED, instantPressed ? LOW : HIGH); // set the RX LED ON
                }
            }
        }
    }
}

// void loop() {
//     // Serial.println("Hello world!"); // Print "Hello World" to the Serial Monitor
//
//     digitalWrite(COL_BIT6_1G2G,LOW);
//     digitalWrite(COL_BIT5_1C2C, HIGH);
//     digitalWrite(COL_BIT3_A, LOW);
//     digitalWrite(COL_BIT4_B, LOW);
//
//     for (int i = 0; i < 3; i++) {
//         digitalWrite(ROW_BIT0_A, (i & 0x01) ? HIGH : LOW);
//         digitalWrite(ROW_BIT1_B, (i & 0x02) ? HIGH : LOW);
//         digitalWrite(ROW_BIT2_C, (i & 0x4) ? HIGH : LOW);
//         delay(20);
//         digitalWrite(RXLED, digitalRead(KEY_RETURN)); // set the RX LED ON
//     }
// }
