#include <Arduino.h>
#include <Keyboard.h>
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
    {"LINE_INS_CHAR", "", "4_P", "SPACE", "F16", "._P", "-", "FUNC", "PREV", "F8", "P", "9_P", "HOME"}, // Row 1
    {"2_P", "RIGHT", "1_P", "BACK", "F12", "5_P", "INSERT", "CAPS", "[", "SHIFT", "", "LEFT", "DEL"}, // Row 2
    {"8", "7", "6", "1", "F4", "5", "4", "2", "-", "3", "=", "9", "0"}, // Row 3
    {"SCRN_CLR_LINE", "SETUP", "7_P", "F10", "F9", "6_P", "BREAK", "ESC", ";", "`", "F14", "\\", "PRINT_SEND"}, // Row 4
    {"DOWN", "", "0_P", "F1", "F3", "DEL", "ENTER_P", "F2", "]", "UP", "8_P", ",", "RETURN"}, // Row 5
    {",", "M", "N", "Z", "F7", "B", "V", "X", "'", "C", "F15", ".", "/"}, // Row 6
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
int KEY_STATUS = 9;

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

// Forward decls
static void handleKeyEvent(const String &label, bool pressed);

static void pressSpecial(uint8_t keycode);

static void releaseSpecial(uint8_t keycode);

void setup() {
    Serial.println("Initialize Serial Monitor");
    Serial.begin(9600); //This pipes to the serial monitor
    delay(500);

    pinMode(KEY_STATUS, INPUT_PULLUP); //
    pinMode(ROW_BIT0_A, OUTPUT); //
    pinMode(ROW_BIT1_B, OUTPUT); //
    pinMode(ROW_BIT2_C, OUTPUT); //
    pinMode(COL_BIT3_A, OUTPUT); //
    pinMode(COL_BIT4_B, OUTPUT); //
    pinMode(COL_BIT5_1C2C, OUTPUT); //
    pinMode(COL_BIT6_1G2G, OUTPUT); //

    pinMode(RXLED, OUTPUT); // Set RX LED as an output

    // Start USB keyboard interface
    Keyboard.begin();
    // digitalWrite(RXLED, HIGH);
}

static bool readKeyPressed() {
    return digitalRead(KEY_STATUS) == LOW;
}

// Map matrix label to USB HID events via Arduino Keyboard library
static void handleKeyEvent(const String &label, bool pressed) {
    if (label.length() == 0) return; // empty slot

    // Modifiers
    if (label == "SHIFT") {
        if (pressed) Keyboard.press(KEY_LEFT_SHIFT);
        else Keyboard.release(KEY_LEFT_SHIFT);
        return;
    }
    if (label == "CTRL") {
        if (pressed) Keyboard.press(KEY_LEFT_CTRL);
        else Keyboard.release(KEY_LEFT_CTRL);
        return;
    }

    // Locks and special toggles
    if (label == "CAPS") {
        if (pressed) {
            Keyboard.press(KEY_CAPS_LOCK);
            Keyboard.release(KEY_CAPS_LOCK);
        }
        return;
    }

    // Named controls
    if (label == "ESC") {
        if (pressed) Keyboard.press(KEY_ESC);
        else Keyboard.release(KEY_ESC);
        return;
    }
    if (label == "TAB") {
        if (pressed) Keyboard.press(KEY_TAB);
        else Keyboard.release(KEY_TAB);
        return;
    }
    if (label == "BACK") {
        if (pressed) Keyboard.press(KEY_BACKSPACE);
        else Keyboard.release(KEY_BACKSPACE);
        return;
    }
    if (label == "RETURN" || label == "ENTER_P") {
        if (pressed) Keyboard.press('\n');
        else Keyboard.release('\n');
        return;
    }
    if (label == "SPACE") {
        if (pressed) Keyboard.press(' ');
        else Keyboard.release(' ');
        return;
    }

    if (label == "LEFT") {
        if (pressed) Keyboard.press(KEY_LEFT_ARROW);
        else Keyboard.release(KEY_LEFT_ARROW);
        return;
    }
    if (label == "RIGHT") {
        if (pressed) Keyboard.press(KEY_RIGHT_ARROW);
        else Keyboard.release(KEY_RIGHT_ARROW);
        return;
    }
    if (label == "UP") {
        if (pressed) Keyboard.press(KEY_UP_ARROW);
        else Keyboard.release(KEY_UP_ARROW);
        return;
    }
    if (label == "DOWN") {
        if (pressed) Keyboard.press(KEY_DOWN_ARROW);
        else Keyboard.release(KEY_DOWN_ARROW);
        return;
    }

    if (label == "HOME") {
        if (pressed) Keyboard.press(KEY_HOME);
        else Keyboard.release(KEY_HOME);
        return;
    }
    if (label == "INSERT") {
        if (pressed) Keyboard.press(KEY_INSERT);
        else Keyboard.release(KEY_INSERT);
        return;
    }
    if (label == "DEL") {
        if (pressed) Keyboard.press(KEY_DELETE);
        else Keyboard.release(KEY_DELETE);
        return;
    }

    // Function keys F1..F12 (F13+ not supported by default Arduino Keyboard)
    if (label == "F1") {
        if (pressed) Keyboard.press(KEY_F1);
        else Keyboard.release(KEY_F1);
        return;
    }
    if (label == "F2") {
        if (pressed) Keyboard.press(KEY_F2);
        else Keyboard.release(KEY_F2);
        return;
    }
    if (label == "F3") {
        if (pressed) Keyboard.press(KEY_F3);
        else Keyboard.release(KEY_F3);
        return;
    }
    if (label == "F4") {
        if (pressed) Keyboard.press(KEY_F4);
        else Keyboard.release(KEY_F4);
        return;
    }
    if (label == "F5") {
        if (pressed) Keyboard.press(KEY_F5);
        else Keyboard.release(KEY_F5);
        return;
    }
    if (label == "F6") {
        if (pressed) Keyboard.press(KEY_F6);
        else Keyboard.release(KEY_F6);
        return;
    }
    if (label == "F7") {
        if (pressed) Keyboard.press(KEY_F7);
        else Keyboard.release(KEY_F7);
        return;
    }
    if (label == "F8") {
        if (pressed) Keyboard.press(KEY_F8);
        else Keyboard.release(KEY_F8);
        return;
    }
    if (label == "F9") {
        if (pressed) Keyboard.press(KEY_F9);
        else Keyboard.release(KEY_F9);
        return;
    }
    if (label == "F10") {
        if (pressed) Keyboard.press(KEY_F10);
        else Keyboard.release(KEY_F10);
        return;
    }
    if (label == "F11") {
        if (pressed) Keyboard.press(KEY_F11);
        else Keyboard.release(KEY_F11);
        return;
    }
    if (label == "F12") {
        if (pressed) Keyboard.press(KEY_F12);
        else Keyboard.release(KEY_F12);
        return;
    }

    // Single-character labels and punctuation
    if (label.length() == 1) {
        char c = label.charAt(0);
        if (c >= 'A' && c <= 'Z') {
            // Send unshifted letter; external SHIFT key controls capitalization
            char lower = c - 'A' + 'a';
            if (pressed) Keyboard.press(lower);
            else Keyboard.release(lower);
            return;
        }
        // Digits and punctuation: send as-is
        if (pressed) Keyboard.press(c);
        else Keyboard.release(c);
        return;
    }

    // Unsupported / TODO keys: F13–F16, keypad-specific (e.g., "1_P"), custom labels
    if (pressed) {
        Serial.print(F("[HID] Unmapped key pressed: "));
        Serial.println(label);
    } else {
        Serial.print(F("[HID] Unmapped key released: "));
        Serial.println(label);
    }
}

static void pressSpecial(uint8_t keycode) { Keyboard.press(keycode); }
static void releaseSpecial(uint8_t keycode) { Keyboard.release(keycode); }

void printColumnPins() {
    Serial.println("A:" + String(colAddress[0]) + ", B:"
                   + String(colAddress[1])
                   + ", 1C2C:"
                   + String(colAddress[2])
                   + ", 1G2G:"
                   + String(colAddress[3]));
}

void printRowPins() {
    Serial.println("A:" + String(rowAddress[0]) + ", B:"
                   + String(rowAddress[1])
                   + ", C:"
                   + String(rowAddress[2]));
}


void loop() {
    const uint32_t nowMs = millis();

    for (int col = 0; col < NUM_COL; col++) {
        decimalToBinary(col, colAddress, NUM_COL_BITS);
        digitalWrite(COL_BIT3_A, colAddress[0]);
        digitalWrite(COL_BIT4_B, colAddress[1]);
        digitalWrite(COL_BIT5_1C2C, colAddress[2]);
        digitalWrite(COL_BIT6_1G2G, colAddress[3]);
        for (int row = 0; row < NUM_ROW; row++) {
            decimalToBinary(row, rowAddress, NUM_ROW_BITS);
            digitalWrite(ROW_BIT0_A, rowAddress[0]);
            digitalWrite(ROW_BIT1_B, rowAddress[1]);
            digitalWrite(ROW_BIT2_C, rowAddress[2]);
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
                            Serial.print(F(" (r="));
                            Serial.print(row);
                            Serial.print(F(" c="));
                            Serial.print(col);
                            Serial.println(F(")"));
                        }
                        handleKeyEvent(keyboard[row][col], instantPressed);
                    }
                    digitalWrite(RXLED, instantPressed ? LOW : HIGH); // set the RX LED ON
                }
            }
        }
    }
}
