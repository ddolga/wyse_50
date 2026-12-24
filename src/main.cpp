#include <Arduino.h>
#include <Keyboard.h>
#include "SpecialKeys.h"

static const uint16_t DEBOUNCE_MS = 6;

// Scan timing
static const uint16_t SCAN_SETTLE_US = 5; // time to allow signals to settle after switching column
static const uint32_t SCAN_CYCLE_TARGET_US = 1000; // ~1 kHz full-matrix scan target (best-effort)
static const int NUM_ROW = 8;
static const int NUM_COL = 13;

// 8x13 keyboard matrix - QWERTY layout
const char *keyboard[NUM_ROW][NUM_COL] = {
    // Col: 0    1    2    3    4    5    6    7    8    9    10   11   12
    {"U", "Y", "T", K_TAB, K_F5, "R", "E", "Q", "", "W", K_F13, "I", "O"}, // Row 0
    {K_LINE_INS_CHAR, "", K_PAD_4, K_SPACE, K_F16, K_PAD_DOT, K_PAD_MINUS, K_FUNC, K_PREV, K_F8, "P", K_PAD_9, K_HOME},
    // Row 1
    {K_PAD_2, K_RIGHT, K_PAD_1, K_BACK, K_F12, K_PAD_5, K_INSERT, K_CAPS, "[", K_SHIFT, K_PAD_3, K_LEFT, K_DEL},
    // Row 2
    {"8", "7", "6", "1", K_F4, "5", "4", "2", "-", "3", "=", "9", "0"}, // Row 3
    {K_SCRN_CLR_LINE, K_SETUP, K_PAD_7, K_F10, K_F9, K_PAD_6, K_BREAK, K_F1, ";", "`", K_F14, "\\", K_PRINT_SEND},
    // Row 4
    {K_DOWN, "", K_PAD_0, K_ESC, K_F3, K_DEL, K_PAD_ENTER, K_F2, "]", K_UP, K_PAD_8, K_PAD_COMMA, K_RETURN}, // Row 5
    {",", "M", "N", "Z", K_F7, "B", "V", "X", "'", "C", K_F15, ".", "/"}, // Row 6
    {"H", "G", "F", K_CTRL, K_F6, "L", "D", "A", "", "S", K_F11, "J", "K"} // Row 7
};

int RXLED = 17; // The RX LED has a defined Arduino pin
// Note: The TX LED was not so lucky, we'll need to use pre-defined
// macros (TXLED1, TXLED0) to control that.
// (We could use the same macros for the RX LED too -- RXLED1,
//  and RXLED0.)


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

static const int NUM_ADDRESS_BITS = 7;
boolean keyAddressBits[NUM_ADDRESS_BITS] = {false, false, false, false, false, false, false};
// int START_PIN = 2;
int ITTY_BITTY_BABY[NUM_ADDRESS_BITS] = {
    4, // BIT-0 | JP-6 | A
    3, // BIT-1 | JP-5 | B
    2, // BIT-2 | JP-4 | C
    5, // BIT-3 | JP-7 | A
    8, // BIT-4 | JP-10 | B
    6, // BIT-5 | JP-8 | 1C, 2C
    7, // BIT-6 | JP-9 | 1G, 2G
};
int KEY_STATUS = 9;

// Forward declsstatic void pressSpecial(uint8_t keycode);

static void releaseSpecial(uint8_t keycode);

bool endsWith(const char *str, const char *suffix) {
    size_t strLen = strlen(str);
    size_t suffixLen = strlen(suffix);

    if (suffixLen > strLen) {
        return false;
    }

    return strcmp(str + strLen - suffixLen, suffix) == 0;
}


void setup() {
    Serial.println("Initialize Serial Monitor");
    Serial.begin(9600); //This pipes to the serial monitor
    delay(500);

    pinMode(KEY_STATUS, INPUT_PULLUP); //
    for (int pin = 0; pin < NUM_ADDRESS_BITS; pin++) {
        pinMode(ITTY_BITTY_BABY[pin],OUTPUT);
    }
    // pinMode(ROW_BIT0_A, OUTPUT); //
    // pinMode(ROW_BIT1_B, OUTPUT); //
    // pinMode(ROW_BIT2_C, OUTPUT); //
    // pinMode(COL_BIT3_A, OUTPUT); //
    // pinMode(COL_BIT4_B, OUTPUT); //
    // pinMode(COL_BIT5_1C2C, OUTPUT); //
    // pinMode(COL_BIT6_1G2G, OUTPUT); //

    pinMode(RXLED, OUTPUT); // Set RX LED as an output

    // Start USB keyboard interface
    Keyboard.begin();
    // digitalWrite(RXLED, HIGH);
}

static bool readKeyPressed() {
    delayMicroseconds(SCAN_SETTLE_US);
    return digitalRead(KEY_STATUS) == LOW;
}

// Map matrix labelStr to USB HID events via Arduino Keyboard library
static void handleKeyEvent(const char *label, bool pressed) {
    if (strlen(label) == 0) return; // empty slot
    const String labelStr = String(label);
    // Modifiers
    if (labelStr == K_SHIFT) {
        if (pressed) Keyboard.press(KEY_LEFT_SHIFT);
        else Keyboard.release(KEY_LEFT_SHIFT);
        return;
    }
    if (labelStr == K_CTRL) {
        if (pressed) Keyboard.press(KEY_LEFT_CTRL);
        else Keyboard.release(KEY_LEFT_CTRL);
        return;
    }

    // Locks and special toggles
    if (labelStr == K_CAPS) {
        if (pressed) {
            Keyboard.press(KEY_CAPS_LOCK);
            Keyboard.release(KEY_CAPS_LOCK);
        }
        return;
    }

    // NumLock Toggle
    if (labelStr == K_LINE_INS_CHAR) {
        if (pressed) {
            Keyboard.press(KEY_NUM_LOCK);
            Keyboard.release(KEY_NUM_LOCK);
        }
        return;
    }

    // Named controls
    if (labelStr == K_ESC) {
        if (pressed) Keyboard.press(KEY_ESC);
        else Keyboard.release(KEY_ESC);
        return;
    }
    if (labelStr == K_TAB) {
        if (pressed) Keyboard.press(KEY_TAB);
        else Keyboard.release(KEY_TAB);
        return;
    }
    if (labelStr == K_FUNC) {
        if (pressed) Keyboard.press(KEY_LEFT_ALT);
        else Keyboard.release(KEY_LEFT_ALT);
        return;
    }
    if (labelStr == K_PRINT_SEND) {
        if (pressed) Keyboard.press(KEY_PRINT_SCREEN);
        else Keyboard.release(KEY_PRINT_SCREEN);
        return;
    }
    if (labelStr == K_BACK) {
        if (pressed) Keyboard.press(KEY_BACKSPACE);
        else Keyboard.release(KEY_BACKSPACE);
        return;
    }
    if (labelStr == K_RETURN) {
        if (pressed) Keyboard.press(KEY_RETURN);
        else Keyboard.release(KEY_RETURN);
        return;
    }
    if (labelStr == K_SPACE) {
        if (pressed) Keyboard.press(' ');
        else Keyboard.release(' ');
        return;
    }

    if (labelStr == K_LEFT) {
        if (pressed) Keyboard.press(KEY_LEFT_ARROW);
        else Keyboard.release(KEY_LEFT_ARROW);
        return;
    }
    if (labelStr == K_RIGHT) {
        if (pressed) Keyboard.press(KEY_RIGHT_ARROW);
        else Keyboard.release(KEY_RIGHT_ARROW);
        return;
    }
    if (labelStr == K_UP) {
        if (pressed) Keyboard.press(KEY_UP_ARROW);
        else Keyboard.release(KEY_UP_ARROW);
        return;
    }
    if (labelStr == K_DOWN) {
        if (pressed) Keyboard.press(KEY_DOWN_ARROW);
        else Keyboard.release(KEY_DOWN_ARROW);
        return;
    }

    if (labelStr == K_HOME) {
        if (pressed) Keyboard.press(KEY_HOME);
        else Keyboard.release(KEY_HOME);
        return;
    }
    if (labelStr == K_INSERT) {
        if (pressed) Keyboard.press(KEY_INSERT);
        else Keyboard.release(KEY_INSERT);
        return;
    }
    if (labelStr == K_DEL) {
        if (pressed) Keyboard.press(KEY_DELETE);
        else Keyboard.release(KEY_DELETE);
        return;
    }

    // Function keys F1..F12 (F13+ not supported by default Arduino Keyboard)
    if (labelStr == K_F1) {
        if (pressed) Keyboard.press(KEY_F1);
        else Keyboard.release(KEY_F1);
        return;
    }
    if (labelStr == K_F2) {
        if (pressed) Keyboard.press(KEY_F2);
        else Keyboard.release(KEY_F2);
        return;
    }
    if (labelStr == K_F3) {
        if (pressed) Keyboard.press(KEY_F3);
        else Keyboard.release(KEY_F3);
        return;
    }
    if (labelStr == K_F4) {
        if (pressed) Keyboard.press(KEY_F4);
        else Keyboard.release(KEY_F4);
        return;
    }
    if (labelStr == K_F5) {
        if (pressed) Keyboard.press(KEY_F5);
        else Keyboard.release(KEY_F5);
        return;
    }
    if (labelStr == K_F6) {
        if (pressed) Keyboard.press(KEY_F6);
        else Keyboard.release(KEY_F6);
        return;
    }
    if (labelStr == K_F7) {
        if (pressed) Keyboard.press(KEY_F7);
        else Keyboard.release(KEY_F7);
        return;
    }
    if (labelStr == K_F8) {
        if (pressed) Keyboard.press(KEY_F8);
        else Keyboard.release(KEY_F8);
        return;
    }
    if (labelStr == K_F9) {
        if (pressed) Keyboard.press(KEY_F9);
        else Keyboard.release(KEY_F9);
        return;
    }
    if (labelStr == K_F10) {
        if (pressed) Keyboard.press(KEY_F10);
        else Keyboard.release(KEY_F10);
        return;
    }
    if (labelStr == K_F11) {
        if (pressed) Keyboard.press(KEY_F11);
        else Keyboard.release(KEY_F11);
        return;
    }
    if (labelStr == K_F12) {
        if (pressed) Keyboard.press(KEY_F12);
        else Keyboard.release(KEY_F12);
        return;
    }

    if (labelStr.endsWith("_P")) {
        // if (endsWith(label, "_P")) {
        const String labelNoSuffix = labelStr.substring(0, labelStr.length() - 2);

        if (labelNoSuffix == "ENTER") {
            if (pressed) Keyboard.press(KEY_KP_ENTER);
            else Keyboard.release(KEY_KP_ENTER);
            return;
        }


        if (pressed) {
            switch (labelNoSuffix.charAt(0)) {
                case '0': Keyboard.press(KEY_KP_0);
                    break;
                case '1': Keyboard.press(KEY_KP_1);
                    break;
                case '2': Keyboard.press(KEY_KP_2);
                    break;
                case '3': Keyboard.press(KEY_KP_3);
                    break;
                case '4': Keyboard.press(KEY_KP_4);
                    break;
                case '5': Keyboard.press(KEY_KP_5);
                    break;
                case '6': Keyboard.press(KEY_KP_6);
                    break;
                case '7': Keyboard.press(KEY_KP_7);
                    break;
                case '8': Keyboard.press(KEY_KP_8);
                    break;
                case '9': Keyboard.press(KEY_KP_9);
                    break;
                case '.': Keyboard.press(KEY_KP_DOT);
                    break;
                case '-': Keyboard.press(KEY_KP_MINUS);
                    break;
                case ',': Keyboard.press(',');
                    break;
            }
        } else {
            switch (labelNoSuffix.charAt(0)) {
                case '0': Keyboard.release(KEY_KP_0);
                    break;
                case '1': Keyboard.release(KEY_KP_1);
                    break;
                case '2': Keyboard.release(KEY_KP_2);
                    break;
                case '3': Keyboard.release(KEY_KP_3);
                    break;
                case '4': Keyboard.release(KEY_KP_4);
                    break;
                case '5': Keyboard.release(KEY_KP_5);
                    break;
                case '6': Keyboard.release(KEY_KP_6);
                    break;
                case '7': Keyboard.release(KEY_KP_7);
                    break;
                case '8': Keyboard.release(KEY_KP_8);
                    break;
                case '9': Keyboard.release(KEY_KP_9);
                    break;
                case '.': Keyboard.release(KEY_KP_DOT);
                    break;
                case '-': Keyboard.release(KEY_KP_MINUS);
                    break;
                case ',': Keyboard.release(',');
                    break;
            }
        }
        return;
    }

    // Single-character labels and punctuation
    if (labelStr.length() == 1) {
        char c = labelStr.charAt(0);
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

    // Unsupported / TODO keys: F13–F16, custom labels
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
    Serial.println("A:" + String(keyAddressBits[3]) + ", B:"
                   + String(keyAddressBits[4])
                   + ", 1C2C:"
                   + String(keyAddressBits[5])
                   + ", 1G2G:"
                   + String(keyAddressBits[6]));
}

void printRowPins() {
    Serial.println("A:" + String(keyAddressBits[0]) + ", B:"
                   + String(keyAddressBits[1])
                   + ", C:"
                   + String(keyAddressBits[2]));
}


void loop() {
    const uint32_t nowMs = millis();
    int keyIndex = 0;

    for (int col = 0; col < NUM_COL; col++) {
        for (int row = 0; row < NUM_ROW; row++) {
            // rows
            decimalToBinary(keyIndex++, keyAddressBits, NUM_ADDRESS_BITS);
            for (int bit = 0; bit < NUM_ADDRESS_BITS; bit++) {
                digitalWrite(ITTY_BITTY_BABY[bit], keyAddressBits[bit]);
            }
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
