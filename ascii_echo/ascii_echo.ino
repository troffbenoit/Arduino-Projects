/*
  ASCII / BYTE LOOKUP TOOL
  Board: Arduino Uno / Adafruit Metro 328
  Baud : 115200

  Purpose:
  - User enters a decimal value from 0 to 255.
  - Arduino reports:
      Decimal value
      Hex value
      Binary value
      ASCII meaning
      Printable character when applicable

  NASA-style habits used:
  - Simple control flow
  - Bounded input range
  - No dynamic memory
  - No recursion
  - Small functions
  - Explicit constants
  - Defensive input handling
*/

const unsigned long SERIAL_BAUD_RATE = 115200;

const int MIN_BYTE_VALUE = 0;
const int MAX_BYTE_VALUE = 255;

const int ASCII_PRINTABLE_FIRST = 32;
const int ASCII_PRINTABLE_LAST  = 126;
const int ASCII_DELETE          = 127;


/*
  Return the standard ASCII control-code name.

  This function handles:
  - 0 through 31
  - 127

  All other values return an empty string.
*/
const char *getAsciiControlName(int value)
{
  switch (value)
  {
    case 0:   return "NUL (Null)";
    case 1:   return "SOH (Start of Heading)";
    case 2:   return "STX (Start of Text)";
    case 3:   return "ETX (End of Text)";
    case 4:   return "EOT (End of Transmission)";
    case 5:   return "ENQ (Enquiry)";
    case 6:   return "ACK (Acknowledge)";
    case 7:   return "BEL (Bell)";
    case 8:   return "BS (Backspace)";
    case 9:   return "HT (Horizontal Tab)";
    case 10:  return "LF (Line Feed)";
    case 11:  return "VT (Vertical Tab)";
    case 12:  return "FF (Form Feed)";
    case 13:  return "CR (Carriage Return)";
    case 14:  return "SO (Shift Out)";
    case 15:  return "SI (Shift In)";
    case 16:  return "DLE (Data Link Escape)";
    case 17:  return "DC1 (Device Control 1 / XON)";
    case 18:  return "DC2 (Device Control 2)";
    case 19:  return "DC3 (Device Control 3 / XOFF)";
    case 20:  return "DC4 (Device Control 4)";
    case 21:  return "NAK (Negative Acknowledge)";
    case 22:  return "SYN (Synchronous Idle)";
    case 23:  return "ETB (End of Transmission Block)";
    case 24:  return "CAN (Cancel)";
    case 25:  return "EM (End of Medium)";
    case 26:  return "SUB (Substitute)";
    case 27:  return "ESC (Escape)";
    case 28:  return "FS (File Separator)";
    case 29:  return "GS (Group Separator)";
    case 30:  return "RS (Record Separator)";
    case 31:  return "US (Unit Separator)";
    case 127: return "DEL (Delete)";
    default:  return "";
  }
}


/*
  Print an 8-bit binary value.

  Example:
  value = 65
  output = 01000001
*/
void printBinary8(int value)
{
  for (int bitPosition = 7; bitPosition >= 0; bitPosition--)
  {
    int bitValue = bitRead(value, bitPosition);
    Serial.print(bitValue);
  }
}


/*
  Print the hexadecimal value as two digits.

  Example:
  7   -> 0x07
  65  -> 0x41
  255 -> 0xFF
*/
void printHex8(int value)
{
  Serial.print("0x");

  if (value < 16)
  {
    Serial.print('0');
  }

  Serial.print(value, HEX);
}


/*
  Print the ASCII meaning of the byte.

  Ranges:
  - 0 to 31    : ASCII control codes
  - 32 to 126  : printable ASCII characters
  - 127        : DEL control code
  - 128 to 255 : extended byte values, not standard 7-bit ASCII
*/
void printAsciiMeaning(int value)
{
  const char *controlName = getAsciiControlName(value);

  if (controlName[0] != '\0')
  {
    Serial.println(controlName);
  }
  else if ((value >= ASCII_PRINTABLE_FIRST) && (value <= ASCII_PRINTABLE_LAST))
  {
    Serial.print("Printable character: '");
    Serial.write((byte)value);
    Serial.println("'");
  }
  else
  {
    Serial.println("Extended byte value, not standard 7-bit ASCII");
  }
}


/*
  Print one complete report for the decimal value entered.
*/
void printByteReport(int value)
{
  Serial.println();
  Serial.println("----- BYTE REPORT -----");

  Serial.print("Decimal : ");
  Serial.println(value);

  Serial.print("Hex     : ");
  printHex8(value);
  Serial.println();

  Serial.print("Binary  : ");
  printBinary8(value);
  Serial.println();

  Serial.print("ASCII   : ");
  printAsciiMeaning(value);

  Serial.println("-----------------------");
  Serial.println();
}


/*
  Clear anything left in the serial input buffer.

  This removes leftover newline or carriage-return characters
  after parseInt() reads the number.
*/
void clearSerialInputBuffer(void)
{
  while (Serial.available() > 0)
  {
    (void)Serial.read();
  }
}


/*
  Print startup/help message.
*/
void printHelp(void)
{
  Serial.println();
  Serial.println("ASCII / BYTE LOOKUP TOOL");
  Serial.println("Enter a decimal value from 0 to 255.");
  Serial.println();
  Serial.println("Examples:");
  Serial.println("  7   -> BEL (Bell)");
  Serial.println("  10  -> LF (Line Feed)");
  Serial.println("  13  -> CR (Carriage Return)");
  Serial.println("  65  -> 'A'");
  Serial.println("  127 -> DEL (Delete)");
  Serial.println("  255 -> Extended byte value");
  Serial.println();
}


/*
  Arduino setup runs once after reset.
*/
void setup()
{
  Serial.begin(SERIAL_BAUD_RATE);

  printHelp();

  Serial.println("Ready.");
  Serial.println("Enter decimal value:");
}


/*
  Arduino loop runs forever.
*/
void loop()
{
  if (Serial.available() > 0)
  {
    int value = Serial.parseInt();

    clearSerialInputBuffer();

    if ((value >= MIN_BYTE_VALUE) && (value <= MAX_BYTE_VALUE))
    {
      printByteReport(value);
    }
    else
    {
      Serial.println();
      Serial.println("ERROR: Value must be from 0 to 255.");
      Serial.println();
    }

    Serial.println("Enter decimal value:");
  }
}