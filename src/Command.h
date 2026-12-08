#include "EnableInterrupt.h"

char key_value = '\0';
char key_flag = '\0';
char key_mode = 0;
char prev_key_mode = 0;
unsigned long key_mode_time = 0;

void keyValue()
{
  if (millis() - key_mode_time > 500)
  {
    key_mode_time = millis();

    key_mode++;

    if (key_mode >= 5)
    {
      key_mode = 0;
    }
  }
}

bool getKeyValue()
{
  if (prev_key_mode != key_mode)
  {
    prev_key_mode = key_mode;
    switch (key_mode)
    {
    case 0:
      key_value = 's';
      function_mode = IDLE;
      break;
    case 1:
      key_value = '1';
      break;
    case 2:
      key_value = '2';
      break;
    case 3:
      key_value = '0';
      break;
    case 4:
      key_value = '3';
      break;
    default:
      break;
    }
    return true;
  }
  return false;
}

void keyInit()
{
  pinMode(KEY_MODE, INPUT_PULLUP);
  enableInterrupt(KEY_MODE, keyValue, FALLING);
}

// The app's command set. Every byte the official app can send is one of
// these. Anything else arriving on the serial link - free text typed into
// the DIY page's console, a stray CR/LF, a mis-set button Message - is not
// a command and must not be handed to keyEventHandle(). The stock parser
// used to assign any byte to key_value, so typing "hello" drove the car
// (the 'l' is turn left). Dropping the byte is a fix, not an enhancement:
// no known command changes behaviour.
bool isCommandKey(char c)
{
  return c == 'f' || c == 'b' || c == 'l' || c == 'i' || c == 's' ||
         c == '0' || c == '1' || c == '2' || c == '3' || c == '4' ||
         c == '5' || c == '6' || c == '7' || c == '8' || c == '9' ||
         c == '*' || c == '#';
}

bool getBluetoothData()
{
  if (Serial.available())
  {
    char c = Serial.read();
    if (isCommandKey(c))
    {
      key_value = c;
      if (c == 'f' || c == 'b' || c == 'l' || c == 'i')
      {
        function_mode = BLUETOOTH;
      }
      if (c == 's')
      {
        function_mode = IDLE;
      }
      return true;
    }
  }
  return false;
}
