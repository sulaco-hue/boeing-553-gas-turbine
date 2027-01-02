/*
  Bänkprov av bränsledatorn D308 med en enda Arduino Uno inne i testlådan.
  BARA FÖR BÄNK, aldrig med motorn inkopplad.

  Stift 9  -> N2, gasgeneratorns varvtal (E och F)
  Stift 10 -> N7, arbetsturbinens varvtal (S och T)
  Stift 3  -> gasreglage, 0-5 V (P), via 1 kohm och 100 uF mot GND

  Seriella monitorn, 9600 baud:
    g 20000   N2 i r/min. g 0 stänger av N2
    a 3000    N7 i r/min på utgående axel. a 0 stänger av N7
    p 2.5     gasreglagets spänning, 0-5 V
    l         1337 på testlådans båda displayer
    s         stopp: båda varvtalen av, gasreglaget till 0 V
    ?         visa läget

  I det gamla programmet gick både g och a ut på stift 9. Här har de var sitt stift.
*/
#include <EEPROM.h>

const float PULSER_N2 = 26.0;
const float PULSER_N7 = 43.0;         // per varv på utgående axel
const float MIN_HZ = 125.0, MAX_HZ = 20000.0;
const float MATNING = 5.0;            // Mät 5V-stiftet och ändra vid behov

float klocka = 1.0;                   // Trimmad med v i det gamla programmet
float n2 = 0, n7 = 0, gas = 0;
volatile unsigned int halvA, halvB;
volatile byte delA, restA, delB, restB;

ISR(TIMER1_COMPA_vect) {
  byte ny = restA + delA;
  OCR1A += halvA + (ny < restA ? 1 : 0);
  restA = ny;
}
ISR(TIMER1_COMPB_vect) {
  byte ny = restB + delB;
  OCR1B += halvB + (ny < restB ? 1 : 0);
  restB = ny;
}

// hz = 0 stänger av kanalen. Den andra kanalen påverkas inte.
void kanal(bool a, float hz) {
  float h = hz > 0 ? F_CPU * klocka / (2.0 * hz) : 0;
  unsigned int hel = (unsigned int)h;
  byte del = (byte)((h - hel) * 256.0);
  noInterrupts();
  if (a) {
    if (hz <= 0) { TIMSK1 &= ~_BV(OCIE1A); TCCR1A &= ~_BV(COM1A0); digitalWrite(9, LOW); }
    else {
      bool pa = TIMSK1 & _BV(OCIE1A);
      halvA = hel; delA = del;
      if (!pa) { restA = 0; OCR1A = TCNT1 + hel; TIFR1 = _BV(OCF1A); TCCR1A |= _BV(COM1A0); TIMSK1 |= _BV(OCIE1A); }
    }
  } else {
    if (hz <= 0) { TIMSK1 &= ~_BV(OCIE1B); TCCR1A &= ~_BV(COM1B0); digitalWrite(10, LOW); }
    else {
      bool pa = TIMSK1 & _BV(OCIE1B);
      halvB = hel; delB = del;
      if (!pa) { restB = 0; OCR1B = TCNT1 + hel; TIFR1 = _BV(OCF1B); TCCR1A |= _BV(COM1B0); TIMSK1 |= _BV(OCIE1B); }
    }
  }
  interrupts();
}

void visa() {
  Serial.print(F("N2 ")); Serial.print(n2, 0);
  Serial.print(F(" r/min   N7 ")); Serial.print(n7, 0);
  Serial.print(F(" r/min   gasreglage ")); Serial.print(gas, 2);
  Serial.println(F(" V"));
}

void sattGas(float v) {
  gas = v;
  int d = (int)(v / MATNING * 255.0 + 0.5);
  if (d <= 0) { TCCR2A &= ~_BV(COM2B1); digitalWrite(3, LOW); }   // riktig nolla
  else { OCR2B = d > 255 ? 255 : d; TCCR2A |= _BV(COM2B1); }
}

bool varv(bool a, float rpm, float puls) {
  float hz = rpm * puls / 60.0;
  if (rpm != 0 && !(hz >= MIN_HZ && hz <= MAX_HZ)) {
    Serial.print(F("Utanför området, ingen ändring. Tillåtet: 0 eller "));
    Serial.print(MIN_HZ * 60.0 / puls, 0); Serial.print('-'); Serial.println(MAX_HZ * 60.0 / puls, 0);
    return false;
  }
  kanal(a, hz);
  return true;
}

void stoppa() {
  kanal(true, 0); kanal(false, 0); n2 = n7 = 0; sattGas(0);
}

void utfor(char *rad) {
  char k = rad[0];
  for (char *c = rad; *c; c++) if (*c == ',') *c = '.';
  char *slut; float x = strtod(rad + 1, &slut);
  bool tal = slut != rad + 1 && *slut == 0;
  if (k == 's' && !rad[1]) { stoppa(); Serial.println(F("STOPP.")); }
  else if (k == 'l' && !rad[1]) {
    kanal(true, 1337.5 * 10.0 * 26.0 / 60.0); kanal(false, 1337.2 * 48.0 / 60.0);
    n2 = 13375; n7 = 1337.2 * 48.0 / 43.0;
  }
  else if (k == '?' && !rad[1]) {}
  else if (k == 'g' && tal) { if (varv(true, x, PULSER_N2)) n2 = x; }
  else if (k == 'a' && tal) { if (varv(false, x, PULSER_N7)) n7 = x; }
  else if (k == 'p' && tal && x >= 0 && x <= MATNING) sattGas(x);
  else { Serial.println(F("Förstår inte, ingen ändring. g, a, p (0-5), l, s eller ?")); return; }
  visa();
}

void setup() {
  pinMode(9, OUTPUT); pinMode(10, OUTPUT); pinMode(3, OUTPUT);
  TCCR1A = 0; TCCR1B = _BV(CS10); TIMSK1 = 0;                 // fritt löpande, 16 MHz
  TCCR2A = _BV(WGM21) | _BV(WGM20); TCCR2B = _BV(CS20);       // 62,5 kHz pulsbredd på stift 3
  EEPROM.get(0, klocka);
  if (!(klocka > 0.95 && klocka < 1.05)) klocka = 1.0;
  Serial.begin(9600);
  stoppa();
  Serial.println(F("Bänkprov klart. g, a, p, l, s eller ?"));
  visa();
}

void loop() {
  static char rad[24]; static byte n = 0; static bool forLang = false; static unsigned long sist = 0;
  while (Serial.available() || ((n || forLang) && millis() - sist > 200)) {
    char c = Serial.available() ? Serial.read() : '\n';   // fungerar även utan radslut
    sist = millis();
    if (c == '\n' || c == '\r') {
      if (forLang) Serial.println(F("För lång rad, ingen ändring."));
      else if (n) { rad[n] = 0; utfor(rad); }
      n = 0; forLang = false;
    } else if (n < sizeof(rad) - 1) { if (c != ' ' || n) rad[n++] = c; }
    else forLang = true;
  }
}
