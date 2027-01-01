/*
  Varvtalspulser för bänkprov, CAT 553
  Arduino Uno (eller Nano med ATmega328P)

  Ger en fyrkantsvåg på stift 9 som ersätter en varvtalsgivare.
  Kommandot l ger dessutom en andra signal på stift 10.
  Använd annars bara en givaringång i taget.

  Koppling:
    Stift 9 -> C1 1 uF -> R1 1 kohm -> punkt P
    Punkt P -> R2 100 ohm -> GND
    N2 (gasgenerator): P till E, GND till F
    N7 (arbetsturbin): P till S, GND till T
  Bara för kommandot l, mot testlådan ensam:
    Stift 9 enligt ovan till E och F (N2)
    Stift 10 -> egen C 1 uF -> eget 1 kohm -> S, 100-470 ohm mellan S och T, GND till T
    Mät först, strömlöst, att F och T hör ihop inne i lådan.
  Koppla aldrig stift 9 eller 10 direkt till bränsledatorn eller testlådan.

  Öppna seriella monitorn, 9600 baud, och skriv:
    f 1000    frekvens i Hz
    g 18000   gasgeneratorns varvtal, r/min
    a 1400    arbetsturbinens utgående axel, r/min
    l         visa 1337 på N2 och N7 samtidigt
    v 1341    tala om vad N2-displayen visar i läge l, så rättas signalen och sparas
    s         stopp
*/

#include <EEPROM.h>

const byte UTGANG = 9;                // Styrs av Timer1, får inte bytas
const byte UTGANG2 = 10;              // Styrs av Timer1, får inte bytas

// Pulser per varv. N2 stöds av testlådans kristall, 4,3333 MHz.
// N7 gäller utgående axel, enligt reparationsmanualen.
const float PULSER_N2 = 26.0;
const float PULSER_N7 = 43.0;

// Testlådans N7-räknare har 8,000 MHz och bör räkna med 48 pulser per varv.
// Den visar då ca 10 % lägre än utgående axel. Inte provat ännu.
const float LADA_N7 = 48.0;

// Lådans N2-display saknar entalssiffran: 2308 r/min visas som 230 (provat 2027-01-01).
const float LADA_N2_DELNING = 10.0;

// Mitt emellan 1337 och 1338, så att N2-displayen ligger stadigt på 1337.
const float VISA_N2 = 1337.5;
// Lite över 1337, så att N7-räknaren inte växlar ned till 1336.
const float VISA_N7 = 1337.2;

// Unos klocka kan gå upp till ca 0,5 % fel. Rättas med kommandot v.
float klocka = 1.0;
bool visar = false;
volatile unsigned int halvA, halvB;
volatile byte delA, restA;            // Bråkdel i 1/256 klocksteg, ger jämnare N2

ISR(TIMER1_COMPA_vect) {
  byte ny = restA + delA;
  OCR1A += halvA + (ny < restA ? 1 : 0);
  restA = ny;
}
ISR(TIMER1_COMPB_vect) { OCR1B += halvB; }

const float MIN_HZ = 20.0;
const float MAX_HZ = 20000.0;

void nollstall() {
  TIMSK1 = 0;
  TCCR1A = 0;                         // Koppla loss stiften från timern
  TCCR1B = 0;
  digitalWrite(UTGANG, LOW);
  digitalWrite(UTGANG2, LOW);
  visar = false;
}

// Båda signalerna görs av samma timer, med var sin jämförare.
void visa1337() {
  nollstall();
  float a = F_CPU * klocka * 30.0 / (VISA_N2 * LADA_N2_DELNING * PULSER_N2);
  halvA = (unsigned int)a;
  delA = (byte)((a - halvA) * 256.0);
  restA = 0;
  halvB = (unsigned int)(F_CPU * klocka * 30.0 / (VISA_N7 * LADA_N7) + 0.5);
  noInterrupts();
  TCNT1 = 0;
  OCR1A = halvA;
  OCR1B = halvB;
  TIFR1 = _BV(OCF1A) | _BV(OCF1B);
  TIMSK1 = _BV(OCIE1A) | _BV(OCIE1B);
  TCCR1A = _BV(COM1A0) | _BV(COM1B0);
  TCCR1B = _BV(CS10);
  interrupts();
  visar = true;
  Serial.println(F("1337 på N2 (stift 9) och N7 (stift 10)."));
}

void ratta(float avlast) {
  if (!visar || avlast < 1270 || avlast > 1404) {
    Serial.println(F("Kör l först, och skriv sedan v och siffran på N2 (1270-1404)."));
    return;
  }
  klocka *= (avlast + 0.5) / VISA_N2;
  EEPROM.put(0, klocka);
  Serial.println(F("Rättat och sparat."));
  visa1337();
}

void stoppa() {
  nollstall();
  Serial.println(F("Stopp, ingen signal."));
}

void sattFrekvens(float hz) {
  if (!(hz >= MIN_HZ && hz <= MAX_HZ)) {
    Serial.print(F("Utanför området 20-20000 Hz, ingen ändring: "));
    Serial.println(hz, 1);
    return;
  }

  // Delare 1 räcker ned till 122 Hz, därunder används 8.
  unsigned int delare = (hz < 130.0) ? 8 : 1;
  unsigned long steg = (unsigned long)(F_CPU * klocka / (2.0 * delare * hz) + 0.5);

  nollstall();
  noInterrupts();
  TCNT1 = 0;
  OCR1A = (unsigned int)(steg - 1);
  TCCR1A = _BV(COM1A0);               // Växla stift 9 vid varje träff
  TCCR1B = _BV(WGM12) | (delare == 8 ? _BV(CS11) : _BV(CS10));
  interrupts();

  float verklig = F_CPU * klocka / (2.0 * delare * steg);
  Serial.print(verklig, 1);
  Serial.print(F(" Hz  =  N2 "));
  Serial.print(verklig * 60.0 / PULSER_N2, 0);
  Serial.print(F(" r/min (lådan visar ca "));
  Serial.print((long)(verklig * 60.0 / PULSER_N2 / LADA_N2_DELNING));
  Serial.print(F(")  eller  N7 axel "));
  Serial.print(verklig * 60.0 / PULSER_N7, 0);
  Serial.print(F(" r/min (lådan visar ca "));
  Serial.print(verklig * 60.0 / LADA_N7, 0);
  Serial.println(F(")"));
}

void setup() {
  pinMode(UTGANG, OUTPUT);
  pinMode(UTGANG2, OUTPUT);
  EEPROM.get(0, klocka);
  if (!(klocka > 0.95 && klocka < 1.05)) klocka = 1.0;
  Serial.begin(9600);
  Serial.setTimeout(200);
  Serial.println(F("Klar. Skriv f <Hz>, g <r/min>, a <r/min>, l, v <visat> eller s."));
  stoppa();
}

void loop() {
  if (!Serial.available()) return;
  char kommando = Serial.read();

  switch (kommando) {
    case 'f': case 'F':
      sattFrekvens(Serial.parseFloat());
      break;
    case 'g': case 'G':
      sattFrekvens(Serial.parseFloat() * PULSER_N2 / 60.0);
      break;
    case 'a': case 'A':
      sattFrekvens(Serial.parseFloat() * PULSER_N7 / 60.0);
      break;
    case 'l': case 'L':
      visa1337();
      break;
    case 'v': case 'V':
      ratta(Serial.parseFloat());
      break;
    case 's': case 'S':
      stoppa();
      break;
    default:
      break;                          // Hoppa över radslut och mellanslag
  }
}
