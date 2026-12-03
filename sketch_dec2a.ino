#include <Wire.h>
#include <SoftwareSerial.h>

// ---------------- PINES ----------------
const uint8_t PIN_GPS_RX = 4;     // aquí llega el TX del GPS
const uint8_t PIN_GPS_TX = 3;     // va al RX del GPS (opcional)
const uint8_t PIN_FRENO  = 2;
const uint8_t PIN_LED    = 13;    // LED "L": encendido = freno pisado

// ---------------- AJUSTES ----------------
const uint32_t VEL_PC        = 9600;
const uint32_t VEL_GPS       = 9600;
const uint32_t INTERVALO_MS  = 500;    // una línea de datos cada 0,5 s
const uint16_t ANTIRREBOTE   = 30;     // ms
const uint8_t  MLX_ADDR      = 0x5A;
const uint8_t  AS5600_ADDR   = 0x36;
const float    SIN_DATO      = -999.0;

SoftwareSerial gpsSerial(PIN_GPS_RX, PIN_GPS_TX);

// ---------------- VARIABLES ----------------
// AS5600
bool     as5600Listo    = false;
uint16_t anguloCero     = 0;
uint16_t anguloAnterior = 0;
int32_t  vueltas        = 0;

// Freno
bool     freno           = false;
bool     lecturaAnterior = false;
uint32_t tCambio         = 0;
uint32_t frenadas        = 0;

// GPS
char     linea[90];
uint8_t  pos       = 0;
float    latitud   = 0.0;
float    longitud  = 0.0;
float    velocidad = 0.0;
uint8_t  satelites = 0;
uint32_t horaUTC   = 0;

uint32_t tAnterior = 0;

// ============================================================
//  I2C: libera el bus si algún sensor quedó trabado
//  (manda 9 pulsos de reloj por SCL, procedimiento estándar)
// ============================================================
void liberarBusI2C() {
  Wire.end();
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delay(2);
  for (uint8_t i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    pinMode(SCL, OUTPUT);
    digitalWrite(SCL, LOW);
    delayMicroseconds(5);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(5);
  }
  Wire.begin();
  Wire.setClock(100000);                // MLX90614 trabaja máx. a 100 kHz
  Wire.setWireTimeout(3000, true);      // 3 ms: nunca se queda colgado
}

void revisarBusI2C() {
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    liberarBusI2C();
  }
}

// ============================================================
//  MLX90614  (registro 0x07 = objeto, 0x06 = ambiente)
// ============================================================
float leerMLX(uint8_t registro) {
  Wire.beginTransmission(MLX_ADDR);
  Wire.write(registro);
  if (Wire.endTransmission(false) != 0) return SIN_DATO;
  if (Wire.requestFrom(MLX_ADDR, (uint8_t)3) < 3) return SIN_DATO;
  uint16_t bajo = Wire.read();
  uint16_t alto = Wire.read();
  Wire.read();                                   // byte PEC (verificación)
  uint16_t raw = (alto << 8) | bajo;
  if (raw & 0x8000) return SIN_DATO;             // bit de error del sensor
  return raw * 0.02 - 273.15;                    // Kelvin -> °C
}

// ============================================================
//  AS5600  (ángulo crudo de 12 bits: 0 - 4095)
// ============================================================
int16_t leerAS5600() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0C);                              // registro RAW ANGLE
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)2) < 2) return -1;
  uint16_t alto = Wire.read();
  uint16_t bajo = Wire.read();
  return (int16_t)(((alto << 8) | bajo) & 0x0FFF);
}

// Toma la posición actual como 0° (se llama al encender
// o cuando el sensor aparece después de un fallo)
void iniciarAS5600(int16_t raw) {
  anguloCero     = raw;
  anguloAnterior = raw;
  as5600Listo    = true;
}

// ============================================================
//  FRENO con antirrebote
// ============================================================
void leerFreno() {
  bool lectura = (digitalRead(PIN_FRENO) == LOW);   // pulsado = LOW
  if (lectura != lecturaAnterior) {
    tCambio = millis();
    lecturaAnterior = lectura;
  }
  if ((millis() - tCambio) > ANTIRREBOTE && lectura != freno) {
    freno = lectura;
    if (freno) frenadas++;
    digitalWrite(PIN_LED, freno ? HIGH : LOW);
  }
}

// ============================================================
//  GPS: lectura de frases NMEA ($GPRMC/$GNRMC y $GPGGA/$GNGGA)
// ============================================================
// Copia el campo número n (separado por comas) en "salida"
void campo(const char* s, uint8_t n, char* salida, uint8_t tam) {
  uint8_t c = 0, i = 0;
  while (*s && c < n) {
    if (*s == ',') c++;
    s++;
  }
  while (*s && *s != ',' && *s != '*' && i < tam - 1) salida[i++] = *s++;
  salida[i] = '\0';
}

// ddmm.mmmm -> grados decimales (negativo al Sur y al Oeste)
float aGrados(const char* txt, char hemisferio) {
  if (txt[0] == '\0') return 0.0;
  float v = atof(txt);
  int grados = (int)(v / 100);
  float res = grados + (v - grados * 100.0) / 60.0;
  if (hemisferio == 'S' || hemisferio == 'W') res = -res;
  return res;
}

bool checksumOK(const char* s) {
  uint8_t calc = 0;
  s++;                                           // salta el '$'
  while (*s && *s != '*') calc ^= (uint8_t)*s++;
  if (*s != '*') return false;
  return calc == (uint8_t)strtol(s + 1, NULL, 16);
}

void procesarNMEA() {
  if (pos < 7 || !checksumOK(linea)) return;
  char f[16];

  if (strncmp(linea + 3, "RMC", 3) == 0) {
    campo(linea, 1, f, sizeof(f));
    if (f[0]) horaUTC = atol(f);                 // hhmmss

    campo(linea, 2, f, sizeof(f));
    if (f[0] == 'A') {                           // A = posición válida
      char dato[16], hemi[3];
      campo(linea, 3, dato, sizeof(dato));
      campo(linea, 4, hemi, sizeof(hemi));
      latitud = aGrados(dato, hemi[0]);
      campo(linea, 5, dato, sizeof(dato));
      campo(linea, 6, hemi, sizeof(hemi));
      longitud = aGrados(dato, hemi[0]);
      campo(linea, 7, f, sizeof(f));
      velocidad = atof(f) * 1.852;               // nudos -> km/h
    } else {
      latitud = 0.0; longitud = 0.0; velocidad = 0.0;
    }
  }
  else if (strncmp(linea + 3, "GGA", 3) == 0) {
    campo(linea, 7, f, sizeof(f));
    satelites = (uint8_t)atoi(f);
  }
}

void leerGPS() {
  while (gpsSerial.available()) {
    char c = gpsSerial.read();
    if (c == '$') pos = 0;                       // empieza una frase
    if (c == '\n' || c == '\r') {
      linea[pos] = '\0';
      procesarNMEA();
      pos = 0;
    } else if (pos < sizeof(linea) - 1) {
      linea[pos++] = c;
    }
  }
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(VEL_PC);
  gpsSerial.begin(VEL_GPS);

  pinMode(PIN_FRENO, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  liberarBusI2C();                               // arranca el I2C limpio
  delay(300);                                    // tiempo para los sensores

  int16_t a = leerAS5600();
  if (a >= 0) iniciarAS5600(a);
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  leerGPS();
  leerFreno();

  // El AS5600 se lee todo el tiempo para no perder vueltas
  int16_t raw = leerAS5600();
  if (raw >= 0) {
    if (!as5600Listo) iniciarAS5600(raw);
    int16_t delta = raw - (int16_t)anguloAnterior;
    if (delta < -2048) vueltas++;
    else if (delta > 2048) vueltas--;
    anguloAnterior = raw;
  }
  revisarBusI2C();

  leerGPS();

  if (millis() - tAnterior >= INTERVALO_MS) {
    tAnterior = millis();

    // CH1 - CH2: temperatura
    float tObj = leerMLX(0x07);
    float tAmb = leerMLX(0x06);
    revisarBusI2C();
    Serial.print(tObj, 1); Serial.print(',');
    Serial.print(tAmb, 1); Serial.print(',');

    // CH3 - CH4: ángulo de giro y vueltas
    if (raw >= 0) {
      int16_t rel = raw - (int16_t)anguloCero;
      if (rel < 0) rel += 4096;
      Serial.print(rel * 360.0 / 4096.0, 1); Serial.print(',');
      Serial.print(vueltas);                 Serial.print(',');
    } else {
      Serial.print(SIN_DATO, 1); Serial.print(',');
      Serial.print(SIN_DATO, 1); Serial.print(',');
    }

    // CH5 - CH6: freno
    Serial.print(freno ? 1 : 0); Serial.print(',');
    Serial.print(frenadas);      Serial.print(',');

    // CH7 - CH11: GPS
    Serial.print(latitud, 6);   Serial.print(',');
    Serial.print(longitud, 6);  Serial.print(',');
    Serial.print(velocidad, 1); Serial.print(',');
    Serial.print(satelites);    Serial.print(',');
    Serial.println(horaUTC);
  }
}