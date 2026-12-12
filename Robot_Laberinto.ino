#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Pantalla OLED I2C (GPIO21 = SDA, GPIO22 = SCL)
const int PIN_OLED_SDA = 21;
const int PIN_OLED_SCL = 22;
const int ANCHO_PANTALLA = 128;
const int ALTO_PANTALLA  = 64;
const uint8_t DIR_OLED   = 0x3C;

Adafruit_SSD1306 pantalla(ANCHO_PANTALLA, ALTO_PANTALLA, &Wire, -1);
bool oledLista = false;

// Bateria 2S mediante divisor resistivo en GPIO13
const int PIN_BATERIA_ADC = 13;
const bool MEDIR_BATERIA = true;
float FACTOR_DIVISOR_BATERIA = 2.30f;

// Boton de motores en GPIO12 (INPUT_PULLUP: boton a GND)
const int PIN_BOTON_MOTORES = 12;

// Pines de motores
const int M1_IN1 = 17;
const int M1_IN2 = 16;
const int M2_IN1 = 18;
const int M2_IN2 = 4;

// Sentido de avance de cada motor
const bool INVERTIR_M1 = false;
const bool INVERTIR_M2 = true;

// Pines de encoders
const int ENC1_A = 34;
const int ENC1_B = 35;
const int ENC2_A = 23;
const int ENC2_B = 9;

// 7 sensores IR / analogicos
int pines[] = {36, 33, 25, 26, 27, 32, 39};
const int TOTAL = 7;

// Grupos fisicos
const int SENSORES_DERECHA[]   = {36, 25};
const int NUM_DERECHA          = 2;

const int SENSORES_FRENTE[]    = {26};
const int NUM_FRENTE           = 1;

const int SENSORES_IZQUIERDA[] = {39, 27};
const int NUM_IZQUIERDA        = 2;

// Umbrales calibrados (IO33 y IO32 ajustados para leer menos; IO26 sin cambios)
const int UMBRAL_IO36 = 2400; // Derecha
const int UMBRAL_IO25 = 2900; // Derecha
const int UMBRAL_IO26 = 3100; // Frente (sin cambios)
const int UMBRAL_IO33 = 2550; // Frente (ajustado para leer menos)
const int UMBRAL_IO32 = 1050; // Frente (ajustado para leer menos)
const int UMBRAL_IO39 = 2500; // Izquierda
const int UMBRAL_IO27 = 250;  // Izquierda

// Tiempos de giro pivote y acomodo
const unsigned long DELAY_ANTES_GIRO_IZQ_MS = 180; // Pausa previa antes de girar a la izquierda
const unsigned long TIEMPO_GIRO_IZQ_MS        = 85;  // Paso corto para no pegar rueda a la pared
const unsigned long PAUSA_TRAS_GIRO_IZQ_MS    = 60;  // Pausa breve tras cada paso izquierdo
const unsigned long TIEMPO_PASO_GIRO_MS       = 130; // Derecha
const unsigned long TIEMPO_MEDIA_VUELTA_MS    = 900;

// Avance sin PWM (micro-pulsos controlados)
const unsigned long M1_ON_MS  = 44;
const unsigned long M1_OFF_MS = 4;
const unsigned long M2_ON_MS  = 16;
const unsigned long M2_OFF_MS = 125;
bool motoresActivos = false;
int ultimoEstadoBoton = HIGH;
unsigned long ultimoDebounce = 0;

volatile long pulsosEnc1 = 0;
volatile long pulsosEnc2 = 0;
int lastEnc1A = 0;
int lastEnc2A = 0;

void IRAM_ATTR isrEnc1() {
  int a = digitalRead(ENC1_A);
  int b = digitalRead(ENC1_B);
  if (a != lastEnc1A) {
    pulsosEnc1 += (a == b) ? 1 : -1;
    lastEnc1A = a;
  }
}

void IRAM_ATTR isrEnc2() {
  int a = digitalRead(ENC2_A);
  int b = digitalRead(ENC2_B);
  if (a != lastEnc2A) {
    pulsosEnc2 += (a == b) ? 1 : -1;
    lastEnc2A = a;
  }
}

int leerPromedioADC(int pin) {
  long suma = 0;
  for (int j = 0; j < 8; j++) {
    suma += analogRead(pin);
  }
  return (int)(suma / 8);
}

int umbralSensor(int pin) {
  switch (pin) {
    case 36: return UMBRAL_IO36;
    case 25: return UMBRAL_IO25;
    case 26: return UMBRAL_IO26;
    case 33: return UMBRAL_IO33;
    case 32: return UMBRAL_IO32;
    case 39: return UMBRAL_IO39;
    case 27: return UMBRAL_IO27;
    default: return 2500;
  }
}

bool sensorDetectaPared(int pin) {
  int val = leerPromedioADC(pin);
  return val >= umbralSensor(pin);
}

bool grupoDetectaPared(const int grupo[], int cantidad) {
  for (int i = 0; i < cantidad; i++) {
    if (sensorDetectaPared(grupo[i])) {
      return true;
    }
  }
  return false;
}

float leerVoltajeBateria() {
  if (!MEDIR_BATERIA) return 0.0f;
  int raw = leerPromedioADC(PIN_BATERIA_ADC);
  float vPin = (raw / 4095.0f) * 3.3f;
  return vPin * FACTOR_DIVISOR_BATERIA;
}

int calcularPorcentaje2S(float vBat) {
  float pct = ((vBat - 6.4f) / (8.4f - 6.4f)) * 100.0f;
  if (pct < 0.0f) pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  return (int)pct;
}

void actualizarOLED(bool pDer, bool pFre, bool pIzq) {
  if (!oledLista) return;

  pantalla.clearDisplay();
  pantalla.setTextSize(1);
  pantalla.setTextColor(SSD1306_WHITE);
  pantalla.setCursor(0, 0);

  pantalla.print("MOTORES: ");
  pantalla.println(motoresActivos ? "ACTIVOS" : "DETENIDOS");

  if (MEDIR_BATERIA) {
    float vBat = leerVoltajeBateria();
    int pct = calcularPorcentaje2S(vBat);
    pantalla.print("BAT 2S: ");
    pantalla.print(vBat, 2);
    pantalla.print("V (");
    pantalla.print(pct);
    pantalla.println("%)");
  } else {
    pantalla.println("BAT 2S: OFF");
  }

  pantalla.print("E1:");
  pantalla.print(pulsosEnc1);
  pantalla.print("  E2:");
  pantalla.println(pulsosEnc2);

  pantalla.print("D:");
  pantalla.print(pDer ? "1" : "0");
  pantalla.print(" F:");
  pantalla.print(pFre ? "1" : "0");
  pantalla.print(" I:");
  pantalla.print(pIzq ? "1" : "0");
  pantalla.print(" 26:");
  pantalla.println(leerPromedioADC(26));

  pantalla.display();
}

// dir: > 0 adelante, < 0 atras, 0 apagado/freno
void setMotor1(int dir) {
  if (!motoresActivos || dir == 0) {
    digitalWrite(M1_IN1, LOW);
    digitalWrite(M1_IN2, LOW);
    return;
  }
  if (INVERTIR_M1) dir = -dir;
  if (dir > 0) {
    digitalWrite(M1_IN1, HIGH);
    digitalWrite(M1_IN2, LOW);
  } else {
    digitalWrite(M1_IN1, LOW);
    digitalWrite(M1_IN2, HIGH);
  }
}

void setMotor2(int dir) {
  if (!motoresActivos || dir == 0) {
    digitalWrite(M2_IN1, LOW);
    digitalWrite(M2_IN2, LOW);
    return;
  }
  if (INVERTIR_M2) dir = -dir;
  if (dir > 0) {
    digitalWrite(M2_IN1, HIGH);
    digitalWrite(M2_IN2, LOW);
  } else {
    digitalWrite(M2_IN1, LOW);
    digitalWrite(M2_IN2, HIGH);
  }
}

int ultimoMovimiento = 0;

void pausarAntesDeCambiar(int nuevoMovimiento) {
  if (ultimoMovimiento != 0 && ultimoMovimiento != nuevoMovimiento) {
    detenerMotores();
    delay(110);
  }
  ultimoMovimiento = nuevoMovimiento;
}

void detenerMotores() {
  setMotor1(0);
  setMotor2(0);
  ultimoMovimiento = 0;
}

void avanzar() {
  pausarAntesDeCambiar(1);

  unsigned long extraOn  = (M1_ON_MS > M2_ON_MS) ? (M1_ON_MS - M2_ON_MS) : 0;
  unsigned long extraOff = (M2_OFF_MS > M1_OFF_MS) ? (M2_OFF_MS - M1_OFF_MS) : 0;

  // Pulso 1
  setMotor1(1);
  setMotor2(1);
  delay(M2_ON_MS);
  setMotor2(0);
  if (extraOn > 0) delay(extraOn);
  setMotor1(0);
  delay(M1_OFF_MS);

  // Pulso 2
  setMotor1(1);
  setMotor2(1);
  delay(M2_ON_MS);
  setMotor2(0);
  if (extraOn > 0) delay(extraOn);
  setMotor1(0);
  if (extraOff > 0) delay(extraOff);
}

void girarDerecha() {
  pausarAntesDeCambiar(2);
  setMotor1(0);
  setMotor2(1);
  delay(TIEMPO_PASO_GIRO_MS);
  setMotor2(0);
  delay(35);
}

void girarIzquierda() {
  if (ultimoMovimiento != 3) {
    detenerMotores();
    delay(DELAY_ANTES_GIRO_IZQ_MS);
    ultimoMovimiento = 3;
  }
  setMotor1(1);
  setMotor2(0);
  delay(TIEMPO_GIRO_IZQ_MS);
  setMotor1(0);
  delay(PAUSA_TRAS_GIRO_IZQ_MS);
}

void girarMediaVuelta() {
  pausarAntesDeCambiar(4);
  setMotor1(1);
  setMotor2(0);
  delay(TIEMPO_MEDIA_VUELTA_MS);
  detenerMotores();
}

void actualizarBotonMotores() {
  int lectura = digitalRead(PIN_BOTON_MOTORES);
  if (lectura != ultimoEstadoBoton && (millis() - ultimoDebounce) > 50) {
    ultimoDebounce = millis();
    ultimoEstadoBoton = lectura;
    if (lectura == LOW) {
      motoresActivos = !motoresActivos;
      if (!motoresActivos) {
        detenerMotores();
      }
      Serial.print("Estado motores: ");
      Serial.println(motoresActivos ? "ACTIVOS" : "DETENIDOS");
    }
  }
}

int ultimoCasoDF = 0;
void algoritmoManoDerecha(bool pDer, bool pFre, bool pIzq) {
  if (!motoresActivos) {
    detenerMotores();
    ultimoCasoDF = 0;
    return;
  }

  if (pDer && !pFre) {
    ultimoCasoDF = 0;
    avanzar();
  } else if (!pFre) {
    ultimoCasoDF = 0;
    avanzar();
  } else if (!pIzq) {
    girarIzquierda();
    ultimoCasoDF = 1;
  } else if (!pDer) {
    ultimoCasoDF = 0;
    girarDerecha();
  } else {
    if (ultimoCasoDF != 2) {
      girarMediaVuelta();
      ultimoCasoDF = 2;
    }
  }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  pinMode(PIN_BOTON_MOTORES, INPUT_PULLUP);

  pinMode(M1_IN1, OUTPUT);
  pinMode(M1_IN2, OUTPUT);
  pinMode(M2_IN1, OUTPUT);
  pinMode(M2_IN2, OUTPUT);
  detenerMotores();

  pinMode(ENC1_A, INPUT);
  pinMode(ENC1_B, INPUT);
  pinMode(ENC2_A, INPUT);
  pinMode(ENC2_B, INPUT);
  lastEnc1A = digitalRead(ENC1_A);
  lastEnc2A = digitalRead(ENC2_A);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), isrEnc1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isrEnc2, CHANGE);

  for (int i = 0; i < TOTAL; i++) {
    analogSetPinAttenuation(pines[i], ADC_11db);
  }

  if (MEDIR_BATERIA) {
    analogSetPinAttenuation(PIN_BATERIA_ADC, ADC_11db);
  }

  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  oledLista = pantalla.begin(SSD1306_SWITCHCAPVCC, DIR_OLED);
  if (oledLista) {
    pantalla.clearDisplay();
    pantalla.setTextSize(1);
    pantalla.setTextColor(SSD1306_WHITE);
    pantalla.setCursor(0, 0);
    pantalla.println("OLED lista (21/22)");
    pantalla.display();
  } else {
    Serial.println("No se detecto OLED en 0x3C (GPIO21/22).");
  }

  Serial.println("Listo. Pulsa el boton en GPIO12 para activar/detener motores.");
}

void loop() {
  actualizarBotonMotores();

  static unsigned long ultimoCiclo = 0;
  if (millis() - ultimoCiclo >= 100) {
    ultimoCiclo = millis();

    bool paredDerecha   = grupoDetectaPared(SENSORES_DERECHA, NUM_DERECHA);
    bool paredFrente    = grupoDetectaPared(SENSORES_FRENTE, NUM_FRENTE);
    bool paredIzquierda = grupoDetectaPared(SENSORES_IZQUIERDA, NUM_IZQUIERDA);

    algoritmoManoDerecha(paredDerecha, paredFrente, paredIzquierda);
    actualizarOLED(paredDerecha, paredFrente, paredIzquierda);

    Serial.print("MOT:");
    Serial.print(motoresActivos ? "ON " : "OFF");
    Serial.print(" D:");
    Serial.print(paredDerecha ? 1 : 0);
    Serial.print(" F:");
    Serial.print(paredFrente ? 1 : 0);
    Serial.print(" I:");
    Serial.print(paredIzquierda ? 1 : 0);
    Serial.print(" | E1:");
    Serial.print(pulsosEnc1);
    Serial.print(" E2:");
    Serial.print(pulsosEnc2);
    if (MEDIR_BATERIA) {
      Serial.print(" | BAT:");
      Serial.print(leerVoltajeBateria(), 2);
      Serial.print("V");
    }
    Serial.print(" | ");

    for (int i = 0; i < TOTAL; i++) {
      Serial.print("IO");
      Serial.print(pines[i]);
      Serial.print(":");
      Serial.print(leerPromedioADC(pines[i]));
      Serial.print(" ");
    }
    Serial.println();
  }
}
