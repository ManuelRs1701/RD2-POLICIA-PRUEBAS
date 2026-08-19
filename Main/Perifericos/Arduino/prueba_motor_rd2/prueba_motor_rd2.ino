#include <Wire.h>
#include <math.h>

// =====================================================
// MCP4725 — acelerador virtual
// =====================================================
const byte MCP4725_ADDR = 0x60;

const float VREF_DAC = 5.00;
const float VOLTAJE_REPOSO = 0.80;
const float VOLTAJE_MAXIMO = 3.60;

const float PORCENTAJE_ARRANQUE = 20.0;
const unsigned long TIEMPO_ARRANQUE_MS = 500;

// =====================================================
// Hall amarillo — RPM
// =====================================================
const byte HALL_AMARILLO = 2;
const float PULSOS_POR_VUELTA = 20.0;

// El motor tiene un máximo esperado de ~400 RPM.
// Permitimos hasta 600 RPM para no rechazar pulsos reales.
// 60 000 000 / (20 pulsos/vuelta × 600 RPM) = 5000 us.
const float RPM_MAXIMA_PLAUSIBLE = 600.0;

const unsigned long INTERVALO_MINIMO_PULSO_US =
  60000000UL / (PULSOS_POR_VUELTA * RPM_MAXIMA_PLAUSIBLE);

volatile unsigned long pulsosHall = 0;
volatile unsigned long ultimoPulso_us = 0;

unsigned long pulsosPrevios = 0;
unsigned long tiempoRPMAnterior = 0;

const unsigned long INTERVALO_RPM_MS = 2000;

// Promedio de 3 muestras de 2 s = filtrado de 6 s
const byte NUM_MUESTRAS_PROMEDIO = 3;
float historialRPM[NUM_MUESTRAS_PROMEDIO] = {0.0, 0.0, 0.0};
byte indiceRPM = 0;
byte muestrasRPM = 0;

// =====================================================
// Interrupción Hall amarillo
// =====================================================
void contarHallAmarillo() {
  unsigned long ahora = micros();

  if (ultimoPulso_us == 0 ||
      ahora - ultimoPulso_us >= INTERVALO_MINIMO_PULSO_US) {

    pulsosHall++;
    ultimoPulso_us = ahora;
  }
}

// =====================================================
// MCP4725
// =====================================================
void escribirVoltajeDAC(float voltaje) {
  voltaje = constrain(voltaje, 0.0, VREF_DAC);

  int valorDAC = (int)round((voltaje / VREF_DAC) * 4095.0);
  valorDAC = constrain(valorDAC, 0, 4095);

  Wire.beginTransmission(MCP4725_ADDR);
  Wire.write(0x40);                   // Escritura sin EEPROM
  Wire.write(valorDAC >> 4);
  Wire.write((valorDAC & 0x0F) << 4);
  Wire.endTransmission();
}

float porcentajeAVoltaje(float porcentaje) {
  porcentaje = constrain(porcentaje, 0.0, 100.0);

  return VOLTAJE_REPOSO +
         (VOLTAJE_MAXIMO - VOLTAJE_REPOSO) *
         (porcentaje / 100.0);
}

void aplicarAcelerador(float porcentaje) {
  porcentaje = constrain(porcentaje, 0.0, 100.0);

  if (porcentaje == 0.0) {
    escribirVoltajeDAC(VOLTAJE_REPOSO);
    Serial.println("Acelerador: 0.0% | DAC: 0.800 V");
    return;
  }

  // Impulso para superar la zona muerta
  escribirVoltajeDAC(porcentajeAVoltaje(PORCENTAJE_ARRANQUE));
  delay(TIEMPO_ARRANQUE_MS);

  float voltajeFinal = porcentajeAVoltaje(porcentaje);
  escribirVoltajeDAC(voltajeFinal);

  Serial.print("Acelerador: ");
  Serial.print(porcentaje, 1);
  Serial.print("% | DAC: ");
  Serial.print(voltajeFinal, 3);
  Serial.println(" V");
}

void detenerMotor() {
  escribirVoltajeDAC(0.0);
  Serial.println("STOP | DAC: 0.000 V");
}

// =====================================================
// RPM
// =====================================================
float calcularPromedioRPM(float rpmNueva) {
  historialRPM[indiceRPM] = rpmNueva;
  indiceRPM = (indiceRPM + 1) % NUM_MUESTRAS_PROMEDIO;

  if (muestrasRPM < NUM_MUESTRAS_PROMEDIO) {
    muestrasRPM++;
  }

  float suma = 0.0;

  for (byte i = 0; i < muestrasRPM; i++) {
    suma += historialRPM[i];
  }

  return suma / muestrasRPM;
}

void medirYMostrarRPM() {
  unsigned long tiempoActual = millis();

  if (tiempoActual - tiempoRPMAnterior >= INTERVALO_RPM_MS) {
    noInterrupts();
    unsigned long pulsosActuales = pulsosHall;
    interrupts();

    unsigned long deltaPulsos = pulsosActuales - pulsosPrevios;
    float tiempo_s = (tiempoActual - tiempoRPMAnterior) / 1000.0;

    float rpmBruta = (deltaPulsos / PULSOS_POR_VUELTA) *
                     (60.0 / tiempo_s);

    float rpmFiltrada = calcularPromedioRPM(rpmBruta);

    Serial.print("RPM bruta: ");
    Serial.print(rpmBruta, 2);

    Serial.print(" | RPM filtrada: ");
    Serial.println(rpmFiltrada, 2);

    pulsosPrevios = pulsosActuales;
    tiempoRPMAnterior = tiempoActual;
  }
}

// =====================================================
// Principal
// =====================================================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(HALL_AMARILLO, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(HALL_AMARILLO),
    contarHallAmarillo,
    RISING
  );

  // Arranque seguro
  escribirVoltajeDAC(0.0);
  delay(100);
  aplicarAcelerador(0.0);

  tiempoRPMAnterior = millis();

  Serial.println("Acelerador virtual + Hall amarillo listo.");
  Serial.println("Filtro Hall: 5000 us.");
  Serial.println("Envia 0 a 100, o STOP.");
}

void loop() {
  medirYMostrarRPM();

  if (Serial.available()) {
    String comando = Serial.readStringUntil('\n');
    comando.trim();
    comando.toUpperCase();

    if (comando == "STOP") {
      detenerMotor();
    } else {
      float porcentaje = comando.toFloat();

      if (porcentaje < 0.0 || porcentaje > 100.0) {
        Serial.println("Error: envia un valor entre 0 y 100.");
      } else {
        aplicarAcelerador(porcentaje);
      }
    }
  }
}