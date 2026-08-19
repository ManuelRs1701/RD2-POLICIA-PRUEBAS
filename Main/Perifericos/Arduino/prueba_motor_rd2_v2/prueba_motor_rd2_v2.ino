#include <Wire.h>
#include <math.h>

// =====================================================
// MCP4725 — acelerador virtual
// =====================================================
const byte MCP4725_ADDR = 0x60;

const float VREF_DAC = 5.00;
const float VOLTAJE_REPOSO = 0.80;
const float VOLTAJE_MAXIMO = 3.60;

// =====================================================
// Hall amarillo — RPM
// =====================================================
const byte HALL_AMARILLO = 2;
const float PULSOS_POR_VUELTA = 20.0;

// Se rechazan pulsos separados por menos de 5000 us.
// A 400 RPM, los pulsos reales llegan cada ~7500 us.
const unsigned long INTERVALO_MINIMO_PULSO_US = 5000;

volatile unsigned long pulsosHall = 0;
volatile unsigned long ultimoPulso_us = 0;

unsigned long pulsosPrevios = 0;
unsigned long tiempoRPMAnterior = 0;
unsigned long tiempoInicio = 0;

const unsigned long INTERVALO_RPM_MS = 2000;

// Promedio móvil de 3 muestras = 6 s de filtrado
const byte NUM_MUESTRAS_PROMEDIO = 3;
float historialRPM[NUM_MUESTRAS_PROMEDIO] = {0.0, 0.0, 0.0};

byte indiceRPM = 0;
byte muestrasRPM = 0;

// =====================================================
// Secuencia automática
// =====================================================
const unsigned long ESPERA_INICIAL_MS = 5000;
const byte MEDICIONES_POR_NIVEL = 10;

const float NIVEL_INICIAL = 20.0;
const float INCREMENTO_NIVEL = 5.0;
const float NIVEL_MAXIMO = 100.0;

// Se considera detenido cuando el promedio es menor o igual a 1 RPM
const float RPM_CERO_UMBRAL = 1.0;

enum EstadoSecuencia {
  ESPERANDO_OK,
  ESPERANDO_5_SEGUNDOS,
  MIDIENDO_NIVEL,
  ESPERANDO_RPM_CERO
};

EstadoSecuencia estado = ESPERANDO_OK;

float nivelAcelerador = 0.0;
byte medicionesNivel = 0;
unsigned long inicioEspera = 0;

// =====================================================
// Hall amarillo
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
  Wire.write(0x40);                   // Sin guardar en EEPROM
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

void aplicarNivelDirecto(float porcentaje) {
  float voltaje = porcentajeAVoltaje(porcentaje);
  escribirVoltajeDAC(voltaje);
}

// =====================================================
// RPM
// =====================================================
void reiniciarFiltroRPM() {
  for (byte i = 0; i < NUM_MUESTRAS_PROMEDIO; i++) {
    historialRPM[i] = 0.0;
  }

  indiceRPM = 0;
  muestrasRPM = 0;
}

void prepararNuevaMedicionRPM() {
  noInterrupts();
  pulsosPrevios = pulsosHall;
  interrupts();

  tiempoRPMAnterior = millis();
  reiniciarFiltroRPM();
}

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

// Devuelve true únicamente cuando existe una nueva muestra.
bool obtenerRPM(float &rpmBruta, float &rpmFiltrada) {
  unsigned long tiempoActual = millis();

  if (tiempoActual - tiempoRPMAnterior < INTERVALO_RPM_MS) {
    return false;
  }

  noInterrupts();
  unsigned long pulsosActuales = pulsosHall;
  interrupts();

  unsigned long deltaPulsos = pulsosActuales - pulsosPrevios;

  float tiempoMuestreo_s =
    (tiempoActual - tiempoRPMAnterior) / 1000.0;

  rpmBruta = (deltaPulsos / PULSOS_POR_VUELTA) *
             (60.0 / tiempoMuestreo_s);

  rpmFiltrada = calcularPromedioRPM(rpmBruta);

  pulsosPrevios = pulsosActuales;
  tiempoRPMAnterior = tiempoActual;

  return true;
}

// =====================================================
// Registro CSV
// =====================================================
void imprimirCSV(float rpmBruta, float rpmFiltrada) {
  float tiempo_s = (millis() - tiempoInicio) / 1000.0;

  Serial.print(tiempo_s, 2);
  Serial.print(",");

  Serial.print(nivelAcelerador, 1);
  Serial.print(",");

  Serial.print(rpmBruta, 2);
  Serial.print(",");

  Serial.println(rpmFiltrada, 2);
}

// =====================================================
// Secuencia automática
// =====================================================
void iniciarSecuencia() {
  escribirVoltajeDAC(VOLTAJE_REPOSO);

  nivelAcelerador = 0.0;
  medicionesNivel = 0;
  estado = ESPERANDO_5_SEGUNDOS;

  tiempoInicio = millis();
  inicioEspera = millis();

  prepararNuevaMedicionRPM();

  Serial.println("# Secuencia iniciada. Esperando 5 segundos.");
  Serial.println("tiempo_s,acelerador_pct,rpm_bruta,rpm_filtrada");
}

void iniciarNivel(float nuevoNivel) {
  nivelAcelerador = nuevoNivel;
  medicionesNivel = 0;

  aplicarNivelDirecto(nivelAcelerador);
  prepararNuevaMedicionRPM();

  Serial.print("# Nivel aplicado: ");
  Serial.print(nivelAcelerador, 1);
  Serial.println("%");
}

void finalizarSecuencia() {
  escribirVoltajeDAC(0.0);

  nivelAcelerador = 0.0;
  estado = ESPERANDO_OK;

  Serial.println("# Secuencia terminada. Envia OK para repetir.");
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

  // Estado seguro al encender
  escribirVoltajeDAC(0.0);
  delay(100);
  escribirVoltajeDAC(VOLTAJE_REPOSO);

  prepararNuevaMedicionRPM();

  Serial.println("Sistema listo.");
  Serial.println("Envia OK para iniciar la secuencia.");
}

void loop() {
  // ---------------------------------------------------
  // Comandos seriales
  // ---------------------------------------------------
  if (Serial.available()) {
    String comando = Serial.readStringUntil('\n');
    comando.trim();
    comando.toUpperCase();

    if (comando == "OK") {
      iniciarSecuencia();
    }

    if (comando == "STOP") {
      escribirVoltajeDAC(0.0);
      nivelAcelerador = 0.0;
      estado = ESPERANDO_OK;

      Serial.println("# STOP: DAC en 0 V.");
      Serial.println("# Envia OK para reiniciar.");
    }
  }

  // ---------------------------------------------------
  // Espera inicial: 5 segundos después de OK
  // ---------------------------------------------------
  if (estado == ESPERANDO_5_SEGUNDOS) {
    if (millis() - inicioEspera >= ESPERA_INICIAL_MS) {
      iniciarNivel(NIVEL_INICIAL);
      estado = MIDIENDO_NIVEL;
    }
  }

  // ---------------------------------------------------
  // Mediciones en cada nivel
  // ---------------------------------------------------
  if (estado == MIDIENDO_NIVEL) {
    float rpmBruta;
    float rpmFiltrada;

    if (obtenerRPM(rpmBruta, rpmFiltrada)) {
      imprimirCSV(rpmBruta, rpmFiltrada);

      medicionesNivel++;

      // Tras 5 lecturas, sube al siguiente nivel
      if (medicionesNivel >= MEDICIONES_POR_NIVEL) {
        if (nivelAcelerador < NIVEL_MAXIMO) {
          iniciarNivel(nivelAcelerador + INCREMENTO_NIVEL);
        } else {
          // Terminó las cinco mediciones de 100%
          escribirVoltajeDAC(0.0);
          nivelAcelerador = 0.0;

          prepararNuevaMedicionRPM();
          estado = ESPERANDO_RPM_CERO;

          Serial.println("# Fin de 100%. DAC en 0 V. Esperando RPM = 0.");
        }
      }
    }
  }

  // ---------------------------------------------------
  // Esperar que el motor se detenga
  // ---------------------------------------------------
  if (estado == ESPERANDO_RPM_CERO) {
    float rpmBruta;
    float rpmFiltrada;

    if (obtenerRPM(rpmBruta, rpmFiltrada)) {
      imprimirCSV(rpmBruta, rpmFiltrada);

      if (rpmFiltrada <= RPM_CERO_UMBRAL) {
        finalizarSecuencia();
      }
    }
  }
}