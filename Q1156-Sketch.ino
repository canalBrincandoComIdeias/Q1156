/*
 * Sensor de Gas MQ-2 (saida analogica AO) + ESP32 + MQTT Discovery para Home Assistant
 * Serie Tutorial Maker II - Brincando com Ideias
 *
 * Sensor : Modulo MQ-2 (LPG/fumaca/combustiveis), saida AO no GPIO34
 * Broker : Mosquitto no Home Assistant (homeassistant.local)
 *
 * Ligacao:
 *   VCC do modulo -> 5V do ESP32 (o elemento aquecedor do MQ-2 precisa de 5V)
 *   GND do modulo -> GND do ESP32
 *   AO  do modulo -> divisor resistivo -> GPIO34
 *
 *   MQ2_AO ---[ R1 100k ]---+---[ R2 200k ]--- GND
 *                           |
 *                        GPIO34 (ADC1, input-only)
 *
 *   O AO do MQ-2 pode chegar perto dos 5V (mesma tensao da alimentacao).
 *   O ADC do ESP32 so aceita ate ~3.3V com seguranca -> NAO ligue o AO
 *   direto no GPIO sem o divisor, sob risco de danificar a entrada.
 *
 * Importante!
 *   ---- BURN-IN ----
 *   Quando ligar um MQ-2 novo, é importante executar um processo chamada de Burn-In. Isso é 
 *   deixar o sensor ligado em 5V por 24 a 48 horas antes de efetuar a calibração e uso. O sensor
 *   possui materiais quimicos inerentes de sua fabricação que precisam ser dissipados com o calor
 *   do próprio sensor no tempo indicado. Essa dissipação afeta a confiabilidade da leitura.
 *   ---- WARM-UP ----
 *   Após o Burn-In, senpre que for ligar o sensor é necessário passá-lo por outro processo chamado 
 *   de Warm-Up. Consiste em deixar o sensor aquecer por 30 a 60 minutos. Para que suas leituras sejam
 *   confiáveis, é necessário que o sensor esteja aquecido o suficiente. 
 *
 * Calibracao (R0):
 *   Antes da gravacao, rode uma vez com CALIBRAR = true, em ar limpo e
 *   com o sensor ja aquecido (alguns minutos ligado). Copie o valor de
 *   R0 impresso no Serial Monitor para a constante R0 abaixo, e volte
 *   CALIBRAR para false. Nao precisa repetir a cada gravacao.
 *
 * Bibliotecas necessarias:
 *   - PubSubClient  (Nick O'Leary)
 *   (sem ArduinoJson - payload simples "ON"/"OFF" e valor numerico em texto)
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include "senhas.h"  //comentar essa linha: para definir as senhas do próprio sketch (descarta a necessidade do arquivo senhas.h)

// ---------------------------------------------
//  CONFIGURACOES
// ---------------------------------------------
//const char* WIFI_SSID     = "SEU_WIFI";
//const char* WIFI_PASSWORD = "SUA_SENHA_WIFI";

const char* MQTT_BROKER = "homeassistant.local";
const int MQTT_PORT = 1883;
//const char* MQTT_USER     = "SEU_USUARIO_MQTT";
//const char* MQTT_PASSWORD = "SUA_SENHA_MQTT";

const char* CLIENT_ID = "esp32-sensor-gas";
const char* TOPIC_PPM = "bki/sensor_gas/ppm";
const char* TOPIC_ALERTA = "bki/sensor_gas/alerta";
const char* DISCOVERY_GAS_PPM = "homeassistant/sensor/sensor_gas_ppm/config";
const char* DISCOVERY_GAS_ALERTA = "homeassistant/binary_sensor/sensor_gas_alerta/config";

const int PINO_MQ2 = 34;                  // ADC1_CH6, input-only
const unsigned long INTERVALO_LEITURA_MS = 15000;  // grandeza continua, nao usa debounce
const long RECONECT_MS = 5000;

// Divisor resistivo (escala o AO de 0-5V para 0-3.3V)
const float R1_DIVISOR = 3300.0;
const float R2_DIVISOR = 5600.0;
const float RATIO_DIVISOR = R2_DIVISOR / (R1_DIVISOR + R2_DIVISOR);  // ~0.667

// Parametros eletricos do sensor
const float VCC_SENSOR = 5.0;
const float RL = 1000.0;  //(102)        // resistor de carga do modulo - confira o seu
const float ADC_VREF = 3.3;
const int   ADC_RESOLUCAO = 4095; // 12 bits

// Calibracao (Rs/Ro em ar limpo - valor tipico do datasheet MQ-2)
const float RATIO_AR_LIMPO = 9.83;
const bool CALIBRAR = false;
const int AMOSTRAS_CALIBRACAO = 50;
float R0 = 7316.0;  // <-- SUBSTITUA pelo valor real medido na sua calibracao

// Curva log-log aproximada do datasheet para LPG (referencia didatica -
// confira a curva especifica do datasheet do seu fabricante)
const float CURVA_LPG_M = -0.47;
const float CURVA_LPG_B = 1.342;

const float PPM_ALERTA = 40.0;  // ajuste apos testes praticos com a bancada

// ---------------------------------------------
//  OBJETOS GLOBAIS
// ---------------------------------------------
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

unsigned long lastReconect = 0;
unsigned long ultimaLeitura = 0;
bool ultimoAlertaPublicado = false;
bool forcarPublicacao = true;  // garante o 1o envio no boot e apos cada reconexao MQTT

// ---------------------------------------------
//  WIFI
// ---------------------------------------------
void verificarWifi() {
  if (WiFi.status() == WL_CONNECTED) return;

  unsigned long agora = millis();
  if (agora - lastReconect < RECONECT_MS) return;
  lastReconect = agora;

  Serial.println("WiFi desconectado! Reconectando...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    delay(200);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi reconectado! IP: " + WiFi.localIP().toString());
  } else {
    Serial.println("\nFalhou. Tentara novamente.");
  }
}

// ---------------------------------------------
//  MQTT
// ---------------------------------------------
void verificarMQTT() {
  if (!mqtt.connected()) {
    unsigned long agora = millis();
    if (agora - lastReconect < RECONECT_MS) return;
    lastReconect = agora;

    Serial.print("Reconectando ao MQTT...");
    if (mqtt.connect(CLIENT_ID, MQTT_USER, MQTT_PASSWORD)) {
      Serial.println(" ok!");
      publicarDiscovery();
      forcarPublicacao = true;  // reenvia o estado atual apos reconectar
    } else {
      Serial.print(" falhou. rc=");
      Serial.println(mqtt.state());
    }
  }
}

// ---------------------------------------------
//  MQTT DISCOVERY
// ---------------------------------------------
void publicarDiscovery() {
  mqtt.setBufferSize(512);

  String payloadPpm = R"({
    "name": "Sensor de Gas PPM",
    "state_topic": "bki/sensor_gas/ppm",
    "unit_of_measurement": "ppm",
    "icon": "mdi:gas-cylinder",
    "unique_id": "sensor_gas_ppm",
    "suggested_area": "Cozinha"
  })";
  mqtt.publish(DISCOVERY_GAS_PPM, payloadPpm.c_str(), true);

  String payloadAlerta = R"({
    "name": "Sensor de Gas Alerta",
    "state_topic": "bki/sensor_gas/alerta",
    "device_class": "gas",
    "payload_on": "ON",
    "payload_off": "OFF",
    "unique_id": "sensor_gas_alerta",
    "suggested_area": "Cozinha"
  })";
  mqtt.publish(DISCOVERY_GAS_ALERTA, payloadAlerta.c_str(), true);

  Serial.println("MQTT Discovery publicado!");
}

// ---------------------------------------------
//  LEITURA E CALCULO DE PPM
// ---------------------------------------------
float lerRS() {
  // Media de amostras para estabilizar o ADC, especialmente importante com
  // RL=1k (tensao de saida pequena em ar limpo = pouca margem de variacao)
  const int AMOSTRAS = 10;
  long soma = 0;
  for (int i = 0; i < AMOSTRAS; i++) {
    soma += analogRead(PINO_MQ2);
    delay(5);
  }
  float leituraADC = soma / (float)AMOSTRAS;
  float vAdc = (leituraADC / (float)ADC_RESOLUCAO) * ADC_VREF;
  float vSensor = vAdc / RATIO_DIVISOR;  // desfaz o divisor, recupera tensao real do AO
  if (vSensor < 0.01) vSensor = 0.01;    // evita divisao por zero
  return ((VCC_SENSOR / vSensor) - 1.0) * RL;
}

float lerPPM() {
  float rs = lerRS();
  float ratio = rs / R0;
  // log(ppm) = m * log(ratio) + b  ->  ppm = 10^(m*log10(ratio)+b)
  float logPpm = CURVA_LPG_M * log10(ratio) + CURVA_LPG_B;
  return pow(10, logPpm);
}

void calibrarR0() {
  Serial.println("=== CALIBRACAO MQ-2 ===");
  Serial.println("Deixe o sensor em ar limpo, ja aquecido (30-60 min ligado).");
  Serial.println("Aguardando 3 segundos...");
  delay(3000);

  float somaRs = 0;
  for (int i = 0; i < AMOSTRAS_CALIBRACAO; i++) {
    somaRs += lerRS();
    delay(200);
    if (i % 10 == 0)
      Serial.printf("  Coletando amostra %d/%d...\n", i + 1, AMOSTRAS_CALIBRACAO);
  }

  float rsMedio    = somaRs / AMOSTRAS_CALIBRACAO;
  float r0Calc     = rsMedio / RATIO_AR_LIMPO;
  float ratioAtual = rsMedio / r0Calc;  // deve ser igual a RATIO_AR_LIMPO

  Serial.println("----------------------------------");
  Serial.printf("Rs medio em ar limpo : %.2f ohms\n", rsMedio);
  Serial.printf("Ratio Rs/R0 esperado : %.2f  (valor do datasheet em ar limpo)\n", RATIO_AR_LIMPO);
  Serial.printf("Ratio Rs/R0 calculado: %.2f  (deve ser igual ao esperado)\n", ratioAtual);
  Serial.println("----------------------------------");
  Serial.printf(">>> R0 calculado: %.2f ohms <<<\n", r0Calc);
  Serial.println("Copie esse valor de R0 para a constante R0 no topo do sketch.");
  Serial.println("Depois, volte CALIBRAR para false e recompile.");
}

// ---------------------------------------------
//  PUBLICAR ESTADO - sem ArduinoJson
// ---------------------------------------------
void publicarEstado(float ppm, bool alerta) {
  char payloadPpm[16];
  dtostrf(ppm, 4, 1, payloadPpm);

  // Exibe Rs e ratio no Serial para facilitar diagnostico em bancada/gravacao
  // (esses valores nao sao publicados no MQTT, sao apenas para o monitor serial)
  float rs    = lerRS();
  float ratio = rs / R0;
  Serial.printf("[GAS] Rs=%.0f ohms | Rs/R0=%.3f | ppm=%s | alerta=%s\n",
                rs, ratio, payloadPpm, alerta ? "ON" : "OFF");

  // retain = true: o Home Assistant mantem o ultimo estado conhecido
  // mesmo apos reiniciar o broker ou o Home Assistant
  if (mqtt.publish(TOPIC_PPM, payloadPpm, true))
    Serial.printf("[MQTT] ppm publicado -> %s\n", payloadPpm);
  else
    Serial.println("[MQTT] Falha ao publicar ppm.");

  if (mqtt.publish(TOPIC_ALERTA, alerta ? "ON" : "OFF", true))
    Serial.printf("[MQTT] Alerta -> %s | OK\n", alerta ? "ON" : "OFF");
  else
    Serial.println("[MQTT] Falha ao publicar alerta.");
}

// ---------------------------------------------
//  SETUP
// ---------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);

  analogReadResolution(12);  // 0-4095, sem chamar analogSetAttenuation
                              // (licao aprendida com o GUVA-S12SD: deixar
                              // no padrao evita instabilidade)

  if (CALIBRAR) {
    calibrarR0();
    while (true) { delay(1000); }  // trava aqui - e so pra calibracao
  }                              

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.println("=== Sensor de Gas MQ-2 + MQTT Discovery - Brincando com Ideias ===");
  Serial.print("Conectando ao WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nConectado! IP: " + WiFi.localIP().toString());

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);

  if (mqtt.connect(CLIENT_ID, MQTT_USER, MQTT_PASSWORD)) {
    publicarDiscovery();
    Serial.println("[MQTT] Conectado e discovery publicado!");
  }
}

// ---------------------------------------------
//  LOOP
// ---------------------------------------------
void loop() {
  verificarWifi();

  if (WiFi.status() == WL_CONNECTED) {
    verificarMQTT();
    mqtt.loop();
  }

  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    unsigned long agora = millis();
    if (forcarPublicacao || (agora - ultimaLeitura >= INTERVALO_LEITURA_MS)) {
      float ppm = lerPPM();
      bool alerta = (ppm >= PPM_ALERTA);

      publicarEstado(ppm, alerta);

      if (alerta != ultimoAlertaPublicado) {
        Serial.printf("[GAS] Mudanca de estado de alerta: %s\n", alerta ? "ON" : "OFF");
      }
      ultimoAlertaPublicado = alerta;
      ultimaLeitura = agora;
      forcarPublicacao = false;
    }
  }
}
