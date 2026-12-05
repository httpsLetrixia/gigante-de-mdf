/**
 * @file    configura_hc05.ino
 * @brief   Configura o HC-05 do robô automaticamente usando o ESP32 (comandos AT).
 *
 * Deixa o HC-05 como escravo, 9600 bps 8N1 (velocidade do ATmega328P),
 * PIN 1234 e com um nome próprio, e mostra o endereço MAC já no formato
 * do controle_remoto.ino.
 *
 * Ligação (HC-05 fora da placa do robô):
 * | HC-05      | ESP32          |
 * |------------|----------------|
 * | VCC        | VIN (5 V)      |
 * | GND        | GND            |
 * | TXD        | GPIO 16 (RX2)  |
 * | RXD        | GPIO 17 (TX2)  |
 * | EN / KEY   | 3V3 (modo AT)  |
 *
 * Abra o Monitor Serial a 115200 bps para ver o resultado.
 */

#define PINO_RX2 16
#define PINO_TX2 17
#define LED_PLACA 2

/** Nome que o HC-05 vai ter (use o mesmo em nomeModuloReceptor no controle). */
const char *NOME_HC05 = "GIGANTE_MDF";

/** Envia um comando AT e devolve a resposta (espera até 1 s). */
String enviar(const String &cmd) {
  while (Serial2.available()) Serial2.read();
  Serial2.print(cmd);
  Serial2.print("\r\n");
  String resp = "";
  unsigned long t0 = millis();
  while (millis() - t0 < 1000) {
    while (Serial2.available()) resp += (char)Serial2.read();
    if (resp.indexOf("OK") >= 0 || resp.indexOf("ERROR") >= 0) break;
  }
  resp.trim();
  Serial.print(cmd);
  Serial.print("  ->  ");
  Serial.println(resp.length() ? resp : String("(sem resposta)"));
  return resp;
}

/** Envia o comando; se der ERROR, tenta de novo com o valor entre aspas
 *  (algumas versões do HC-05 exigem aspas no PIN e no nome). */
bool enviarComValor(const String &cmd, const String &valor) {
  if (enviar(cmd + valor).indexOf("OK") >= 0) return true;
  return enviar(cmd + "\"" + valor + "\"").indexOf("OK") >= 0;
}

/** Completa um trecho hexadecimal com zeros à esquerda. */
String completa(String s, unsigned int tam) {
  while (s.length() < tam) s = "0" + s;
  return s;
}

/** Converte "+ADDR:98d3:31:fd1234" em "{0x98, 0xD3, 0x31, 0xFD, 0x12, 0x34}". */
String macParaCodigo(String resp) {
  int i = resp.indexOf("+ADDR:");
  if (i < 0) return "";
  String a = resp.substring(i + 6);
  int fim = a.indexOf('\r');
  if (fim < 0) fim = a.indexOf('\n');
  if (fim >= 0) a = a.substring(0, fim);
  a.trim();
  int p1 = a.indexOf(':');
  int p2 = a.indexOf(':', p1 + 1);
  if (p1 < 0 || p2 < 0) return "";
  String hex = completa(a.substring(0, p1), 4) + completa(a.substring(p1 + 1, p2), 2) +
               completa(a.substring(p2 + 1), 6);
  hex.toUpperCase();
  String out = "{";
  for (int k = 0; k < 6; k++) {
    out += "0x" + hex.substring(k * 2, k * 2 + 2);
    if (k < 5) out += ", ";
  }
  return out + "}";
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PLACA, OUTPUT);
  delay(1500);
  Serial2.begin(38400, SERIAL_8N1, PINO_RX2, PINO_TX2);   // modo AT = 38400 bps

  Serial.println();
  Serial.println("===== Configurando o HC-05 =====");

  if (enviar("AT").indexOf("OK") < 0) {
    Serial.println("O HC-05 nao respondeu. Confira os fios (TXD->16, RXD->17) e se ele");
    Serial.println("esta em modo AT: LED piscando DEVAGAR (~2 s). Se piscar rapido, ligue");
    Serial.println("o EN/KEY no 3V3 (ou segure o botao do modulo) e religue o HC-05.");
    return;
  }

  bool ok = true;
  ok &= enviar("AT+ROLE=0").indexOf("OK") >= 0;            // escravo
  ok &= enviar("AT+UART=9600,0,0").indexOf("OK") >= 0;     // 9600, 1 stop bit, sem paridade
  ok &= enviarComValor("AT+PSWD=", "1234");
  ok &= enviarComValor("AT+NAME=", NOME_HC05);

  Serial.println("----- Conferindo -----");
  enviar("AT+ROLE?");
  enviar("AT+UART?");
  enviar("AT+PSWD?");
  String mac = macParaCodigo(enviar("AT+ADDR?"));

  Serial.println("================================");
  Serial.println(ok ? "CONFIGURADO COM SUCESSO!" : "Algum comando falhou - veja as linhas acima.");
  Serial.println("No controle_remoto.ino use:");
  Serial.print("  String nomeModuloReceptor = \"");
  Serial.print(NOME_HC05);
  Serial.println("\";");
  if (mac.length()) {
    Serial.println("  ou, pelo MAC (#define USAR_MAC 1):");
    Serial.print("  uint8_t enderecoHC05[6] = ");
    Serial.print(mac);
    Serial.println(";");
  }
  Serial.println("Agora desligue o EN/KEY, religue o HC-05 e coloque de volta no robo.");

  // LED da placa: pisca rapido = sucesso, aceso fixo = falhou algo
  for (int k = 0; k < 20 && ok; k++) {
    digitalWrite(LED_PLACA, k % 2);
    delay(100);
  }
  digitalWrite(LED_PLACA, ok ? LOW : HIGH);
}

void loop() {
  // Ponte manual: o que digitar no Monitor Serial vai para o HC-05 (e vice-versa)
  while (Serial.available()) Serial2.write(Serial.read());
  while (Serial2.available()) Serial.write(Serial2.read());
}
