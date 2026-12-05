/**
 * @file    controle_remoto.ino
 * @brief   Firmware do controle remoto do "Gigante de MDF" — ESP32 DevKit (30 pinos).
 *
 * @details
 * Lê o joystick analógico e os dois botões da placa do controle e envia
 * comandos de 1 byte ASCII ao robô pelo Bluetooth clássico (perfil SPP).
 *
 * O próprio ESP32 é o "módulo Bluetooth" do controle: não há fio entre ele
 * e o robô. Ele atua como **mestre** e se conecta ao HC-05 do robô (escravo)
 * pelo nome do dispositivo ou pelo endereço MAC (ver #USAR_MAC).
 *
 * O LED azul da placa (GPIO 2) indica a conexão: aceso = conectado ao robô.
 *
 * ### Comandos enviados
 * | Entrada                       | Byte | Quando é enviado                          |
 * |-------------------------------|------|-------------------------------------------|
 * | Joystick para cima            | `F`  | ao mudar de posição                       |
 * | Joystick para baixo           | `T`  | ao mudar de posição                       |
 * | Joystick para a direita       | `D`  | ao mudar de posição                       |
 * | Joystick para a esquerda      | `E`  | ao mudar de posição                       |
 * | Joystick no centro            | `P`  | ao voltar ao centro                       |
 * | Botão BTN_ATIRAR (GPIO 25)    | `R`  | ao pressionar (reinicia as vidas do robô) |
 * | Botão BTN_GIRAR (GPIO 26)     | `G`  | ao pressionar (giro de 180°)              |
 *
 * ### Pinos (barra J2 do ESP32 na placa do controle)
 * | Sinal       | GPIO | Pino da barra J2 |
 * |-------------|------|------------------|
 * | VRX         | 34   | 4                |
 * | VRY         | 35   | 5                |
 * | SW          | 32   | 6                |
 * | BTN_ATIRAR  | 25   | 8                |
 * | BTN_GIRAR   | 26   | 9                |
 * | LED da placa| 2    | — (LED azul do DevKit) |
 *
 * @note    Usa apenas o core Arduino do ESP32 e a biblioteca
 *          `BluetoothSerial`, que faz parte desse core (Espressif).
 *
 * @author  Joyce Cristine Nogueira (RA 243285)
 * @author  Leticia Vicente Marques (RA 244619)
 * @author  Vitória Regina Rios de Souza (RA 240594)
 * @date    2026
 * @version 1.1
 */

#include "BluetoothSerial.h"

/** Porta serial Bluetooth (SPP) usada para falar com o HC-05 do robô. */
BluetoothSerial SerialBT;

/**
 * @defgroup controle_conexao Conexão Bluetooth
 * @brief    Como o ESP32 encontra e se conecta ao HC-05 do robô.
 * @{
 */

/** 0 = conecta pelo nome (#nomeModuloReceptor); 1 = conecta pelo endereço
 *  MAC (#enderecoHC05), que é mais rápido e não confunde com outro HC-05. */
#define USAR_MAC 0

/** Nome do módulo Bluetooth do robô (todo HC-05 sai de fábrica como "HC-05"). */
String nomeModuloReceptor = "HC-05";

/** Endereço MAC do HC-05 do robô (descubra com o comando AT `AT+ADDR?`).
 *  Exemplo: +ADDR:98d3:31:fd1234  ->  {0x98, 0xD3, 0x31, 0xFD, 0x12, 0x34}.
 *  Só é usado quando #USAR_MAC = 1. */
uint8_t enderecoHC05[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

/** PIN de pareamento do HC-05 (padrão de fábrica "1234"). */
const char *PIN_HC05 = "1234";

/** LED azul do ESP32 DevKit: aceso = conectado ao robô. */
const int LED_STATUS = 2;

/** true depois da primeira conexão bem-sucedida; a partir daí a reconexão
 *  reaproveita o endereço já descoberto, o que é bem mais rápido. */
bool jaConectou = false;

/** @} */

/**
 * @defgroup controle_pinos Pinos do controle
 * @brief    Mapeamento dos pinos conforme o esquemático (conector J2 do ESP32 30 pinos).
 * @{
 */
// Mapeamento dos pinos conforme o esquemático (Conector J2 do ESP32 30 pinos)
const int PINO_VRX = 34; ///< Eixo X do joystick — pino 4 da barra J2 (entrada analógica)
const int PINO_VRY = 35; ///< Eixo Y do joystick — pino 5 da barra J2 (entrada analógica)
const int PINO_SW = 32; ///< Botão do joystick — pino 6 da barra J2 (configurado, sem função no momento)
const int PINO_BTN_RESET = 25; ///< Botão de reiniciar vidas — pino 8 (BTN_ATIRAR no esquemático)
const int PINO_BTN_GIRAR = 26; ///< Botão de giro de 180° — pino 9 (BTN_GIRAR no esquemático)
/** @} */

/**
 * @defgroup controle_estado Estado do controle
 * @brief    Debounce dos botões e último comando enviado.
 * @{
 */

// Variáveis para evitar disparos repetidos ao segurar o botão (debounce)
bool estadoAnteriorReset = HIGH;          ///< leitura anterior do botão de reset (detecção de borda)
bool estadoAnteriorGirar = HIGH;          ///< leitura anterior do botão de girar (detecção de borda)
unsigned long ultimoTempoBotao = 0;       ///< instante (ms) do último comando enviado por botão
const unsigned long delayDebounce = 50;   ///< tempo mínimo (ms) entre dois comandos de botão

/** Último comando de movimento enviado. O joystick só transmite quando o
 *  comando muda, para não sobrecarregar o Bluetooth. */
char ultimoComandoJoystick = 'P';

/** @} */

/**
 * @addtogroup controle_conexao
 * @{
 */

/**
 * @brief  Tenta conectar ao HC-05 do robô.
 *
 * Na primeira vez procura o robô pelo nome ou pelo MAC (#USAR_MAC). Depois
 * de uma conexão bem-sucedida, as reconexões usam `SerialBT.connect()` sem
 * argumentos, que reaproveita o endereço já encontrado.
 *
 * @warning Bloqueia o programa enquanto tenta (alguns segundos pelo MAC,
 *          até ~30 s pelo nome). Nesse tempo o joystick e os botões não respondem.
 * @return  true se ficou conectado.
 */
bool conectarRobo() {
  bool ok;
  if (jaConectou) {
    ok = SerialBT.connect();
  } else {
#if USAR_MAC
    ok = SerialBT.connect(enderecoHC05);
#else
    ok = SerialBT.connect(nomeModuloReceptor);
#endif
  }
  if (ok) jaConectou = true;
  digitalWrite(LED_STATUS, ok ? HIGH : LOW);
  return ok;
}

/** @} */

/**
 * @brief Inicialização: pinos, Bluetooth em modo mestre e primeira conexão.
 *
 * Os botões ligam o pino ao GND, por isso usam `INPUT_PULLUP` (nível baixo
 * = pressionado). Mensagens de depuração saem no Monitor Serial
 * (115200 bps), mas o controle funciona sem computador: o LED da placa
 * mostra se está conectado.
 */
void setup() {
  Serial.begin(115200);

  // Botões ligados ao GND precisam de INPUT_PULLUP
  pinMode(PINO_SW, INPUT_PULLUP);
  pinMode(PINO_BTN_RESET, INPUT_PULLUP);
  pinMode(PINO_BTN_GIRAR, INPUT_PULLUP);

  pinMode(LED_STATUS, OUTPUT);
  digitalWrite(LED_STATUS, LOW);

  // Inicia o Bluetooth do ESP32 em modo Master (true)
  SerialBT.begin("Controle_ESP32", true);

  // PIN do HC-05 (a assinatura de setPin mudou na versão 3.x do core ESP32)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  SerialBT.setPin(PIN_HC05, 4);
#else
  SerialBT.setPin(PIN_HC05);
#endif

  Serial.println("Procurando o modulo Bluetooth do robo...");

  // Tenta conectar ao módulo Bluetooth da outra placa
  if (conectarRobo()) {
    Serial.println("Conectado com sucesso ao modulo Bluetooth!");
  } else {
    Serial.println("Falha ao conectar. Verifique se o modulo esta ligado e o nome esta correto.");
  }
}

/**
 * @brief Laço principal, executado a cada ~20 ms.
 *
 *  1. Se a conexão caiu, apaga o LED e tenta reconectar (#conectarRobo).
 *  2. Botão de reset: na borda de descida, envia `R`.
 *  3. Botão de girar: na borda de descida, envia `G`.
 *     Os dois botões compartilham o mesmo tempo de debounce (#delayDebounce).
 *  4. Joystick: converte a posição em `F`, `T`, `D`, `E` ou `P` e envia
 *     apenas quando o comando muda.
 *
 * Zonas do joystick (ADC de 12 bits, 0 a 4095, centro ~2048):
 * | Condição          | Comando |
 * |-------------------|---------|
 * | Y > 3200          | `F`     |
 * | Y < 800           | `T`     |
 * | X > 3200          | `D`     |
 * | X < 800           | `E`     |
 * | caso contrário    | `P`     |
 *
 * O eixo Y tem prioridade sobre o X (movimentos diagonais viram frente/trás).
 */
void loop() {
  // Reconecta automaticamente caso a conexão caia
  if (!SerialBT.connected()) {
    digitalWrite(LED_STATUS, LOW);
    if (conectarRobo()) {
      ultimoComandoJoystick = 0;   // força reenviar a posição atual do joystick
    }
    return;                        // so le os controles quando estiver conectado
  }

  unsigned long tempoAtual = millis();

  // --- 1. BOTÃO DE RESETAR VIDAS (BTN_ATIRAR -> GPIO 25) ---
  bool leituraReset = digitalRead(PINO_BTN_RESET);
  if (leituraReset == LOW && estadoAnteriorReset == HIGH && (tempoAtual - ultimoTempoBotao > delayDebounce)) {
    SerialBT.write('R'); // Envia 'R' para resetar os 3 LEDs na outra placa
    Serial.println("Comando enviado: R (Resetar vidas)");
    ultimoTempoBotao = tempoAtual;
  }
  estadoAnteriorReset = leituraReset;

  // --- 2. BOTÃO DE GIRAR 180 GRAUS (BTN_GIRAR -> GPIO 26) ---
  bool leituraGirar = digitalRead(PINO_BTN_GIRAR);
  if (leituraGirar == LOW && estadoAnteriorGirar == HIGH && (tempoAtual - ultimoTempoBotao > delayDebounce)) {
    SerialBT.write('G'); // Envia 'G' para o robô girar 180°
    Serial.println("Comando enviado: G (Girar 180 graus)");
    ultimoTempoBotao = tempoAtual;
  }
  estadoAnteriorGirar = leituraGirar;

  // --- 3. LEITURA DO JOYSTICK (Movimentação) ---
  int valorX = analogRead(PINO_VRX); // 0 a 4095 no ESP32 (centro ~2048)
  int valorY = analogRead(PINO_VRY);

  char comandoAtual = 'P'; // 'P' = Parado
  if (valorY > 3200) comandoAtual = 'F'; // Frente
  else if (valorY < 800) comandoAtual = 'T'; // Trás
  else if (valorX > 3200) comandoAtual = 'D'; // Direita
  else if (valorX < 800) comandoAtual = 'E'; // Esquerda

  if (comandoAtual != ultimoComandoJoystick) {
    SerialBT.write(comandoAtual);
    ultimoComandoJoystick = comandoAtual;
  }

  delay(20);
}
