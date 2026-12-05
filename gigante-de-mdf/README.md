# Gigante de MDF

Robô de combate a laser controlado por Bluetooth, desenvolvido para o trabalho da disciplina **Programação de Hardware 2026** do curso de Engenharia de Computação da **Universidade Santa Cecília (Unisanta)**.

O robô usa um **ATmega328P** programado em C puro (somente avr-libc, sem bibliotecas Arduino), recebe comandos de um **controle remoto com ESP32** via módulo **HC-05**, dispara um laser vermelho que pisca em 1 s ligado / 1 s desligado e possui um receptor (LDR) que, ao ser atingido pelo laser adversário, tira uma "vida", para o robô por 5 segundos e o faz girar 180°.

A documentação do código, gerada com **Doxygen**, é publicada automaticamente no GitHub Pages deste repositório (veja [Documentação Doxygen](#documentação-doxygen)).

---

## Sumário

- [Funcionalidades](#funcionalidades)
- [Atendimento aos requisitos do edital](#atendimento-aos-requisitos-do-edital)
- [Arquitetura do sistema](#arquitetura-do-sistema)
- [Hardware do robô](#hardware-do-robô)
- [Controle remoto](#controle-remoto)
- [Protocolo de comunicação](#protocolo-de-comunicação)
- [Firmware do robô](#firmware-do-robô)
- [Calibração](#calibração)
- [Como compilar e gravar](#como-compilar-e-gravar)
- [Documentação Doxygen](#documentação-doxygen)
- [Estrutura do repositório](#estrutura-do-repositório)
- [Autores](#autores)

---

## Funcionalidades

- **Movimentação** para frente, para trás e giro no próprio eixo (direita/esquerda), com velocidade controlada por **PWM**.
- **Arma laser** acionada por **timer**: 1 s ligado / 1 s desligado, de forma independente do laço principal.
- **Receptor de laser** com LDR e detecção adaptativa: compara cada leitura com a luz ambiente, que é acompanhada lentamente por média móvel.
- **3 LEDs de vida**: começam acesos e apagam um a cada acerto recebido.
- **Penalidade**: ao ser atingido, motores e receptor ficam desligados por **5 s**; depois o robô gira **180°** e volta ao controle.
- **Eliminação**: com 0 vidas o robô para e o laser é desligado.
- **Reinício das vidas** por um botão do controle, tratado no robô **dentro da interrupção** de recepção da USART.
- **Giro de 180° sob demanda** por outro botão do controle.
- **Status para calibração** (comando `?`), legível em qualquer app de terminal Bluetooth no celular.

---

## Atendimento aos requisitos do edital

| # | Requisito do edital | Como foi atendido |
|---|---------------------|-------------------|
| 1 | Microcontrolador ATmega328(P) | ATmega328P com cristal de 16 MHz |
| 2 | Motores controlados pelo periférico PWM | **Timer0** em Fast PWM 8 bits (~976 Hz) nos pinos EN do L293D (OC0A = PD6, OC0B = PD5) |
| 3 | Laser controlado por timer, 1 s ligado / 1 s desligado | **Timer1** em CTC gerando interrupção a exatamente 1 Hz; a ISR alterna o pino do laser (PB0) |
| 4 | Ao detectar o laser: desativar motores e receptor, reativar após 5 s | Estado `EST_PENALIDADE`: motores parados e LDR ignorado por `TEMPO_PENALIDADE_MS` = 5000 ms |
| 5 | A cada acerto: apagar um LED e girar 180° no próprio eixo | `tratar_acerto()` decrementa as vidas e atualiza os LEDs; ao fim da penalidade, `iniciar_giro()` |
| 6 | 3 LEDs de vida, cada um em um GPIO | LED1 = PB1, LED2 = PD4, LED3 = PD7 |
| 7 | Botão para reiniciar as vidas (de preferência por interrupção) | Botão do controle (GPIO 25) envia `R`; no robô o comando é tratado na **ISR `USART_RX_vect`** |
| 8 | Sem shields prontos; circuito de acionamento próprio | Placas próprias, projetadas no KiCad, com ponte H **L293D** |
| 9 | Sem bibliotecas prontas (exceto as do fabricante) | Robô: apenas avr-libc (`avr/io.h`, `avr/interrupt.h`, `util/atomic.h`, `stdint.h`). Controle: apenas o core ESP32 da Espressif e a `BluetoothSerial`, que faz parte dele |
| 10 | Código no GitHub com documentação e explicação na página principal | Este repositório e este README |
| 11 | Documentação de software com Doxygen | Comentários Doxygen nos dois firmwares + `Doxyfile` + publicação automática |

---

## Arquitetura do sistema

```
  CONTROLE REMOTO                          ROBÔ
 ┌─────────────────┐                      ┌─────────────────────────────────────────┐
 │ Joystick        │                      │                                         │
 │ Botão reset     ├─► ESP32 ))) Bluetooth ))) HC-05 ──USART0──► ATmega328P          │
 │ Botão girar     │                      │                         │               │
 │ 9 V → L7805     │                      │   Timer0 (PWM) ─► L293D ─► Motores E/D  │
 └─────────────────┘                      │   Timer1 (1 Hz) ─► TIP41 ─► Laser       │
                                          │   ADC0          ◄─ LDR (receptor)       │
                                          │   GPIO          ─► 3 LEDs de vida       │
                                          └─────────────────────────────────────────┘
```

---

## Hardware do robô

### Principais componentes

| Componente | Função |
|------------|--------|
| ATmega328P + cristal 16 MHz (2 × 22 pF) | Microcontrolador |
| L293D | Ponte H dupla para os dois motores DC; os motores (VCC2) recebem os 9 V da bateria |
| 2 × L7805 + capacitores 10 µF / 100 nF | Regulação 9 V → 5 V: um regulador alimenta o ATmega e os periféricos (+5V), o outro alimenta a lógica do L293D (VCC1) |
| HC-05 | Módulo Bluetooth (escravo) |
| Divisor 1 kΩ / 2 kΩ | Adapta o TX do ATmega (5 V) para o RX do HC-05 (3,3 V) |
| TIP41 + resistor de base 1 kΩ | Chave do módulo laser |
| Módulo laser vermelho | "Arma" |
| LDR + resistor 10 kΩ | Receptor de laser (divisor de tensão no ADC0) |
| 3 LEDs + resistores | Indicadores de vida |
| Resistor 10 kΩ | Pull-up do RESET |
| Capacitor 100 nF no AREF | Filtro da referência do ADC |

### Mapa de pinos

| Sinal | Pino AVR | Ligação |
|-------|----------|---------|
| Laser | PB0 | base do TIP41 via R5 (1 kΩ) |
| LED1 (vida 1) | PB1 | |
| Dianteiro D | PB2 | L293D 4A (pino 15) |
| Traseiro D | PB3 | L293D 3A (pino 10) |
| Dianteiro E | PB4 | L293D 2A (pino 7) |
| Traseiro E | PB5 | L293D 1A (pino 2) |
| LDR | PC0 / ADC0 | divisor LDR + 10 kΩ |
| RX (← TX do HC-05) | PD0 | |
| TX (→ RX do HC-05) | PD1 | divisor 1 kΩ / 2 kΩ |
| State do HC-05 | PD2 | opcional |
| LED2 (vida 2) | PD4 | |
| d — EN3,4 (PWM motor D) | PD5 / OC0B | L293D pino 9 |
| e — EN1,2 (PWM motor E) | PD6 / OC0A | L293D pino 1 |
| LED3 (vida 3) | PD7 | |

### Receptor (LDR)

O LDR fica entre +5 V e o ADC0, com um resistor de 10 kΩ para o GND. Quanto **mais luz**, menor a resistência do LDR e **maior a tensão** lida no ADC. Por isso o firmware considera "acerto" quando a leitura sobe acima da luz ambiente.

### Esquemático e PCB

Imagens geradas a partir dos arquivos do KiCad em [`robo/hardware`](robo/hardware) (versões em SVG na pasta [`docs/img`](docs/img)).

![Esquemático do robô](docs/img/robo_esquematico.png)

<p align="center">
  <img src="docs/img/robo_pcb.png" alt="PCB do robô (face inferior com as trilhas)" width="480">
</p>

---

## Controle remoto

O controle é uma placa própria com um **ESP32 DevKit de 30 pinos** (encaixado em duas barras de 15 pinos, J2 e J3), um **joystick analógico** e dois **botões**, alimentada por uma bateria de 9 V regulada por um L7805. O ESP32 atua como **mestre Bluetooth**, conecta-se ao HC-05 do robô pelo nome do dispositivo e envia os comandos do [protocolo](#protocolo-de-comunicação).

- Firmware: [`controle/firmware/controle_remoto/controle_remoto.ino`](controle/firmware/controle_remoto/controle_remoto.ino)
- Projeto KiCad: [`controle/hardware`](controle/hardware) (Gerber, furação e G-code de fresagem em [`controle/hardware/fabricacao`](controle/hardware/fabricacao))

### Ligações

| Sinal | Borne da placa | Barra J2 do ESP32 | GPIO | Função no firmware |
|-------|----------------|-------------------|------|--------------------|
| VRX (eixo X do joystick) | J7 pino 3 | pino 4 | 34 | direita / esquerda |
| VRY (eixo Y do joystick) | J7 pino 2 | pino 5 | 35 | frente / trás |
| SW (botão do joystick) | J7 pino 1 | pino 6 | 32 | configurado, sem função no momento |
| BTN_ATIRAR | J1 pino 1 | pino 8 | 25 | **reinicia as vidas** (envia `R`) |
| BTN_GIRAR | J5 pino 1 | pino 9 | 26 | **giro de 180°** (envia `G`) |
| GND | J7 pino 5, J1/J5 pino 2 | pino 14 | — | |
| +5 V (saída do L7805) | — | pino 15 (VIN) | — | |
| +3V3 do ESP32 | J7 pino 4 | barra J3, pino 15 | — | alimentação do joystick |
| LED azul do DevKit | — | — | 2 | aceso = conectado ao robô |

A bateria entra pelo borne J4 e passa pela chave SW1 (Ligar) antes do regulador L7805. Joystick e botões são ligados por bornes de parafuso.

Os botões ligam o pino ao GND quando pressionados, por isso o firmware usa `INPUT_PULLUP`.

### Funcionamento do firmware

- **Botões:** cada botão envia seu comando uma única vez, na borda de descida (quando é pressionado), com debounce de 50 ms. Segurar o botão não repete o envio.
- **Joystick:** a posição é lida pelo ADC de 12 bits (0–4095, centro ≈ 2048) e convertida em comando. O comando só é transmitido quando muda, para não sobrecarregar o Bluetooth; o robô continua executando o último comando recebido.

| Condição | Comando |
|----------|---------|
| Y > 3200 | `F` (frente) |
| Y < 800 | `T` (trás) |
| X > 3200 | `D` (direita) |
| X < 800 | `E` (esquerda) |
| caso contrário | `P` (parado) |

O eixo Y tem prioridade: em diagonais o robô anda para frente ou para trás.

- **Conexão:** o LED azul da placa (GPIO 2) fica aceso enquanto o controle está conectado ao robô. Se o link cair, o `loop()` tenta reconectar automaticamente. Mensagens de depuração também saem no Monitor Serial a 115200 bps, mas não são necessárias.

### Conexão Bluetooth entre o controle e o robô

O ESP32 já tem Bluetooth clássico integrado, então **não há fio nem módulo Bluetooth na placa do controle**: a ligação com o HC-05 do robô é sem fio.

| Lado | Papel | Configuração |
|------|-------|--------------|
| Robô (HC-05) | escravo (padrão de fábrica) | 9600 bps no modo de dados (padrão), PIN padrão `1234` |
| Controle (ESP32) | mestre | `SerialBT.begin("Controle_ESP32", true)`, PIN `1234` e conexão pelo nome ou pelo MAC |

No robô, o HC-05 é ligado ao ATmega328P pela placa (conector J4): TXD do HC-05 → PD0, PD1 → divisor 1 kΩ/2 kΩ → RXD do HC-05, +5 V e GND.

Passo a passo:

1. Ligue o robô. O LED do HC-05 pisca rápido enquanto espera conexão.
2. Ligue o controle. O ESP32 procura o HC-05 e se conecta (pelo nome a busca pode levar até ~30 s; pelo MAC é mais rápida).
3. Com a conexão feita, o **LED azul do ESP32 (GPIO 2) acende** e o LED do HC-05 passa a dar duas piscadas curtas a cada ~2 s. Não é preciso computador nem Monitor Serial.
4. Se a conexão cair, o LED azul apaga e o controle tenta reconectar sozinho; enquanto isso, o joystick e os botões ficam sem efeito.

Conectando pelo endereço MAC (recomendado na competição, porque todo HC-05 sai de fábrica com o nome `HC-05` e o controle poderia se conectar ao robô adversário):

1. Descubra o endereço do seu HC-05 com o comando AT `AT+ADDR?` (resposta no formato `+ADDR:98d3:31:fd1234`).
2. Em `controle_remoto.ino`, mude `#define USAR_MAC` para `1` e preencha `enderecoHC05` com os 6 bytes, por exemplo `{0x98, 0xD3, 0x31, 0xFD, 0x12, 0x34}`.

Outra opção é renomear o módulo (`AT+NAME=...`) e alterar `nomeModuloReceptor`.

### Esquemático e PCB

Imagens geradas a partir dos arquivos do KiCad (versões em SVG na pasta [`docs/img`](docs/img)).

| Esquemático | PCB (face inferior com as trilhas) |
|:---:|:---:|
| ![Esquemático do controle](docs/img/controle_esquematico.png) | ![PCB do controle](docs/img/controle_pcb.png) |

---

## Protocolo de comunicação

Comandos de **1 byte ASCII**, a **9600 bps, 8N1** no lado do robô (USART do ATmega ↔ HC-05). Letras minúsculas também são aceitas; `\r`, `\n` e quaisquer outros bytes são ignorados.

| Byte | Origem | Ação no robô |
|------|--------|--------------|
| `F` | joystick | anda para frente |
| `T` | joystick | anda para trás |
| `D` | joystick | gira para a direita no próprio eixo |
| `E` | joystick | gira para a esquerda no próprio eixo |
| `P` | joystick no centro | para |
| `G` | botão BTN_GIRAR | giro de 180° (só quando o robô está livre, em `EST_NORMAL`) |
| `R` | botão BTN_ATIRAR | reinicia as 3 vidas, reacende os LEDs e o laser, devolve o controle |
| `?` | app de terminal no celular | responde com o status |

Os comandos de movimento são "persistentes": o robô continua executando o último recebido até chegar outro.

Resposta ao `?`:

```
V=3 LDR=412 BASE=398 EST=0
```

| Campo | Significado |
|-------|-------------|
| `V` | vidas restantes |
| `LDR` | última leitura do ADC (0–1023) |
| `BASE` | luz ambiente estimada |
| `EST` | estado: 0 = normal, 1 = penalidade, 2 = girando, 3 = eliminado |

---

## Firmware do robô

Todo o firmware do robô está em [`robo/firmware/src/main.c`](robo/firmware/src/main.c), organizado em módulos (grupos do Doxygen): configuração, pinos, base de tempo, laser, LEDs, motores, LDR, USART e lógica do jogo.

### Uso dos periféricos

| Periférico | Configuração | Cálculo |
|------------|--------------|---------|
| **Timer0** — PWM dos motores | Fast PWM 8 bits, prescaler 64 | 16 MHz / (64 × 256) ≈ **976 Hz** |
| **Timer1** — laser | CTC, prescaler 256, OCR1A = 62499 | 16 MHz / 256 / 62500 = **1 Hz** → alterna a cada 1 s |
| **Timer2** — base de tempo | CTC, prescaler 64, OCR2A = 249 | 16 MHz / 64 / 250 = **1 kHz** → tick de 1 ms |
| **ADC** — LDR | referência AVCC, prescaler 128, canal 0 | 125 kHz de clock → ~104 µs por conversão |
| **USART0** — HC-05 | 8N1, U2X = 1, UBRR = 207 | 16 MHz / (8 × 208) ≈ **9615 bps** (erro 0,2%) |

Interrupções usadas: `TIMER1_COMPA_vect` (laser), `TIMER2_COMPA_vect` (milissegundos) e `USART_RX_vect` (comandos).

### Máquina de estados

| Estado | Comportamento | Sai quando… |
|--------|---------------|-------------|
| `EST_NORMAL` | obedece o último comando de movimento | laser detectado → `EST_PENALIDADE` (ou `EST_ELIMINADO` se acabaram as vidas); `G` → `EST_GIRANDO` |
| `EST_PENALIDADE` | motores parados, receptor desligado | passam 5 s → reativa o receptor e vai para `EST_GIRANDO` |
| `EST_GIRANDO` | gira no próprio eixo por `TEMPO_GIRO_180_MS` | tempo esgotado → `EST_NORMAL`; laser detectado → `EST_PENALIDADE`/`EST_ELIMINADO` |
| `EST_ELIMINADO` | motores parados, laser desligado, receptor ignorado | recebe `R` → `EST_NORMAL` |

O comando `R` leva o robô a `EST_NORMAL` a partir de qualquer estado.

### Detecção do laser

A cada 5 ms o LDR é lido e comparado com a luz ambiente (`BASE`):

1. Na partida, `BASE` é a média de 32 leituras.
2. Uma leitura conta como "laser" se `LDR > BASE + LDR_MARGEM`.
3. São necessárias `LDR_CONFIRMACOES` leituras seguidas para confirmar o acerto, o que evita falsos positivos por ruído.
4. A `BASE` é atualizada a cada ~100 ms por uma média móvel de 32 amostras, **apenas** com leituras abaixo de `BASE + LDR_MARGEM/2`. Assim o robô se adapta a mudanças de iluminação do ambiente, mas nunca "aprende" o laser como luz normal.

### Motores

A função `motores(esq, dir)` recebe velocidades de −255 a 255 pelo lado **físico** do robô. As macros `TROCAR_MOTORES`, `INVERTER_MOTOR_ESQ` e `INVERTER_MOTOR_DIR` corrigem a montagem sem precisar mexer na fiação nem no restante do código. Para parar um canal, o pino de PWM é desconectado do timer e forçado em nível baixo, pois em Fast PWM um `OCR = 0` ainda gera um pulso curto.

---

## Calibração

Todos os ajustes do robô ficam no bloco **CONFIGURAÇÃO**, no início de `main.c`:

| Macro | Padrão | Para que serve |
|-------|--------|----------------|
| `TROCAR_MOTORES` | 1 | 1 se o motor esquerdo estiver no borne "Motor D" da placa |
| `INVERTER_MOTOR_ESQ` / `INVERTER_MOTOR_DIR` | 0 | inverte o sentido de um motor |
| `VEL_FRENTE` | 200 | PWM (0–255) para frente/trás |
| `VEL_CURVA` | 170 | PWM para virar |
| `VEL_GIRO_180` | 200 | PWM durante o giro de 180° |
| `TEMPO_GIRO_180_MS` | 650 | duração do giro; ajuste no chão até dar exatamente 180° |
| `TEMPO_PENALIDADE_MS` | 5000 | tempo parado após um acerto |
| `LDR_MARGEM` | 150 | quanto acima da luz ambiente conta como laser |
| `LDR_CONFIRMACOES` | 3 | leituras seguidas para confirmar |
| `LDR_PERIODO_MS` | 5 | intervalo entre leituras do LDR |
| `USAR_PINO_STATE` | 0 | 1 = para o robô se o Bluetooth desconectar |

**Calibrando o LDR:** conecte o celular ao HC-05 com um app de terminal Bluetooth e envie `?` com o robô no local da prova. Anote `LDR` sem laser e com o laser apontado para o difusor, e ajuste `LDR_MARGEM` para um valor entre essa diferença e o ruído normal da leitura.

No controle, os limites do joystick (800 e 3200) e o nome do módulo (`nomeModuloReceptor`) ficam no início de `controle_remoto.ino`.

---

## Como compilar e gravar

### Robô (ATmega328P) com avr-gcc + avrdude

Pré-requisitos: `avr-gcc`, `avr-libc` e `avrdude`.

```bash
cd robo/firmware
make                 # gera build/gigante.hex
make size            # mostra o uso de memória
make flash           # grava com USBasp (padrão)
make flash PROGRAMMER=arduino PORT=COM3   # gravando com Arduino as ISP / bootloader
```

Fuses para cristal externo de 16 MHz (só é preciso uma vez, em um chip que ainda use o oscilador interno de fábrica):

```bash
make fuses           # lfuse=0xFF hfuse=0xD9 efuse=0xFD
```

### Robô com Microchip Studio

Crie um projeto *GCC C Executable* para o **ATmega328P**, substitua o `main.c` gerado pelo deste repositório e compile. O `F_CPU` já é definido no código como 16 MHz.

### Controle (ESP32) com Arduino IDE

1. Instale o pacote de placas **esp32 by Espressif Systems** no Gerenciador de Placas.
2. Abra `controle/firmware/controle_remoto/controle_remoto.ino`.
3. Selecione a placa **ESP32 Dev Module** e a porta COM do ESP32.
4. Clique em **Carregar**. Abra o Monitor Serial a 115200 bps para acompanhar a conexão.

A biblioteca `BluetoothSerial` exige um ESP32 com Bluetooth clássico (o ESP32 original, como o do DevKit de 30 pinos).

---

## Documentação Doxygen

Os dois firmwares são comentados no padrão Doxygen. O `Doxyfile` na raiz usa este README como página inicial e gera, além da referência das funções, os grafos de chamadas e o diagrama da máquina de estados do robô (requer Graphviz).

### Gerar localmente

```bash
doxygen Doxyfile
# abra docs/doxygen/html/index.html no navegador
```

### Publicação automática no GitHub Pages

O workflow [`.github/workflows/doxygen.yml`](.github/workflows/doxygen.yml) gera a documentação a cada `push` na branch `main` e a publica no GitHub Pages. Para ativar, uma única vez:

1. No GitHub, abra **Settings → Pages**.
2. Em **Build and deployment → Source**, escolha **GitHub Actions**.

A documentação ficará em `https://<seu-usuario>.github.io/<nome-do-repositorio>/`.

---

## Estrutura do repositório

```
.
├── README.md                          ← este arquivo (também é a página inicial do Doxygen)
├── Doxyfile                           ← configuração do Doxygen
├── robo/
│   ├── firmware/
│   │   ├── Makefile                   ← compilação e gravação com avr-gcc/avrdude
│   │   └── src/main.c                 ← firmware do robô (ATmega328P)
│   └── hardware/                      ← projeto KiCad do robô
├── controle/
│   ├── firmware/
│   │   ├── controle_remoto/controle_remoto.ino  ← firmware do controle (ESP32)
│   │   └── configura_hc05/configura_hc05.ino    ← configura o HC-05 por comandos AT
│   └── hardware/                      ← projeto KiCad do controle (+ fabricacao/)
├── docs/
│   └── img/                           ← esquemáticos e PCBs
└── .github/workflows/
    └── doxygen.yml                    ← gera e publica a documentação
```

---

## Autores

| Nome | RA |
|------|----|
| Joyce Cristine Nogueira | 243285 |
| Leticia Vicente Marques | 244619 |
| Vitória Regina Rios de Souza | 240594 |

Trabalho desenvolvido para a disciplina **Programação de Hardware** — Engenharia de Computação, Universidade Santa Cecília (Unisanta), 2026.
