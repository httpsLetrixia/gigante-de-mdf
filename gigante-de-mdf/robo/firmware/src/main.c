/**
 * @file    main.c
 * @brief   Firmware do robô "Gigante de MDF" — ATmega328P a 16 MHz.
 *
 * @details
 * Recebe comandos via Bluetooth (módulo HC-05) enviados pelo controle
 * remoto baseado em ESP32 e controla:
 *  - os dois motores DC (ponte H L293D, velocidade por PWM do Timer0);
 *  - a "arma" laser (pisca 1 s ligado / 1 s desligado pelo Timer1);
 *  - o receptor de laser (LDR lido pelo ADC0);
 *  - os 3 LEDs de vida.
 *
 * ### Comandos aceitos (1 byte ASCII, maiúsculo ou minúsculo)
 * | Byte | Ação                                                        |
 * |------|-------------------------------------------------------------|
 * | `F`  | frente                                                      |
 * | `T`  | trás                                                        |
 * | `D`  | gira para a direita                                         |
 * | `E`  | gira para a esquerda                                        |
 * | `P`  | parado                                                      |
 * | `R`  | reinicia as 3 vidas (tratado dentro da interrupção da USART)|
 * | `G`  | giro de 180° no próprio eixo                                |
 * | `?`  | devolve status (vidas, leitura do LDR, base, estado)        |
 *
 * O comando `?` é útil para calibrar o LDR usando um app de terminal
 * Bluetooth no celular.
 *
 * ### Periféricos usados
 * | Periférico | Modo                    | Função                                   |
 * |------------|-------------------------|------------------------------------------|
 * | Timer0     | Fast PWM 8 bits, ~976 Hz| velocidade dos motores (OC0A=PD6, OC0B=PD5) |
 * | Timer1     | CTC, 1 Hz exato         | laser 1 s ligado / 1 s desligado         |
 * | Timer2     | CTC, 1 kHz              | base de tempo em milissegundos           |
 * | ADC0 (PC0) | conversão única, AVCC   | receptor LDR                             |
 * | USART0     | 9600 8N1 + interrupção RX | comunicação com o HC-05                |
 *
 * ### Mapa de pinos (conforme o esquemático)
 * | Sinal          | Pino AVR | Função                        |
 * |----------------|----------|-------------------------------|
 * | Laser (TIP41)  | PB0      | via R5 1k na base do TIP41    |
 * | Led1           | PB1      | vida 1                        |
 * | Dianteiro D    | PB2      | L293D 4A (pino 15)            |
 * | Traseiro D     | PB3      | L293D 3A (pino 10)            |
 * | Dianteiro E    | PB4      | L293D 2A (pino 7)             |
 * | Traseiro E     | PB5      | L293D 1A (pino 2)             |
 * | LDR            | PC0/ADC0 | divisor LDR + 10k             |
 * | RX (HC-05 TX)  | PD0      |                               |
 * | TX (HC-05 RX)  | PD1      | divisor 1k/2k (5 V → 3,3 V)   |
 * | State HC-05    | PD2      | opcional                      |
 * | Led2           | PD4      | vida 2                        |
 * | d (EN3,4)      | PD5/OC0B | PWM canal D da placa          |
 * | e (EN1,2)      | PD6/OC0A | PWM canal E da placa          |
 * | Led3           | PD7      | vida 3                        |
 *
 * ### Máquina de estados
 * @dot
 * digraph estados {
 *   rankdir=LR;
 *   node [shape=box, style=rounded, fontname=Helvetica, fontsize=10];
 *   edge [fontname=Helvetica, fontsize=9];
 *   NORMAL     [label="EST_NORMAL\nobedece o controle"];
 *   PENALIDADE [label="EST_PENALIDADE\nmotores e receptor\ndesligados"];
 *   GIRANDO    [label="EST_GIRANDO\ngiro de 180°"];
 *   ELIMINADO  [label="EST_ELIMINADO\n0 vidas, laser off"];
 *   NORMAL     -> PENALIDADE [label="laser detectado\n(vidas > 0)"];
 *   NORMAL     -> ELIMINADO  [label="laser detectado\n(vidas = 0)"];
 *   NORMAL     -> GIRANDO    [label="'G'"];
 *   PENALIDADE -> GIRANDO    [label="após 5 s"];
 *   GIRANDO    -> NORMAL     [label="após TEMPO_GIRO_180_MS"];
 *   GIRANDO    -> PENALIDADE [label="laser detectado\n(vidas > 0)"];
 *   GIRANDO    -> ELIMINADO  [label="laser detectado\n(vidas = 0)"];
 *   ELIMINADO  -> NORMAL     [label="'R'"];
 * }
 * @enddot
 *
 * O comando 'R' leva a #EST_NORMAL a partir de qualquer estado.
 *
 * @note    Usa somente a avr-libc (headers fornecidos com o toolchain
 *          AVR da Microchip): `avr/io.h`, `avr/interrupt.h`,
 *          `util/atomic.h` e `stdint.h`. Nenhuma biblioteca de terceiros.
 *
 * @author  Joyce Cristine Nogueira (RA 243285)
 * @author  Leticia Vicente Marques (RA 244619)
 * @author  Vitória Regina Rios de Souza (RA 240594)
 * @date    2026
 * @version 1.0
 */

#ifndef F_CPU
/** Frequência do cristal (16 MHz). */
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <stdint.h>

/* ======================================================================
 *  CONFIGURACAO - AJUSTE AQUI (nao precisa mexer no resto do codigo)
 * ====================================================================== */

/**
 * @defgroup config Configuração
 * @brief    Parâmetros ajustáveis do robô (motores, tempos e LDR).
 *
 * Ajuste apenas estes valores para calibrar o robô; o resto do código
 * não precisa ser alterado.
 * @{
 */

/** 1 = o motor ESQUERDO está ligado no borne "Motor D" da placa e o
 *  DIREITO no borne "Motor E" (motores trocados em relação ao esquemático). */
#define TROCAR_MOTORES        1
/** 1 = o motor esquerdo gira ao contrário (inverte o sentido dele). */
#define INVERTER_MOTOR_ESQ    0
/** 1 = o motor direito gira ao contrário (inverte o sentido dele). */
#define INVERTER_MOTOR_DIR    0

#define VEL_FRENTE            200   /**< PWM 0-255 para frente/trás       */
#define VEL_CURVA             170   /**< PWM 0-255 para virar (D/E)       */
#define VEL_GIRO_180          200   /**< PWM 0-255 durante o giro de 180° */
#define TEMPO_GIRO_180_MS     650   /**< calibrar no chão até dar 180°    */

#define TEMPO_PENALIDADE_MS   5000  /**< motores e receptor desligados após um acerto (ms) */

#define LDR_MARGEM            150   /**< quanto acima da luz ambiente conta como laser (0-1023) */
#define LDR_CONFIRMACOES      3     /**< leituras seguidas acima da margem para confirmar acerto */
#define LDR_PERIODO_MS        5     /**< intervalo entre leituras do LDR (ms) */

/** 1 = para os motores quando o pino State do HC-05 indicar desconectado.
 *  Deixe 0 se o seu módulo não tiver o State funcionando. */
#define USAR_PINO_STATE       0

/** @} */

/* ======================================================================
 *  Pinos
 * ====================================================================== */

/**
 * @defgroup pinos Pinos
 * @brief    Atribuição dos pinos do ATmega328P (ver esquemático).
 * @{
 */
#define LASER_PIN   PB0     /**< base do TIP41 (via 1k) que aciona o laser */
#define LED1_PIN    PB1     /**< LED de vida 1 (PORTB) */
#define LED2_PIN    PD4     /**< LED de vida 2 (PORTD) */
#define LED3_PIN    PD7     /**< LED de vida 3 (PORTD) */

#define DIANT_D     PB2     /**< L293D 4A — sentido "frente" do canal D */
#define TRAS_D      PB3     /**< L293D 3A — sentido "trás" do canal D   */
#define DIANT_E     PB4     /**< L293D 2A — sentido "frente" do canal E */
#define TRAS_E      PB5     /**< L293D 1A — sentido "trás" do canal E   */

#define STATE_PIN   PD2     /**< pino State do HC-05 (alto = conectado) */

#define UBRR_9600   207     /**< 16 MHz, U2X=1 -> 9615 bps (0,2% de erro) */
/** @} */

/* ======================================================================
 *  Estado global
 * ====================================================================== */

/**
 * @defgroup jogo Lógica do jogo
 * @brief    Máquina de estados, vidas, penalidade e giro de 180°.
 * @{
 */

/** Estados da máquina principal. */
typedef enum {
    EST_NORMAL = 0,   /**< obedece o controle                          */
    EST_PENALIDADE,   /**< atingido: motores e receptor desligados 5 s */
    EST_GIRANDO,      /**< executando giro de 180°                     */
    EST_ELIMINADO     /**< 0 vidas: parado até receber 'R'             */
} estado_t;

static volatile uint32_t g_ms = 0;              /**< contador de ms (Timer2)        */
static volatile uint8_t  g_vidas = 3;           /**< vidas restantes                */
static volatile char     g_cmd_mov = 'P';       /**< último comando de movimento    */
static volatile uint8_t  g_flag_reset = 0;      /**< 'R' recebido                   */
static volatile uint8_t  g_flag_giro = 0;       /**< 'G' recebido                   */
static volatile uint8_t  g_flag_status = 0;     /**< '?' recebido                   */
static volatile uint8_t  g_laser_hab = 1;       /**< laser habilitado no Timer1     */

static estado_t  g_estado = EST_NORMAL;         /**< estado atual da máquina        */
static uint8_t   g_receptor_ativo = 1;          /**< 1 = LDR sendo monitorado       */
static uint32_t  g_t_estado = 0;                /**< instante (ms) de entrada no estado */

/** @} */

/**
 * @defgroup ldr Receptor LDR
 * @brief    Leitura do ADC e detecção do laser adversário.
 * @{
 */
static uint16_t  g_ldr_base = 0;        /**< luz ambiente (média lenta)       */
static uint16_t  g_ldr_ultimo = 0;      /**< última leitura                   */
static uint32_t  g_ldr_acc = 0;         /**< acumulador da média (base * 32)  */
static uint8_t   g_ldr_conta = 0;       /**< leituras seguidas acima da margem */
static uint8_t   g_ldr_div = 0;         /**< divisor para atualizar a base    */
/** @} */

/* ======================================================================
 *  Tempo
 * ====================================================================== */

/**
 * @defgroup tempo Base de tempo
 * @brief    Timer2 gerando um tick de 1 ms.
 * @{
 */

/**
 * @brief Configura o Timer2 em CTC a 1 kHz (16 MHz / 64 / 250).
 *
 * OC2A (PB3) fica desconectado, pois PB3 é usado pelo L293D.
 */
static void timer2_init(void)
{
    TCCR2A = (1 << WGM21);          /* CTC, OC2A (PB3) desconectado */
    TCCR2B = (1 << CS22);           /* prescaler 64 */
    OCR2A  = 249;
    TIMSK2 = (1 << OCIE2A);
}

/** @brief Interrupção do Timer2: incrementa o contador de milissegundos. */
ISR(TIMER2_COMPA_vect)
{
    g_ms++;
}

/**
 * @brief  Lê o contador de milissegundos.
 * @return Milissegundos desde o reset (leitura atômica de 32 bits).
 */
static uint32_t millis(void)
{
    uint32_t t;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t = g_ms; }
    return t;
}

/**
 * @brief Espera ativa baseada no Timer2.
 * @param ms Tempo de espera em milissegundos.
 * @warning Exige interrupções habilitadas (`sei()`).
 */
static void espera_ms(uint16_t ms)
{
    uint32_t t0 = millis();
    while ((millis() - t0) < ms) { }
}

/** @} */

/* ======================================================================
 *  Laser - Timer1, 1 s ligado / 1 s desligado
 * ====================================================================== */

/**
 * @defgroup laser Laser
 * @brief    "Arma" laser controlada pelo Timer1: 1 s ligado / 1 s desligado.
 * @{
 */

/**
 * @brief Configura o Timer1 em CTC: 16 MHz / 256 / 62500 = 1 Hz.
 *
 * OC1A/OC1B ficam desconectados (PB1 e PB2 são usados por LED1 e L293D);
 * o pino do laser é alternado por software na interrupção.
 */
static void timer1_init(void)
{
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS12);   /* CTC, prescaler 256 */
    OCR1A  = 62499;
    TIMSK1 = (1 << OCIE1A);
}

/**
 * @brief Interrupção do Timer1 (1 Hz): alterna o laser a cada 1 s.
 *
 * Se o laser estiver desabilitado (robô eliminado), mantém o pino em 0.
 */
ISR(TIMER1_COMPA_vect)
{
    if (g_laser_hab) {
        PORTB ^= (1 << LASER_PIN);          /* alterna a cada 1 s */
    } else {
        PORTB &= ~(1 << LASER_PIN);
    }
}

/**
 * @brief Habilita/desabilita o pisca do laser.
 * @param on 1 = laser pisca normalmente; 0 = laser desligado.
 */
static void laser_habilitar(uint8_t on)
{
    g_laser_hab = on;
    if (!on) PORTB &= ~(1 << LASER_PIN);
}

/** @} */

/* ======================================================================
 *  LEDs de vida
 * ====================================================================== */

/**
 * @defgroup leds LEDs de vida
 * @brief    Três LEDs, um por vida restante.
 * @{
 */

/**
 * @brief Acende um LED para cada vida restante.
 * @param vidas Número de vidas (0 a 3).
 */
static void leds_atualizar(uint8_t vidas)
{
    if (vidas >= 1) PORTB |= (1 << LED1_PIN); else PORTB &= ~(1 << LED1_PIN);
    if (vidas >= 2) PORTD |= (1 << LED2_PIN); else PORTD &= ~(1 << LED2_PIN);
    if (vidas >= 3) PORTD |= (1 << LED3_PIN); else PORTD &= ~(1 << LED3_PIN);
}

/** @} */

/* ======================================================================
 *  Motores - L293D, PWM no Timer0
 * ====================================================================== */

/**
 * @defgroup motores Motores
 * @brief    Ponte H L293D com velocidade por PWM (Timer0).
 *
 * Cada canal do L293D recebe dois sinais de sentido (Dianteiro/Traseiro)
 * e um sinal de habilitação (EN) com PWM. Velocidades são passadas como
 * inteiros com sinal: positivo = frente, negativo = trás, 0 = parado.
 * @{
 */

/** @brief Configura o Timer0 em Fast PWM 8 bits, prescaler 64 (~976 Hz). */
static void timer0_init(void)
{
    TCCR0A = (1 << WGM01) | (1 << WGM00);
    TCCR0B = (1 << CS01) | (1 << CS00);
    OCR0A = 0;
    OCR0B = 0;
}

/**
 * @brief PWM do canal "E" da placa (EN1,2 / PD6 / OC0A).
 * @param duty Ciclo de trabalho 0-255. 0 desconecta o OC0A e força o pino
 *             em nível baixo (em Fast PWM, OCR=0 ainda gera um pulso curto).
 */
static void pwm_canal_e(uint8_t duty)
{
    if (duty == 0) {
        TCCR0A &= ~((1 << COM0A1) | (1 << COM0A0));
        PORTD  &= ~(1 << PD6);
    } else {
        OCR0A   = duty;
        TCCR0A |= (1 << COM0A1);
    }
}

/**
 * @brief PWM do canal "D" da placa (EN3,4 / PD5 / OC0B).
 * @param duty Ciclo de trabalho 0-255. 0 desconecta o OC0B e força o pino
 *             em nível baixo.
 */
static void pwm_canal_d(uint8_t duty)
{
    if (duty == 0) {
        TCCR0A &= ~((1 << COM0B1) | (1 << COM0B0));
        PORTD  &= ~(1 << PD5);
    } else {
        OCR0B   = duty;
        TCCR0A |= (1 << COM0B1);
    }
}

/**
 * @brief  Converte uma velocidade com sinal em duty de PWM.
 * @param  v Velocidade (-32768..32767).
 * @return Valor absoluto de @p v limitado a 0-255.
 */
static uint8_t limita(int16_t v)
{
    if (v < 0) v = -v;
    if (v > 255) v = 255;
    return (uint8_t)v;
}

/**
 * @brief Aciona o canal "E" da placa (bornes MotorE1/MotorE2).
 * @param v Velocidade: > 0 frente, < 0 trás, 0 parado.
 */
static void canal_e(int16_t v)
{
    if (v > 0)      { PORTB |=  (1 << DIANT_E); PORTB &= ~(1 << TRAS_E); }
    else if (v < 0) { PORTB &= ~(1 << DIANT_E); PORTB |=  (1 << TRAS_E); }
    else            { PORTB &= ~((1 << DIANT_E) | (1 << TRAS_E)); }
    pwm_canal_e(limita(v));
}

/**
 * @brief Aciona o canal "D" da placa (bornes MotorD1/MotorD2).
 * @param v Velocidade: > 0 frente, < 0 trás, 0 parado.
 */
static void canal_d(int16_t v)
{
    if (v > 0)      { PORTB |=  (1 << DIANT_D); PORTB &= ~(1 << TRAS_D); }
    else if (v < 0) { PORTB &= ~(1 << DIANT_D); PORTB |=  (1 << TRAS_D); }
    else            { PORTB &= ~((1 << DIANT_D) | (1 << TRAS_D)); }
    pwm_canal_d(limita(v));
}

/**
 * @brief Comanda os motores pelo lado FÍSICO do robô.
 *
 * Aplica as opções #TROCAR_MOTORES, #INVERTER_MOTOR_ESQ e
 * #INVERTER_MOTOR_DIR, de modo que o resto do código só pense em
 * "esquerdo" e "direito".
 *
 * @param esq Velocidade do motor esquerdo (-255..255).
 * @param dir Velocidade do motor direito  (-255..255).
 */
static void motores(int16_t esq, int16_t dir)
{
#if INVERTER_MOTOR_ESQ
    esq = -esq;
#endif
#if INVERTER_MOTOR_DIR
    dir = -dir;
#endif
#if TROCAR_MOTORES
    canal_d(esq);
    canal_e(dir);
#else
    canal_e(esq);
    canal_d(dir);
#endif
}

/**
 * @brief Traduz o comando de movimento do controle em velocidades.
 * @param c Comando: 'F', 'T', 'D', 'E'; qualquer outro valor para o robô.
 */
static void aplicar_comando(char c)
{
    switch (c) {
        case 'F': motores( VEL_FRENTE,  VEL_FRENTE); break;
        case 'T': motores(-VEL_FRENTE, -VEL_FRENTE); break;
        case 'D': motores( VEL_CURVA,  -VEL_CURVA);  break;
        case 'E': motores(-VEL_CURVA,   VEL_CURVA);  break;
        default:  motores(0, 0);                     break;
    }
}

/** @} */

/* ======================================================================
 *  ADC / LDR
 * ====================================================================== */

/**
 * @addtogroup ldr
 * @{
 */

/**
 * @brief Configura o ADC: referência AVCC (AREF com capacitor),
 *        prescaler 128 (125 kHz), canal ADC0. Desliga o buffer digital de PC0.
 */
static void adc_init(void)
{
    ADMUX  = (1 << REFS0);                 /* AVCC, canal ADC0 */
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    DIDR0  = (1 << ADC0D);
}

/**
 * @brief  Faz uma conversão única no canal selecionado (bloqueante, ~104 µs).
 * @return Valor de 10 bits (0-1023).
 */
static uint16_t adc_ler(void)
{
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC)) { }
    return ADC;
}

/**
 * @brief Mede a luz ambiente na partida (média de 32 leituras).
 *
 * Inicializa #g_ldr_base e o acumulador da média móvel.
 */
static void ldr_calibrar(void)
{
    uint32_t soma = 0;
    for (uint8_t i = 0; i < 32; i++) {
        soma += adc_ler();
        espera_ms(2);
    }
    g_ldr_base = (uint16_t)(soma / 32);
    g_ldr_acc  = (uint32_t)g_ldr_base * 32;
}

/**
 * @brief Lê o LDR e decide se houve acerto do laser.
 *
 * Conta como acerto quando a leitura fica #LDR_CONFIRMACOES vezes seguidas
 * acima de (luz ambiente + #LDR_MARGEM). A luz ambiente acompanha
 * lentamente mudanças de iluminação (média móvel de 32 amostras, atualizada
 * a cada ~100 ms), mas nunca "aprende" o laser, pois só leituras abaixo de
 * base + margem/2 entram na média.
 *
 * @return 1 se detectou laser, 0 caso contrário.
 */
static uint8_t ldr_detectou(void)
{
    uint16_t v = adc_ler();
    g_ldr_ultimo = v;

    if (v > g_ldr_base + LDR_MARGEM) {
        if (++g_ldr_conta >= LDR_CONFIRMACOES) {
            g_ldr_conta = 0;
            return 1;
        }
        return 0;
    }

    g_ldr_conta = 0;

    /* atualiza a base a cada ~100 ms, so com leituras "normais" */
    if (v < g_ldr_base + LDR_MARGEM / 2) {
        if (++g_ldr_div >= 20) {
            g_ldr_div = 0;
            g_ldr_acc = g_ldr_acc - (g_ldr_acc / 32) + v;
            g_ldr_base = (uint16_t)(g_ldr_acc / 32);
        }
    }
    return 0;
}

/** @} */

/* ======================================================================
 *  USART / Bluetooth
 * ====================================================================== */

/**
 * @defgroup uart USART / Bluetooth
 * @brief    Comunicação com o HC-05 a 9600 bps 8N1.
 * @{
 */

/** @brief Configura a USART0: 9600 bps (U2X), 8N1, TX, RX e interrupção de RX. */
static void uart_init(void)
{
    UCSR0A = (1 << U2X0);
    UBRR0  = UBRR_9600;
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);            /* 8N1 */
    UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);
}

/**
 * @brief Envia um caractere (bloqueante).
 * @param c Caractere a enviar.
 */
static void uart_tx(char c)
{
    while (!(UCSR0A & (1 << UDRE0))) { }
    UDR0 = c;
}

/**
 * @brief Envia uma string terminada em '\\0'.
 * @param s String a enviar.
 */
static void uart_str(const char *s)
{
    while (*s) uart_tx(*s++);
}

/**
 * @brief Envia um número sem sinal em decimal.
 * @param n Número (0-65535).
 */
static void uart_num(uint16_t n)
{
    char buf[6];
    uint8_t i = 0;
    do { buf[i++] = (char)('0' + (n % 10)); n /= 10; } while (n);
    while (i) uart_tx(buf[--i]);
}

/**
 * @brief Interrupção de recepção da USART: trata os comandos do ESP32.
 *
 * - Comandos de movimento ('F', 'T', 'D', 'E', 'P') só atualizam
 *   #g_cmd_mov; o laço principal aplica.
 * - O 'R' (reiniciar vidas) é atendido aqui mesmo, por interrupção:
 *   restaura as 3 vidas, acende os LEDs e sinaliza o laço principal.
 * - 'G' e '?' apenas levantam flags.
 * - Letras minúsculas são aceitas; '\\r', '\\n' e outros bytes são ignorados.
 */
ISR(USART_RX_vect)
{
    char c = (char)UDR0;
    if (c >= 'a' && c <= 'z') c -= 32;

    switch (c) {
        case 'F': case 'T': case 'D': case 'E': case 'P':
            g_cmd_mov = c;
            break;
        case 'R':
            g_vidas = 3;
            leds_atualizar(3);
            g_flag_reset = 1;
            break;
        case 'G':
            g_flag_giro = 1;
            break;
        case '?':
            g_flag_status = 1;
            break;
        default:
            break;       /* ignora \r, \n e lixo */
    }
}

/** @} */

/* ======================================================================
 *  Logica do jogo
 * ====================================================================== */

/**
 * @addtogroup jogo
 * @{
 */

/**
 * @brief Inicia o giro de 180° no próprio eixo.
 * @param agora Tempo atual em ms (marca o início do giro).
 */
static void iniciar_giro(uint32_t agora)
{
    motores(VEL_GIRO_180, -VEL_GIRO_180);    /* gira no proprio eixo */
    g_estado   = EST_GIRANDO;
    g_t_estado = agora;
}

/**
 * @brief Trata um acerto do laser adversário.
 *
 * Tira uma vida, apaga o LED correspondente, para os motores e desliga o
 * receptor. Com 0 vidas o robô vai para #EST_ELIMINADO e o laser é
 * desligado; caso contrário entra em #EST_PENALIDADE por
 * #TEMPO_PENALIDADE_MS.
 *
 * @param agora Tempo atual em ms.
 */
static void tratar_acerto(uint32_t agora)
{
    uint8_t vidas;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (g_vidas > 0) g_vidas--;
        vidas = g_vidas;
        leds_atualizar(vidas);
    }

    motores(0, 0);
    g_receptor_ativo = 0;

    if (vidas == 0) {
        g_estado = EST_ELIMINADO;
        laser_habilitar(0);
    } else {
        g_estado   = EST_PENALIDADE;
        g_t_estado = agora;
    }
}

/**
 * @brief Envia o status pela USART.
 *
 * Formato: `V=<vidas> LDR=<leitura> BASE=<luz ambiente> EST=<estado>\r\n`
 */
static void enviar_status(void)
{
    uart_str("V=");     uart_num(g_vidas);
    uart_str(" LDR=");  uart_num(g_ldr_ultimo);
    uart_str(" BASE="); uart_num(g_ldr_base);
    uart_str(" EST=");  uart_num((uint16_t)g_estado);
    uart_str("\r\n");
}

/** @} */

/**
 * @brief Configura a direção e o nível inicial dos GPIOs.
 *
 * Laser, LEDs, sinais de sentido e EN do L293D como saída (motores e laser
 * desligados); State do HC-05 e LDR como entrada.
 */
static void gpio_init(void)
{
    DDRB |= (1 << LASER_PIN) | (1 << LED1_PIN) |
            (1 << DIANT_D) | (1 << TRAS_D) | (1 << DIANT_E) | (1 << TRAS_E);
    DDRD |= (1 << LED2_PIN) | (1 << LED3_PIN) | (1 << PD5) | (1 << PD6);
    DDRD &= ~(1 << STATE_PIN);        /* State do HC-05: entrada */
    DDRC &= ~(1 << PC0);              /* LDR: entrada analogica  */

    PORTB &= ~((1 << LASER_PIN) | (1 << DIANT_D) | (1 << TRAS_D) |
               (1 << DIANT_E) | (1 << TRAS_E));
    PORTD &= ~((1 << PD5) | (1 << PD6));
}

/* ======================================================================
 *  main
 * ====================================================================== */

/**
 * @brief Ponto de entrada do firmware.
 *
 * Inicializa os periféricos, calibra a luz ambiente do LDR e entra no laço
 * principal, que a cada volta:
 *  1. trata as flags vindas da USART ('R', '?', 'G');
 *  2. lê o LDR a cada #LDR_PERIODO_MS (se o receptor estiver ativo);
 *  3. executa a máquina de estados (#estado_t).
 *
 * @return Nunca retorna.
 */
int main(void)
{
    gpio_init();
    timer0_init();
    timer1_init();
    timer2_init();
    adc_init();
    uart_init();

    motores(0, 0);
    leds_atualizar(3);
    sei();

    espera_ms(200);            /* deixa a alimentacao/LDR estabilizarem */
    ldr_calibrar();

    uint32_t t_ldr = millis();

    for (;;) {
        uint32_t agora = millis();

        /* ---- 'R': reiniciar (LEDs ja foram acesos na ISR) ---- */
        if (g_flag_reset) {
            g_flag_reset = 0;
            g_estado = EST_NORMAL;
            g_receptor_ativo = 1;
            g_ldr_conta = 0;
            laser_habilitar(1);
        }

        /* ---- '?': status ---- */
        if (g_flag_status) {
            g_flag_status = 0;
            enviar_status();
        }

        /* ---- 'G': giro de 180 (so quando livre) ---- */
        if (g_flag_giro) {
            g_flag_giro = 0;
            if (g_estado == EST_NORMAL) iniciar_giro(agora);
        }

        /* ---- receptor LDR ---- */
        if ((agora - t_ldr) >= LDR_PERIODO_MS) {
            t_ldr = agora;
            if (g_receptor_ativo && g_estado != EST_ELIMINADO) {
                if (ldr_detectou()) tratar_acerto(agora);
            }
        }

        /* ---- maquina de estados ---- */
        switch (g_estado) {
            case EST_NORMAL:
#if USAR_PINO_STATE
                if (!(PIND & (1 << STATE_PIN))) { motores(0, 0); break; }
#endif
                aplicar_comando(g_cmd_mov);
                break;

            case EST_PENALIDADE:
                if ((agora - g_t_estado) >= TEMPO_PENALIDADE_MS) {
                    g_receptor_ativo = 1;   /* receptor volta apos 5 s */
                    g_ldr_conta = 0;
                    iniciar_giro(agora);    /* e gira 180 graus        */
                }
                break;

            case EST_GIRANDO:
                if ((agora - g_t_estado) >= TEMPO_GIRO_180_MS) {
                    motores(0, 0);
                    g_estado = EST_NORMAL;  /* devolve o controle */
                }
                break;

            case EST_ELIMINADO:
            default:
                motores(0, 0);
                break;
        }
    }
}
