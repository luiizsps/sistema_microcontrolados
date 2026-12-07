// ACEPIC PRO V3.0 - PIC18F4550 @ 8 MHz
// Contador de produtos: 10 modelos (contadores independentes), sensor ultrassonico HC-SR04,
// teclado matricial 4x4 (teclas 1, 2, 3 e #), buzzer e 4 displays de 7 segmentos.
//
//  Tecla 1 = +1 no modelo atual      Tecla 2 = -1 no modelo atual
//  Tecla 3 = zera o modelo atual     Tecla # = proximo modelo (0..9, volta ao 0)
//  O HC-SR04 conta +1 no modelo atual a cada objeto que passa por ele.
//  BEEP a cada produto contado (pelo sensor ou pela tecla 1).
//
// AO LIGAR: toca uma musiquinha enquanto mostra "1234" (autoteste: DISP1 = 1, DISP2 = 2, ...).
//
// DEPOIS (da esquerda para a direita):
//
//        DISP1    DISP2    DISP3    DISP4
//        [ C ]    [ D ]    [ U. ]   [ M ]        ex.: "051.3" = contagem 51, modelo 3
//       centena  dezena   unidade   modelo
//
//   Contagem de 000 a 999 por modelo. Modelos de 0 a 9 (10 modelos).
//   O ponto do DISP3 separa a contagem do modelo.
//   O ponto do DISP4 acende quando ha objeto na frente do sensor.
//
// Ligacoes:
//   Displays: segmentos A..G,DP = RD0..RD7
//             catodos DISP1 = RE0 , DISP2 = RE1 , DISP3 = RE2 , DISP4 = RA5   (DIP2 chaves 1 a 4 ON)
//   Teclado : linhas RB0..RB3 (saida) , colunas RB4..RB7 (entrada com pull-up)
//   HC-SR04 : TRIG = RA2 (saida) , ECHO = RA3 (entrada) , VCC = +5V , GND = GND
//   Buzzer  : RC1 (DIP2 chave 5 ON) , som gerado pelo PWM do modulo CCP2 + Timer2
//
// ATENCAO: DIP2 chave 6 (aquecimento) usa o RC1 e precisa ficar em OFF.
//          Retire o LCD e os jumpers dos LEDs (dividem o PORTD e o PORTB).
#include <xc.h>

// Clock = 8 MHz: CONFIG lido da placa em 26/11/2026 (HS sem PLL, CPUDIV /1).
#define _XTAL_FREQ 8000000UL

// ---------------- ajustes ----------------
#define NUM_MODELOS   10
#define DIST_OBJ_CM   20                // objeto "presente" se distancia <= 20 cm
#define DIST_HIST_CM  3                 // histerese: so "libera" acima de 23 cm
#define CONFIRMA      2                 // leituras seguidas para validar entrada/saida
#define CONT_MAX      999
#define TOM_BIP       3136              // frequencia do beep em Hz (quanto maior, mais agudo)
#define BIP_MS        120               // duracao do beep em milissegundos

// Nivel do pino que ACENDE o digito. 1 = o pino aciona um transistor (o digito liga em nivel alto).
// Se no autoteste os digitos aparecerem embaralhados/sobrepostos, troque para 0.
#define DIGITO_ATIVO     1
#define DIGITO_INATIVO   (!DIGITO_ATIVO)

// Se o autoteste aparecer como "4321" em vez de "1234", troque para 1.
#define ORDEM_INVERTIDA  0

// ---------------- pinos ----------------
#define CAT_DISP1  LATE0
#define CAT_DISP2  LATE1
#define CAT_DISP3  LATE2
#define CAT_DISP4  LATA5
#define TRIG       LATA2
#define ECHO       PORTAbits.RA3
#define BUZZER     LATC1

// Timer1 com prescaler 1:8 -> cada tick = 8 / Fcy segundos
#define FCY_MHZ        (_XTAL_FREQ / 4000000UL)         // 2 para 8 MHz
#define TICKS_ECHO_MAX ((30000UL * FCY_MHZ) / 8)        // 30 ms (sem objeto)
#define TICKS_ECHO_INI ((5000UL  * FCY_MHZ) / 8)        // espera de 5 ms pelo inicio do eco
#define SEM_ECO        0xFFFF

// Timer0 (16 bits, sem prescaler): interrupcao a cada 2,5 ms -> cada digito a 100 Hz
#define T0_RELOAD      (65536UL - ((_XTAL_FREQ / 4UL) / 400UL))

// ---------------- displays ----------------
static const unsigned char SEG[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F   // 0..9 (A=bit0 ... G=bit6, DP=bit7)
};
#define SEG_PONTO 0x80

static volatile unsigned char tela[4];      // posicao 0 = digito mais a ESQUERDA
static unsigned char posicao;

static void apaga_digitos(void)
{
    CAT_DISP1 = DIGITO_INATIVO;  CAT_DISP2 = DIGITO_INATIVO;
    CAT_DISP3 = DIGITO_INATIVO;  CAT_DISP4 = DIGITO_INATIVO;
}

void __interrupt(high_priority) isr(void)
{
    if (INTCONbits.TMR0IF) {
        INTCONbits.TMR0IF = 0;
        TMR0H = (unsigned char)(T0_RELOAD >> 8);
        TMR0L = (unsigned char)(T0_RELOAD & 0xFF);

        apaga_digitos();                                    // 1) apaga o digito anterior
        LATD = 0;
        __delay_us(20);                                     // 2) espera o transistor desligar (sem "fantasma")
        LATD = tela[posicao];                               // 3) coloca os segmentos do proximo digito

#if ORDEM_INVERTIDA
        unsigned char d = (unsigned char)(3 - posicao);
#else
        unsigned char d = posicao;
#endif
        switch (d) {                                        // 4) acende somente esse digito
            case 0:  CAT_DISP1 = DIGITO_ATIVO; break;
            case 1:  CAT_DISP2 = DIGITO_ATIVO; break;
            case 2:  CAT_DISP3 = DIGITO_ATIVO; break;
            default: CAT_DISP4 = DIGITO_ATIVO; break;
        }
        posicao = (unsigned char)((posicao + 1) & 3);
    }
}

// ---------------- teclado 4x4 ----------------
static const char TECLAS[4][4] = {      // [linha RB0..RB3][coluna RB4..RB7]
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'*', '0', '#', 'D'}
};

static char le_tecla(void)               // 0 = nenhuma tecla
{
    char achou = 0;
    for (unsigned char l = 0; l < 4 && !achou; l++) {
        LATB = (unsigned char)(0x0F & ~(1u << l));      // so a linha l em nivel baixo
        __delay_us(30);
        unsigned char col = (unsigned char)(PORTB >> 4) & 0x0F;
        if (col != 0x0F)
            for (unsigned char c = 0; c < 4; c++)
                if (!(col & (1u << c))) { achou = TECLAS[l][c]; break; }
    }
    LATB = 0x0F;
    return achou;
}

// ---------------- HC-SR04 ----------------
static unsigned int mede_cm(void)         // distancia em cm, ou SEM_ECO
{
    TRIG = 1; __delay_us(12); TRIG = 0;

    TMR1H = 0; TMR1L = 0;
    while (!ECHO) if (TMR1 > TICKS_ECHO_INI) return SEM_ECO;      // eco nao comecou

    TMR1H = 0; TMR1L = 0;
    while (ECHO) if (TMR1 > TICKS_ECHO_MAX) return SEM_ECO;        // sem objeto no alcance

    unsigned long us = ((unsigned long)TMR1 * 8UL) / FCY_MHZ;      // largura do eco em us
    return (unsigned int)(us / 58UL);                              // cm
}

// ---------------- buzzer ----------------
// O PWM do CCP2 (pino RC1) gera o som por hardware: ele nao e interrompido pelos displays.
// Com Timer2 em 1:16, a frequencia e Fosc / (64 x (PR2 + 1)).
static void espera_ms(unsigned int ms)
{
    while (ms--) __delay_ms(1);
}

static void nota(unsigned int freq, unsigned int ms)     // freq = 0 -> pausa
{
    if (freq) {
        PR2 = (unsigned char)(_XTAL_FREQ / (64UL * freq) - 1UL);
        unsigned int meio = ((unsigned int)PR2 + 1u) * 2u;          // ciclo de trabalho de 50%
        CCPR2L  = (unsigned char)(meio >> 2);
        CCP2CON = (unsigned char)(0x0C | ((meio & 3u) << 4));       // modo PWM
        TMR2 = 0;
        T2CON = 0x06;                                               // Timer2 ligado, 1:16
    }
    espera_ms(ms);
    CCP2CON = 0;                                                    // desliga o PWM
    BUZZER = 0;
}

static void bip(void)
{
    nota(TOM_BIP, BIP_MS);
}

// musiquinha de abertura: {frequencia em Hz, duracao em ms}
static const unsigned int MUSICA[][2] = {
    {1047, 120}, {1319, 120}, {1568, 120}, {2093, 220}, {0,  80},
    {1760, 120}, {2093, 120}, {2637, 140}, {0,  60},
    {2093, 120}, {2637, 120}, {3136, 380}
};

static void musica(void)
{
    for (unsigned char i = 0; i < sizeof(MUSICA) / sizeof(MUSICA[0]); i++) {
        nota(MUSICA[i][0], MUSICA[i][1]);
        espera_ms(25);                                              // separa as notas
    }
}

// ---------------- programa ----------------
void main(void)
{
    ADCON1 = 0x0F;  CMCON = 0x07;  SPPCON = 0;

    // perifericos
    BUZZER = 0; TRISC1 = 0;              // buzzer em silencio
    LATC2 = 0;  TRISC2 = 0;              // ventilador/PWM OFF

    // displays
    LATD = 0;  TRISD = 0;
    apaga_digitos();
    TRISE0 = 0; TRISE1 = 0; TRISE2 = 0; TRISA5 = 0;

    // teclado: RB0..RB3 saida (linhas), RB4..RB7 entrada com pull-up (colunas)
    LATB = 0x0F;  TRISB = 0xF0;
    INTCON2bits.RBPU = 0;

    // HC-SR04
    TRIG = 0; TRISA2 = 0;                // TRIG saida
    TRISA3 = 1;                          // ECHO entrada

    T1CON = 0xB1;                        // Timer1: 16 bits, prescaler 1:8, clock interno, ligado

    // autoteste: "1234"
    tela[0] = SEG[1];  tela[1] = SEG[2];  tela[2] = SEG[3];  tela[3] = SEG[4];

    // Timer0: 16 bits, clock interno, sem prescaler, com interrupcao
    T0CON = 0x88;
    TMR0H = (unsigned char)(T0_RELOAD >> 8);
    TMR0L = (unsigned char)(T0_RELOAD & 0xFF);
    INTCONbits.TMR0IF = 0;
    INTCONbits.TMR0IE = 1;
    INTCONbits.GIE = 1;

    musica();                            // abertura (os displays mostram 1234)
    espera_ms(600);                      // pequena pausa antes de comecar a contar

    unsigned int cont[NUM_MODELOS] = {0};
    unsigned char atual = 0;
    unsigned char presente = 0, conf = 0;
    unsigned char ciclo = 0, tecla_cont = 0, tecla_tratada = 0;
    char tecla_lida = 0;
    unsigned char atualiza = 1;
    unsigned char contou = 0;            // 1 = um produto foi contado, tocar o beep

    for (;;) {
        // ---- teclado (varre a cada 10 ms, confirma com 3 leituras iguais) ----
        char t = le_tecla();
        if (t == tecla_lida) { if (tecla_cont < 255) tecla_cont++; }
        else { tecla_lida = t; tecla_cont = 0; }
        if (tecla_cont == 3) {
            if (tecla_lida != 0 && !tecla_tratada) {
                tecla_tratada = 1;
                switch (tecla_lida) {
                    case '1': if (cont[atual] < CONT_MAX) { cont[atual]++; contou = 1; } break;
                    case '2': if (cont[atual] > 0)        cont[atual]--; break;
                    case '3': cont[atual] = 0; break;
                    case '#': if (++atual >= NUM_MODELOS) atual = 0; break;
                    default: break;
                }
                atualiza = 1;
            }
            if (tecla_lida == 0) tecla_tratada = 0;
        }

        // ---- sensor (a cada ~60 ms) ----
        if (++ciclo >= 6) {
            ciclo = 0;
            unsigned int d = mede_cm();

            unsigned char dentro = (d != SEM_ECO && d <= DIST_OBJ_CM);
            unsigned char fora   = (d == SEM_ECO || d > DIST_OBJ_CM + DIST_HIST_CM);
            if (!presente && dentro) {
                if (++conf >= CONFIRMA) {
                    presente = 1; conf = 0; atualiza = 1;
                    if (cont[atual] < CONT_MAX) { cont[atual]++; contou = 1; }
                }
            } else if (presente && fora) {
                if (++conf >= CONFIRMA) { presente = 0; conf = 0; atualiza = 1; }
            } else {
                conf = 0;
            }
        }

        // ---- displays: DISP1..3 = contagem (centena, dezena, unidade) ; DISP4 = modelo ----
        if (atualiza) {
            atualiza = 0;
            unsigned int c = cont[atual];
            tela[0] = SEG[c / 100];                                        // DISP1: centena
            tela[1] = SEG[(c / 10) % 10];                                  // DISP2: dezena
            tela[2] = SEG[c % 10] | SEG_PONTO;                             // DISP3: unidade + separador
            tela[3] = SEG[atual] | (presente ? SEG_PONTO : 0);             // DISP4: modelo 0..9
        }

        // ---- beep ----
        if (contou) { contou = 0; bip(); }

        __delay_ms(10);
    }
}
