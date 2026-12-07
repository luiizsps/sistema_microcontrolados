// PICGenios (PicSimLab) - PIC18F4550 @ 8 MHz - versao com LCD 16x2
// Contador de produtos: 10 modelos (contadores independentes), sensor ultrassonico HC-SR04,
// teclado matricial (teclas 1, 2, 3 e #) e LCD 16x2.
//
//  Tecla 1 = +1 no modelo atual      Tecla 2 = -1 no modelo atual
//  Tecla 3 = zera o modelo atual     Tecla # = proximo modelo (1..10, volta ao 1)
//  O HC-SR04 conta +1 no modelo atual a cada objeto que passa por ele.
//
// O que aparece no LCD:
//   Linha 1: "Modelo 01/10 [#]"   modelo atual e a ultima tecla pressionada
//   Linha 2: "Qtd 0000 D:123cm"   contagem e distancia ; "*" antes do D = objeto na frente
//
// Ligacoes (PICGenios):
//   LCD      : D0..D7 = RD0..RD7 , EN = RE1 , RS = RE2
//   Teclado  : linhas RD3,RD2,RD1,RD0 (compartilhadas com o LCD) ; colunas RB0,RB1,RB2
//   HC-SR04  : TRIG = RB6 (pino 39) , ECHO = RB7 (pino 40) , VCC = +5V , GND = GND
#include <xc.h>

// ---------------- configuracao do chip (o simulador usa o que vier no .hex) ----------------
#pragma config PLLDIV = 2, CPUDIV = OSC1_PLL2, USBDIV = 2
#pragma config FOSC = HS, FCMEN = OFF, IESO = OFF
#pragma config PWRT = ON, BOR = OFF, BORV = 3, VREGEN = OFF
#pragma config WDT = OFF, WDTPS = 32768
#pragma config CCP2MX = ON, PBADEN = OFF, LPT1OSC = OFF, MCLRE = ON
#pragma config STVREN = ON, LVP = OFF, ICPRT = OFF, XINST = OFF

#define _XTAL_FREQ 8000000UL            // mesmo valor do campo "Clk (Mhz)" do PicSimLab

// ---------------- ajustes ----------------
#define NUM_MODELOS   10
#define DIST_OBJ_CM   20                // objeto "presente" se distancia <= 20 cm
#define DIST_HIST_CM  3                 // histerese: so "libera" acima de 23 cm
#define CONFIRMA      2                 // leituras seguidas para validar entrada/saida
#define CONT_MAX      9999

// ---------------- pinos ----------------
#define EN     LATEbits.LATE1
#define RS     LATEbits.LATE2
#define TRIG   LATBbits.LATB6
#define ECHO   PORTBbits.RB7

// Timer1 com prescaler 1:8 -> cada tick = 8 / Fcy segundos
#define FCY_MHZ        (_XTAL_FREQ / 4000000UL)         // 2 para 8 MHz
#define TICKS_ECHO_MAX ((30000UL * FCY_MHZ) / 8)        // 30 ms (sem objeto)
#define TICKS_ECHO_INI ((5000UL  * FCY_MHZ) / 8)        // espera de 5 ms pelo inicio do eco
#define SEM_ECO        0xFFFF

// ---------------- LCD ----------------
// O LCD le o dado na descida de EN. Com EN em 0, o teclado pode usar o PORTD sem afetar o LCD.
static void lcd_pulso(void) { EN = 1; __delay_us(50); EN = 0; __delay_us(100); }

static void lcd_cmd(unsigned char c)
{
    RS = 0; LATD = c; lcd_pulso();
    if (c <= 0x03) __delay_ms(3);          // limpar / home sao lentos
}

static void lcd_dado(unsigned char d) { RS = 1; LATD = d; lcd_pulso(); }

static void lcd_init(void)
{
    EN = 0; RS = 0;
    __delay_ms(50);
    lcd_cmd(0x38); __delay_ms(5);
    lcd_cmd(0x38); __delay_ms(1);
    lcd_cmd(0x38); __delay_ms(1);
    lcd_cmd(0x38);       // 8 bits, 2 linhas
    lcd_cmd(0x08);       // display off
    lcd_cmd(0x01);       // limpa
    lcd_cmd(0x06);       // cursor anda para a direita
    lcd_cmd(0x0C);       // display on, sem cursor
}

static void lcd_linha(unsigned char linha, const char *buf)   // escreve 16 caracteres
{
    lcd_cmd(linha ? 0xC0 : 0x80);
    for (unsigned char i = 0; i < 16; i++) lcd_dado((unsigned char)buf[i]);
}

static void poe_num(char *dst, unsigned int v, unsigned char digitos)
{
    for (signed char i = (signed char)digitos - 1; i >= 0; i--) { dst[i] = (char)('0' + v % 10); v /= 10; }
}

// ---------------- teclado ----------------
// Linha l em nivel baixo, colunas RB0..RB2 com pull-up (tecla pressionada = 0)
static const unsigned char LINHA[4] = {0x08, 0x04, 0x02, 0x01};     // RD3, RD2, RD1, RD0
static const char TECLAS[4][3] = {
    {'1', '2', '3'},
    {'4', '5', '6'},
    {'7', '8', '9'},
    {'*', '0', '#'}
};

static char le_tecla(void)               // 0 = nenhuma tecla
{
    char achou = 0;

    for (unsigned char l = 0; l < 4 && !achou; l++) {
        LATD = (unsigned char)~LINHA[l];
        __delay_us(500);                 // o simulador precisa de tempo para atualizar as colunas
        unsigned char col = PORTB & 0x07;
        if (col != 0x07)
            for (unsigned char c = 0; c < 3; c++)
                if (!(col & (1u << c))) { achou = TECLAS[l][c]; break; }
    }
    LATD = 0xFF;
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

// ---------------- programa ----------------
void main(void)
{
    ADCON1 = 0x0F;  CMCON = 0x07;  SPPCON = 0;

    // displays de 7 segmentos apagados (RA2..RA5 em 0)
    LATA = 0x00;  TRISA = 0xC3;

    // reles, buzzer e ventilador desligados
    LATC = 0x00;  TRISCbits.TRISC0 = 0; TRISCbits.TRISC1 = 0; TRISCbits.TRISC2 = 0;

    // LCD
    LATE = 0x00;  TRISE &= (unsigned char)~0x07;
    LATD = 0x00;  TRISD = 0x00;

    // PORTB: RB0..RB2 colunas do teclado, RB6 TRIG (saida), RB7 ECHO (entrada)
    LATB = 0x00;  TRISB = 0xBF;
    INTCON2bits.RBPU = 0;                // pull-ups do PORTB ligados

    T1CON = 0xB1;                        // Timer1: 16 bits, prescaler 1:8, clock interno, ligado

    lcd_init();

    unsigned int cont[NUM_MODELOS] = {0};
    unsigned char atual = 0;
    char ultima = '-';
    unsigned char presente = 0, conf = 0;
    unsigned int dist = SEM_ECO;
    unsigned char ciclo = 0, tecla_cont = 0, tecla_tratada = 0;
    char tecla_lida = 0;
    unsigned char atualiza = 1;

    char l1[16], l2[16];

    for (;;) {
        // ---- teclado (varre a cada 10 ms, confirma com 3 leituras iguais) ----
        char t = le_tecla();
        if (t == tecla_lida) { if (tecla_cont < 255) tecla_cont++; }
        else { tecla_lida = t; tecla_cont = 0; }
        if (tecla_cont == 3) {
            if (tecla_lida != 0 && !tecla_tratada) {
                tecla_tratada = 1;
                ultima = tecla_lida;
                switch (tecla_lida) {
                    case '1': if (cont[atual] < CONT_MAX) cont[atual]++; break;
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
            if (d != dist) { dist = d; atualiza = 1; }

            unsigned char dentro = (d != SEM_ECO && d <= DIST_OBJ_CM);
            unsigned char fora   = (d == SEM_ECO || d > DIST_OBJ_CM + DIST_HIST_CM);
            if (!presente && dentro) {
                if (++conf >= CONFIRMA) { presente = 1; conf = 0; if (cont[atual] < CONT_MAX) cont[atual]++; atualiza = 1; }
            } else if (presente && fora) {
                if (++conf >= CONFIRMA) { presente = 0; conf = 0; atualiza = 1; }
            } else {
                conf = 0;
            }
        }

        // ---- LCD ----
        if (atualiza) {
            atualiza = 0;
            // "Modelo 01/10 [#]"
            const char *m = "Modelo 00/10 [ ]";
            for (unsigned char i = 0; i < 16; i++) l1[i] = m[i];
            poe_num(&l1[7], (unsigned int)(atual + 1), 2);
            l1[14] = ultima;
            // "Qtd 0000 D:123cm"
            const char *q = "Qtd 0000 D:---cm";
            for (unsigned char i = 0; i < 16; i++) l2[i] = q[i];
            poe_num(&l2[4], cont[atual], 4);
            l2[8] = presente ? '*' : ' ';                   // * = objeto na frente do sensor
            if (dist != SEM_ECO) poe_num(&l2[11], dist > 999 ? 999 : dist, 3);
            lcd_linha(0, l1);
            lcd_linha(1, l2);
        }

        __delay_ms(10);
    }
}
