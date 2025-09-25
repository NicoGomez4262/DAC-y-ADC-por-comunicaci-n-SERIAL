#include "mcc_generated_files/mcc.h"
#include "mcc_generated_files/spi1.h"
#include "mcc_generated_files/uart1.h"
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <ctype.h>

// =====================================================
// Reloj
// =====================================================
#ifndef _XTAL_FREQ
#define _XTAL_FREQ 64000000UL
#endif

// =====================================================
// MAX11666 (ADC) - pines
// =====================================================
#define CS_LATE      LATEbits.LATE1
#define CS_TRIS      TRISEbits.TRISE1
#define CHSEL_LATE   LATEbits.LATE2
#define CHSEL_TRIS   TRISEbits.TRISE2

#define CHANNEL_AIN1  0u
#define CHANNEL_AIN2  1u

// =====================================================
// MCP4822 (DAC) - pines
// =====================================================
#define DAC_CS_LAT     LATEbits.LATE0
#define DAC_CS_TRIS    TRISEbits.TRISE0
#define LDAC_LAT       LATBbits.LATB4
#define LDAC_TRIS      TRISBbits.TRISB4

// =====================================================
// Init ADC
// =====================================================
static inline void MAX11666_GPIO_Init(void){
    CS_TRIS = 0;      CS_LATE = 1;
    CHSEL_TRIS = 0;   CHSEL_LATE = 0;
    ANSELCbits.ANSELC3 = 0; // RC3 SCK1
    ANSELCbits.ANSELC4 = 0; // RC4 SDI1
}

static inline void MAX11666_SelectChannel(uint8_t ch){
    CHSEL_LATE = (ch ? 1 : 0);
    __delay_us(2);
}

static uint16_t MAX11666_ReadChannel(uint8_t ch){
    MAX11666_SelectChannel(ch);
    CS_LATE = 0;
    uint8_t b0 = SPI1_ExchangeByte(0x00);
    uint8_t b1 = SPI1_ExchangeByte(0x00);
    CS_LATE = 1;
    uint16_t raw = ((uint16_t)b0 << 8) | b1;
    raw >>= 2;                 // 14 -> 12 bits
    return (raw & 0x0FFF);     // 0..4095
}

// =====================================================
// Init DAC
// =====================================================
static inline void MCP4822_GPIO_Init(void){
    DAC_CS_TRIS = 0;   DAC_CS_LAT = 1;
    LDAC_TRIS = 0;     LDAC_LAT = 1;
}

static void MCP4822_WriteDAC_ChannelA(uint16_t val){
    val &= 0x0FFF;
    // Canal A, GA=1 (x1), SHDN=1 (habilitado)
    uint8_t highByte = 0b00110000 | ((val >> 8) & 0x0F);
    uint8_t lowByte  = val & 0xFF;

    DAC_CS_LAT = 0;
    SPI1_ExchangeByte(highByte);
    SPI1_ExchangeByte(lowByte);
    DAC_CS_LAT = 1;

    LDAC_LAT = 0; __asm("nop"); LDAC_LAT = 1;
}

static void MCP4822_WriteDAC_ChannelB(uint16_t val){
    val &= 0x0FFF;
    // Canal B, GA=1 (x1), SHDN=1 (habilitado)
    uint8_t highByte = 0b10110000 | ((val >> 8) & 0x0F);
    uint8_t lowByte  = val & 0xFF;

    DAC_CS_LAT = 0;
    SPI1_ExchangeByte(highByte);
    SPI1_ExchangeByte(lowByte);
    DAC_CS_LAT = 1;

    LDAC_LAT = 0; __asm("nop"); LDAC_LAT = 1;
}

// =====================================================
// UART helper
// =====================================================
static void UART1_WriteString(const char *s){
    while(*s){
        UART1_Write(*s++);
    }
}

// =====================================================
// ====== FIR1: el del archivo que compartiste ======
// Orden 12 → NUM_COEFF = 13 (ganancia unitaria)
// =====================================================
#define FIR1_FILTER_ORDER   12
#define FIR1_NUM_COEFF     (FIR1_FILTER_ORDER + 1)

static const float fir1_coef[FIR1_NUM_COEFF] = {
    -0.00390625f, 0.0f, 0.015625f, 0.05859375f, 0.12890625f,
     0.19140625f, 0.21875f, 0.19140625f, 0.12890625f,
     0.05859375f, 0.015625f, 0.0f, -0.00390625f
};

// Estado FIR1
static float   fir1_xbuf[FIR1_NUM_COEFF] = {0.0f};
static uint8_t fir1_idx = 0;

static void fir1_init(void){
    for(uint8_t i=0;i<FIR1_NUM_COEFF;i++) fir1_xbuf[i]=0.0f;
    fir1_idx = 0;
}

static float fir1_process(float x){
    fir1_xbuf[fir1_idx] = x;

    const float *pcoef = fir1_coef;                       // h[0]
    const float *padc  = &fir1_xbuf[fir1_idx];            // x[n]

    float acc = 0.0f;
    for(uint8_t i=0;i<FIR1_NUM_COEFF;i++){
        acc += (*pcoef++) * (*padc);
        if(padc == fir1_xbuf) padc = &fir1_xbuf[FIR1_NUM_COEFF-1];
        else                  padc--;
    }

    if(++fir1_idx >= FIR1_NUM_COEFF) fir1_idx = 0;
    return acc;
}

// =====================================================
// ====== FIR2: mismo núcleo, orden 14 con tus ganancias ======
// Ganancias provistas (suma = 1), NUM_COEFF = 15
// =====================================================
#define FIR2_FILTER_ORDER   14
#define FIR2_NUM_COEFF     (FIR2_FILTER_ORDER + 1)

static const float fir2_coef[FIR2_NUM_COEFF] = {
    0.00390625f, 0.0078125f, 0.0234375f, 0.05078125f, 0.08203125f,
    0.1171875f, 0.140625f, 0.1484375f, 0.140625f, 0.1171875f,
    0.08203125f, 0.05078125f, 0.0234375f, 0.0078125f, 0.00390625f
};

// Estado FIR2
static float   fir2_xbuf[FIR2_NUM_COEFF] = {0.0f};
static uint8_t fir2_idx = 0;

static void fir2_init(void){
    for(uint8_t i=0;i<FIR2_NUM_COEFF;i++) fir2_xbuf[i]=0.0f;
    fir2_idx = 0;
}

static float fir2_process(float x){
    fir2_xbuf[fir2_idx] = x;

    const float *pcoef = fir2_coef;                       // h[0]
    const float *padc  = &fir2_xbuf[fir2_idx];            // x[n]

    float acc = 0.0f;
    for(uint8_t i=0;i<FIR2_NUM_COEFF;i++){
        acc += (*pcoef++) * (*padc);
        if(padc == fir2_xbuf) padc = &fir2_xbuf[FIR2_NUM_COEFF-1];
        else                  padc--;
    }

    if(++fir2_idx >= FIR2_NUM_COEFF) fir2_idx = 0;
    return acc;
}

// =====================================================
// ESTADOS (configuración actual de la MDE)
// =====================================================
static volatile uint8_t gFiltro = 1;          // 1..4 → {FIR1, FIR2, IIR1, IIR2}
static volatile uint8_t gInSel  = 1;          // 1..5  señales de entrada al filtro
static volatile uint8_t gDacSel[2] = {1,1};   // DAC1 y DAC2: señal 1..6

// =====================================================
// Señales y utilidades
// =====================================================

// 6 señales: 1:A, 2:B, 3:A+B, 4:|A-B|, 5:(A*B)>>12, 6: y[n] (salida filtro)
static inline uint16_t getSignalById(uint8_t id, uint16_t A, uint16_t B, uint16_t y){
    switch(id){
        case 1: return A;
        case 2: return B;
        case 3: { uint32_t s = (uint32_t)A + (uint32_t)B; if(s>4095) s=4095; return (uint16_t)s; }
        case 4: { uint16_t d = (A>B) ? (A-B) : (B-A); return d; }
        case 5: { uint32_t p = (uint32_t)A * (uint32_t)B; return (uint16_t)(p >> 12); }
        case 6: return y;
        default: return 0;
    }
}

// Entrada seleccionada para alimentar el filtro (1..5)
static inline uint16_t getFiltroInput(uint8_t inId, uint16_t A, uint16_t B){
    switch(inId){
        case 1: return A;
        case 2: return B;
        case 3: { uint32_t s = (uint32_t)A + (uint32_t)B; if(s>4095) s=4095; return (uint16_t)s; }
        case 4: { uint16_t d = (A>B) ? (A-B) : (B-A); return d; }
        case 5: { uint32_t p = (uint32_t)A * (uint32_t)B; return (uint16_t)(p >> 12); }
        default: return 0;
    }
}

// Convierte 12 bits a float, filtra y regresa 12 bits para re-escalizar
static inline uint16_t applyFiltro(uint8_t filtroId, uint16_t x_u12){
    // Convertimos a float en la misma escala (0..4095) porque las ganancias suman 1
    float x = (float)x_u12;
    float y = 0.0f;

    switch(filtroId){
        case 1: // FIR1 (orden 12)
            y = fir1_process(x);
            break;

        case 2: // FIR2 (orden 14)
            y = fir2_process(x);
            break;

        case 3:
            // IIR1 PENDIENTE:
            // Aún no se han desarrollado los filtros IIR, pero la lógica debería
            // funcionar al agregarlos aquí (ej. y = iir1_process(x);).
            y = x; // placeholder passthrough
            break;

        case 4:
            // IIR2 PENDIENTE:
            // Aún no se han desarrollado los filtros IIR, pero la lógica debería
            // funcionar al agregarlos aquí (ej. y = iir2_process(x);).
            y = x; // placeholder passthrough
            break;

        default:
            y = x;
            break;
    }

    // Saturación a 12 bits
    if (y < 0.0f)    y = 0.0f;
    if (y > 4095.0f) y = 4095.0f;
    return (uint16_t)(y + 0.5f);
}

// =====================================================
// Parser de comandos (línea a línea): FILTRO(#), IN(#), DAC(#,S)
// =====================================================
#define CMDBUF_LEN 32
static char   cmdBuf[CMDBUF_LEN];
static uint8_t cmdIdx = 0;

static uint8_t parseOneNumberInParens(const char* s, int *num){
    const char *p = strchr(s, '(');
    if(!p) return 0;
    p++;
    *num = 0;
    if(!isdigit((unsigned char)*p)) return 0;
    while(isdigit((unsigned char)*p)){ *num = (*num)*10 + (*p - '0'); p++; }
    if(*p != ')') return 0;
    return 1;
}

static uint8_t parseTwoNumbersDAC(const char* s, int *dacCh, int *sig){
    const char *p = strchr(s, '(');
    if(!p) return 0;
    p++;
    while(*p==' ') p++;
    if(!isdigit((unsigned char)*p)) return 0;
    *dacCh = 0;
    while(isdigit((unsigned char)*p)){ *dacCh = (*dacCh)*10 + (*p - '0'); p++; }
    while(*p==' ') p++;
    if(*p != ',') return 0;
    p++;
    while(*p==' ') p++;
    if(!isdigit((unsigned char)*p)) return 0;
    *sig = 0;
    while(isdigit((unsigned char)*p)){ *sig = (*sig)*10 + (*p - '0'); p++; }
    while(*p==' ') p++;
    if(*p != ')') return 0;
    return 1;
}

static void processCommand(const char *line){
    if(strncmp(line, "FILTRO", 6) == 0){
        int n=0;
        if(parseOneNumberInParens(line, &n) && n>=1 && n<=4){
            gFiltro = (uint8_t)n;
            UART1_WriteString("OK FILTRO=");
            char msg[8]; sprintf(msg,"%d\r\n", n); UART1_WriteString(msg);
        }else{
            UART1_WriteString("ERR FILTRO (1..4)\r\n");
        }
        return;
    }

    if(strncmp(line, "IN", 2) == 0){
        int n=0;
        if(parseOneNumberInParens(line, &n) && n>=1 && n<=5){
            gInSel = (uint8_t)n;
            UART1_WriteString("OK IN=");
            char msg[8]; sprintf(msg,"%d\r\n", n); UART1_WriteString(msg);
        }else{
            UART1_WriteString("ERR IN (1..5)\r\n");
        }
        return;
    }

    if(strncmp(line, "DAC", 3) == 0){
        int ch=0, sig=0;
        if(parseTwoNumbersDAC(line, &ch, &sig) && (ch==1 || ch==2) && sig>=1 && sig<=6){
            gDacSel[ch-1] = (uint8_t)sig;
            UART1_WriteString("OK DAC");
            char msg[16]; sprintf(msg,"%d->%d\r\n", ch, sig); UART1_WriteString(msg);
        }else{
            UART1_WriteString("ERR DAC(ch=1|2, sig=1..6)\r\n");
        }
        return;
    }

    UART1_WriteString("CMD?\r\n");
}

// =====================================================
// MAIN
// =====================================================
int main(void) {
    SYSTEM_Initialize();
    SPI1_Open(SPI1_DEFAULT);
    UART1_Initialize();
    MAX11666_GPIO_Init();
    MCP4822_GPIO_Init();

    // Inicializa FIRs
    fir1_init();
    fir2_init();

    // Estados por defecto:
    gFiltro    = 1;     // FIR1
    gInSel     = 1;     // Entrada = ADC_A
    gDacSel[0] = 1;     // DAC1 <- señal 1
    gDacSel[1] = 1;     // DAC2 <- señal 1

    UART1_WriteString("\r\nListo. Comandos: FILTRO(#) | IN(#) | DAC(#,sig)\r\n");

    while (1) {
        // Lectura de comandos 
        while (UART1_is_rx_ready()){
            char c = (char)UART1_Read();
            if(c == '\r') continue;
            if(c == '\n'){
                cmdBuf[cmdIdx] = '\0';
                if(cmdIdx > 0) processCommand(cmdBuf);
                cmdIdx = 0;
            }else if(cmdIdx < (CMDBUF_LEN-1)){
                cmdBuf[cmdIdx++] = c;
            }
        }

        // === Adquisición ===
        uint16_t A = MAX11666_ReadChannel(CHANNEL_AIN1);
        uint16_t B = MAX11666_ReadChannel(CHANNEL_AIN2);

        // === Entrada al filtro y filtrado ===
        uint16_t xIn = getFiltroInput(gInSel, A, B);
        uint16_t y   = applyFiltro(gFiltro, xIn);   // señal #6

        // === Salida al DAC ===
        uint16_t sig1 = getSignalById(gDacSel[0], A, B, y);
        uint16_t sig2 = getSignalById(gDacSel[1], A, B, y);

        MCP4822_WriteDAC_ChannelA(sig1);
        MCP4822_WriteDAC_ChannelB(sig2);
    }
}
