/**
  ******************************************************************************
  * @file    main.c
  * @brief   Micky - STM32F103C8T6 (base)
  *
  *   - 4 motores de passo (PUL/DIR em PB3..PB6, PB12..PB15)
  *   - Sem IMU (as MPU6050 em I2C1/I2C2 foram retiradas do firmware em 2026-11-26;
  *     PB8..PB11 ficam livres)
  *   - Botao de emergencia NF: PA7 (outro terminal no GND, pull-up interno)
  *   - Medida da bateria (ADC): PB0 (ADC12_IN8), 0..3,3 V (liga/desliga em BATERIA_HABILITADA)
  *   - LED: PB1  -> aceso = emergencia; piscando = bateria baixa
  *   - Buzzer: PA4 (DESATIVADO: BUZZER_HABILITADO 0; o alarme toca no PC) -> bipa com bateria baixa (onda quadrada ~2,5 kHz: serve
  *     para buzzer passivo; para ativo, BUZZER_PASSIVO 0)
  *
  * Protocolo USB CDC (motors_controller/inverse_kinematic.py):
  *   ROS -> STM : "vFL,vFR,vRL,vRR\n"                      velocidades (m/s)
  *                "BATCFG:escala,baixa_V,ok_V\n"           calibracao da bateria
  *                "BUZZ:ms[,hz]\n"                         bipe de teste (max 2000 ms);
  *                                                         hz=0 liga o pino direto (sem tom)
  *   STM -> ROS : "ESTOP:0\n" / "ESTOP:1\n"                (na mudanca + a cada 200 ms)
  *                "BAT:volts,estado,pino_mV\n"             (2 Hz) estado: 0 ok, 1 baixa,
  *                                                         2 desconectada (< BAT_AUSENTE_V),
  *                                                         3 medidor desativado (BATERIA_HABILITADA 0)
  *                "STATUS:...\n"                           (1 Hz, so log; inclui carga da CPU)
  *
  * Tempo real:
  *   TIM3 50 kHz (prioridade 0): so gera os pulsos (acumulador de fase, sem float).
  *   SysTick 1 kHz (prioridade mais baixa): rampas, emergencia, LED/buzzer.
  *   Loop principal: comandos USB, bateria, envio de linhas.
  *
  * Emergencia: botao NF ligado ao GND. Solto = contato fechado = PA7 em 0 V.
  * Apertado (ou fio rompido) = PA7 vai a 3,3 V pelo pull-up = EMERGENCIA.
  * Com emergencia os motores param na hora (sem rampa) e os comandos de
  * velocidade sao descartados. Ao soltar, o robo fica parado ate chegar um
  * comando novo.
  *
  * Bateria: volts = tensao_no_pino * escala. Baixa quando fica abaixo de
  * baixa_V por BAT_TEMPO_ALARME_MS; volta ao normal acima de ok_V pelo mesmo
  * tempo. Escala/limites padrao abaixo; o no ROS manda BATCFG com os valores
  * dos parametros dele, entao da para calibrar sem regravar.
  ******************************************************************************
  */
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "movimento.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <stdbool.h>

/* ================================================================ Configuracao */
/* Medidor de tensao da bateria (PB0, ADC).
 *   1 = mede a bateria: LED pisca e o PC apita com bateria baixa.
 *   0 = desligado: nao le o ADC, nunca acusa bateria baixa; a linha BAT vai com estado 3
 *       (o no ROS avisa uma vez que o medidor esta desativado). */
#define BATERIA_HABILITADA 0

TIM_HandleTypeDef htim3;
ADC_HandleTypeDef hadc1;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
static void USB_Forcar_Reenumeracao(void);

/* ---------------------------------------------------------------- Pinos novos */
#define ESTOP_PORT    GPIOA
#define ESTOP_PIN     GPIO_PIN_7
#define LED_PORT      GPIOB
#define LED_PIN       GPIO_PIN_1
#define BUZZER_PORT   GPIOA
#define BUZZER_PIN    GPIO_PIN_4

/* ---------------------------------------------------------------- Emergencia */
#define ESTOP_DEBOUNCE_ACIONAR_MS  5     // rapido para parar
#define ESTOP_DEBOUNCE_LIBERAR_MS  100   // mais lento para liberar (evita repique)
#define ESTOP_REPUBLICAR_MS        200

volatile bool estopAtivo = true;          // comeca acionado ate ler o pino
volatile bool estopMudou = true;          // pede para publicar o estado
volatile uint16_t estopContador = 0;

/* ---------------------------------------------------------------- Bateria */
#define ADC_VREF_MV             3300.0f
#define BAT_ESCALA_PADRAO       21.91f   // V_bateria / V_pino (40,2 V -> 1835 mV); 0 = sem alarme
#define BAT_BAIXA_PADRAO_V      36.0f
#define BAT_OK_PADRAO_V         37.0f
#define BAT_TEMPO_ALARME_MS     5000
#define BAT_AUSENTE_V           10.0f    // abaixo disso: sem bateria (so USB), sem alarme
#define BAT_PERIODO_LEITURA_MS  10
#define BAT_PERIODO_PUBLICA_MS  500
#define BAT_FILTRO_ALFA         0.02f    // IIR em 100 Hz -> ~0,5 s de constante de tempo

float batEscala = BAT_ESCALA_PADRAO;
float batBaixaV = BAT_BAIXA_PADRAO_V;
float batOkV = BAT_OK_PADRAO_V;
float batPinoMv = -1.0f;                  // filtrado; <0 = ainda sem leitura
float batVolts = 0.0f;
volatile bool batBaixa = false;
bool batAusente = false;
uint32_t batInicioCondicao = 0;
bool batCfgRecebida = false;

/* ---------------------------------------------------------------- Buzzer / LED */
volatile uint32_t buzzerTesteMs = 0;      // bipe pedido (boot ou BUZZ:)
#define BUZZER_CICLO_MS 5000              // bateria baixa: 2 bipes a cada 5 s
#define BUZZER_HABILITADO 0               // 0 = PA4 fica sempre em 0 V (alarme toca no PC pelo ROS)
#define BUZZER_PASSIVO 1                  // 1 = gera tom no pino; 0 = so liga/desliga (buzzer ativo)
#define BUZZER_HZ_PADRAO 2500
volatile uint16_t buzzerMeioPeriodo = 10;          // ticks de 50 kHz: 50000/(2*10) = 2,5 kHz
volatile uint16_t buzzerMeioPeriodoTeste = 10;     // do comando BUZZ (0 = nivel alto direto)
volatile bool buzzerLigado = false;

/* ---------------------------------------------------------------- Motores */
// Velocidades, aceleracoes e rampa sincronizada: Inc/movimento.h e Src/movimento.c
#define FREQ_TIMER 50000.0f
#define FASE_POR_HZ (4294967296.0f / FREQ_TIMER)

typedef struct {
    GPIO_TypeDef* port_pul; uint16_t pin_pul;
    GPIO_TypeDef* port_dir; uint16_t pin_dir;
    volatile uint32_t step_phase; volatile uint32_t step_increment;
    volatile int direction; bool invert_dir;
} StepperMotor;

StepperMotor motorFL, motorFR, motorRL, motorRR;
StepperMotor* const motores[4] = {&motorFL, &motorFR, &motorRL, &motorRR};
Movimento mov;   // alvo/atual das 4 rodas (mesma ordem de motores[])

/* Dados para depuracao pelo ST-Link (lidos da RAM com a placa rodando, sem parar o firmware):
 *   st-flash read <endereco de dbg> 48 arq   (endereco: arm-none-eabi-nm build/micky_base.elf | grep dbg)
 * passos = pulsos mandados a cada roda desde o boot, com sinal (sentido do ROS, antes do invert_dir):
 * odometria do que a placa mandou; comparada com a do lidar mostra quanto o robo realmente andou. */
typedef struct {
    uint32_t magic;                 // 0x4D4B4442 'MKDB'
    volatile uint32_t tick_ms;      // HAL_GetTick no ultimo tick de controle
    volatile int32_t passos[4];     // FL FR RL RR
    volatile uint32_t comandos;     // linhas de velocidade aplicadas
    volatile float cmd[4];          // ultimo comando recebido (m/s)
    volatile uint32_t estop;        // 1 = emergencia
} DebugBase;
volatile DebugBase dbg = {.magic = 0x4D4B4442u};

#define SERIAL_TIMEOUT_MS 500
uint32_t ultimoComandoValido = 0;
bool roboParado = true;
float ultimoVFL = 0.0f, ultimoVFR = 0.0f, ultimoVRL = 0.0f, ultimoVRR = 0.0f;
#define EPSILON_VEL 0.001f

/* ---------------------------------------------------------------- Recepcao USB */
#define RX_BUFFER_SIZE 128
static uint8_t rx_acumulado[RX_BUFFER_SIZE];   // linha sendo montada (interrupcao)
static uint16_t rx_index = 0;
static char linha_pronta[RX_BUFFER_SIZE];      // linha completa para o loop principal
volatile bool flag_comando_recebido = false;

// Interrupção USB: monta linhas. Se o loop ainda nao consumiu a anterior,
// a nova substitui (o comando mais recente e o que vale).
void Receber_Dados_USB(uint8_t* Buf, uint32_t Len) {
    for (uint32_t i = 0; i < Len; i++) {
        uint8_t c = Buf[i];
        if (c == '\n') {
            rx_acumulado[rx_index] = '\0';
            if (rx_index > 0) {
                memcpy(linha_pronta, rx_acumulado, rx_index + 1);
                flag_comando_recebido = true;
            }
            rx_index = 0;
        } else if (c != '\r') {
            if (rx_index < RX_BUFFER_SIZE - 1) rx_acumulado[rx_index++] = c;
            else rx_index = 0;  // linha grande demais: descarta
        }
    }
}

// Pinos e invert_dir conferidos roda por roda com o robo suspenso (2026-11-23).
// Se trocar driver ou fiacao, confira de novo: canal por canal (qual roda gira) e
// o sentido com vx > 0.
void Motores_Init(void) {
    motorFL.port_pul = GPIOB; motorFL.pin_pul = GPIO_PIN_6;
    motorFL.port_dir = GPIOB; motorFL.pin_dir = GPIO_PIN_5; motorFL.invert_dir = true;

    motorFR.port_pul = GPIOB; motorFR.pin_pul = GPIO_PIN_15;
    motorFR.port_dir = GPIOB; motorFR.pin_dir = GPIO_PIN_14; motorFR.invert_dir = false;

    motorRL.port_pul = GPIOB; motorRL.pin_pul = GPIO_PIN_13;
    motorRL.port_dir = GPIOB; motorRL.pin_dir = GPIO_PIN_12; motorRL.invert_dir = true;

    motorRR.port_pul = GPIOB; motorRR.pin_pul = GPIO_PIN_3;
    motorRR.port_dir = GPIOB; motorRR.pin_dir = GPIO_PIN_4; motorRR.invert_dir = false;
}

void Parar_Robo(void) {
    Mov_Parar(&mov);
}

// Parada imediata (emergencia): zera tudo sem rampa. Chamado na interrupcao.
static void Parar_Motores_Agora(void) {
    Mov_Parada_Imediata(&mov);
    for (int i = 0; i < 4; i++) {
        StepperMotor* m = motores[i];
        m->step_increment = 0;
        m->direction = 0;
    }
}

// Emergencia (1 kHz): debounce assimetrico do PA7
static void Estop_Tick_1kHz(void) {
    bool apertado = HAL_GPIO_ReadPin(ESTOP_PORT, ESTOP_PIN) == GPIO_PIN_SET;
    if (apertado == estopAtivo) {
        estopContador = 0;
    } else {
        uint16_t limite = apertado ? ESTOP_DEBOUNCE_ACIONAR_MS : ESTOP_DEBOUNCE_LIBERAR_MS;
        if (++estopContador >= limite) {
            estopContador = 0;
            estopAtivo = apertado;
            estopMudou = true;
        }
    }
    if (estopAtivo) Parar_Motores_Agora();
}

// LED e buzzer (1 kHz)
static void Sinalizacao_Tick_1kHz(void) {
    static uint32_t t = 0;
    t++;

    // LED: emergencia = aceso fixo; bateria baixa = pisca 2 Hz; senao apagado
    GPIO_PinState led = GPIO_PIN_RESET;
    if (estopAtivo) led = GPIO_PIN_SET;
    else if (batBaixa) led = ((t / 250) % 2) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, led);

    // Buzzer: bipe de teste tem prioridade; bateria baixa = 2 bipes curtos a cada 5 s
    bool buzz = false;
    if (buzzerTesteMs > 0) {
        buzzerTesteMs--;
        buzz = true;
        buzzerMeioPeriodo = buzzerMeioPeriodoTeste;
    } else if (batBaixa) {
        buzzerMeioPeriodo = 25000 / BUZZER_HZ_PADRAO;
        uint32_t fase = t % BUZZER_CICLO_MS;
        buzz = (fase < 150) || (fase >= 300 && fase < 450);
    }
#if !BUZZER_HABILITADO
    buzz = false;
#endif
    buzzerLigado = buzz;
#if !BUZZER_PASSIVO
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, buzz ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

// Rampa sincronizada (1 kHz, no SysTick; o TIM3 pode interromper a qualquer momento)
void Processar_Rampas_1kHz(void) {
    Mov_Tick(&mov, 0.001f);

    for (int i = 0; i < 4; i++) {
        StepperMotor* m = motores[i];
        float v = mov.atual[i];

        int dir = (v > 0.0f) - (v < 0.0f);
        if (dir != 0 && dir != m->direction) {
            // Troca de sentido: zera a fase para o proximo pulso so sair depois de 1/velocidade
            // (garante o tempo de preparo do DIR no driver, que pede alguns us antes do PUL)
            m->step_increment = 0;
            m->step_phase = 0;
            bool alto = (dir > 0) != m->invert_dir;
            m->port_dir->BSRR = alto ? m->pin_dir : ((uint32_t)m->pin_dir << 16);
        }
        m->direction = dir;

        m->step_increment = (uint32_t)(fabsf(v) * FASE_POR_HZ);
    }
}

/* ---------------------------------------------------------------- Medida de carga (DWT)
 * Ciclos de 72 MHz gastos nas interrupcoes de tempo real. Vai na linha STATUS para
 * conferir que o TIM3 cabe folgado nos 20 us (1440 ciclos) entre pulsos. */
volatile uint32_t isrPassosMax = 0, isrPassosSoma = 0;
volatile uint32_t tickMax = 0, tickSoma = 0;
static volatile bool controleAtivo = false;   // SysTick so mexe nos motores depois do init

static void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

// TIM3 a 50 kHz (prioridade 0): so pulsos. Chamado direto do TIM3_IRQHandler, sem HAL.
// Pulso: sobe neste tick e desce no proximo (20 us em nivel alto).
#define PUL_MASK (GPIO_PIN_3 | GPIO_PIN_6 | GPIO_PIN_13 | GPIO_PIN_15)
void Passos_ISR(void) {
    uint32_t t0 = DWT->CYCCNT;
    TIM3->SR = ~TIM_SR_UIF;
    GPIOB->BRR = PUL_MASK;

    uint32_t subir = 0;
    for (int i = 0; i < 4; i++) {
        StepperMotor* m = motores[i];
        uint32_t anterior = m->step_phase;
        uint32_t fase = anterior + m->step_increment;
        m->step_phase = fase;
        if (fase < anterior) {
            subir |= m->pin_pul;
            dbg.passos[i] += m->direction;
        }
    }
    if (subir) GPIOB->BSRR = subir;

#if BUZZER_HABILITADO && BUZZER_PASSIVO
    static uint16_t divisor_buzzer = 0;
    if (buzzerLigado && buzzerMeioPeriodo == 0) {
        BUZZER_PORT->BSRR = BUZZER_PIN;          // modo direto: pino em 3,3 V
    } else if (buzzerLigado) {
        if (++divisor_buzzer >= buzzerMeioPeriodo) {
            divisor_buzzer = 0;
            BUZZER_PORT->ODR ^= BUZZER_PIN;
        }
    } else {
        BUZZER_PORT->BRR = BUZZER_PIN;
    }
#endif

    uint32_t d = DWT->CYCCNT - t0;
    isrPassosSoma += d;
    if (d > isrPassosMax) isrPassosMax = d;
}

// SysTick a 1 kHz (prioridade mais baixa): chamado do SysTick_Handler depois do HAL_IncTick
void Controle_Tick_1kHz(void) {
    if (!controleAtivo) return;
    uint32_t t0 = DWT->CYCCNT;
    dbg.tick_ms = HAL_GetTick();
    dbg.estop = estopAtivo ? 1u : 0u;
    Processar_Rampas_1kHz();
    Estop_Tick_1kHz();       // depois da rampa: com emergencia, zera o que a rampa calculou
    Sinalizacao_Tick_1kHz();
    uint32_t d = DWT->CYCCNT - t0;   // inclui o tempo que o TIM3/USB interromperam
    tickSoma += d;
    if (d > tickMax) tickMax = d;
}

// Transmissão para o nó ROS
static bool Formatar_Valor_Fixo(char* destino, size_t tamanho, float valor,
                                uint32_t escala, unsigned int casas_decimais) {
    if (!isfinite(valor) || escala == 0) return false;

    float valor_escalado = valor * (float)escala;
    if (valor_escalado >= 2147483000.0f || valor_escalado <= -2147483000.0f) return false;

    int32_t valor_inteiro = (int32_t)lroundf(valor_escalado);
    int64_t magnitude = valor_inteiro;
    if (magnitude < 0) magnitude = -magnitude;
    int escrito = snprintf(destino, tamanho, "%s%lu.%0*lu",
                           valor_inteiro < 0 ? "-" : "",
                           (unsigned long)((uint64_t)magnitude / escala),
                           (int)casas_decimais,
                           (unsigned long)((uint64_t)magnitude % escala));
    return escrito > 0 && (size_t)escrito < tamanho;
}

extern USBD_HandleTypeDef hUsbDeviceFS;

static bool USB_Livre(void) {
    USBD_CDC_HandleTypeDef* hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
    return hcdc != NULL && hcdc->TxState == 0;
}

/* ---------------------------------------------------------------- Envio de linhas */
static bool Enviar_Linha(const char* msg, int len) {
    if (len <= 0 || !USB_Livre()) return false;
    return CDC_Transmit_FS((uint8_t*)msg, (uint16_t)len) == USBD_OK;
}

static bool Publicar_Estop_USB(bool ativo) {
    static char msg[12];
    int len = snprintf(msg, sizeof(msg), "ESTOP:%d\n", ativo ? 1 : 0);
    return Enviar_Linha(msg, len);
}

/* ---------------------------------------------------------------- Bateria (ADC) */
static uint16_t Ler_ADC(uint32_t canal) {
    ADC_ChannelConfTypeDef c = {0};
    c.Channel = canal;
    c.Rank = ADC_REGULAR_RANK_1;
    c.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK) return 0;
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 2) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }
    uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return v;
}

static void Bateria_Atualizar(uint32_t agora) {
#if !BATERIA_HABILITADA
    (void)agora;
    batBaixa = false;
    batAusente = false;
    batVolts = 0.0f;
    return;
#endif
    float mv = Ler_ADC(ADC_CHANNEL_8) * (ADC_VREF_MV / 4095.0f);
    if (batPinoMv < 0.0f) batPinoMv = mv;
    else batPinoMv += BAT_FILTRO_ALFA * (mv - batPinoMv);

    batVolts = batPinoMv * 0.001f * batEscala;
    batAusente = batEscala > 0.0f && batVolts < BAT_AUSENTE_V;

    if (batEscala <= 0.0f || batAusente) {   // sem calibracao ou sem bateria: nunca alarma
        batBaixa = false;
        batInicioCondicao = agora;
        return;
    }

    // Histerese com tempo: so troca de estado se a condicao durar BAT_TEMPO_ALARME_MS
    bool condicao = batBaixa ? (batVolts > batOkV) : (batVolts < batBaixaV);
    if (!condicao) {
        batInicioCondicao = agora;
    } else if (agora - batInicioCondicao >= BAT_TEMPO_ALARME_MS) {
        batBaixa = !batBaixa;
        batInicioCondicao = agora;
    }
}

static void Publicar_Bateria_USB(void) {
    char volts[16];
    if (!Formatar_Valor_Fixo(volts, sizeof(volts), batVolts, 100U, 2U)) return;
    static char msg[48];
    int estado = !BATERIA_HABILITADA ? 3 : (batAusente ? 2 : (batBaixa ? 1 : 0));
    int len = snprintf(msg, sizeof(msg), "BAT:%s,%d,%lu\n", volts, estado,
                       (unsigned long)lroundf(batPinoMv < 0.0f ? 0.0f : batPinoMv));
    Enviar_Linha(msg, len);
}

/* ---------------------------------------------------------------- Comandos */
static void Processar_Velocidades(char* linha) {
    char* tokFL = strtok(linha, ",");
    char* tokFR = tokFL ? strtok(NULL, ",") : NULL;
    char* tokRL = tokFR ? strtok(NULL, ",") : NULL;
    char* tokRR = tokRL ? strtok(NULL, ",") : NULL;
    if (!(tokFL && tokFR && tokRL && tokRR)) return;

    float vFL = strtof(tokFL, NULL), vFR = strtof(tokFR, NULL);
    float vRL = strtof(tokRL, NULL), vRR = strtof(tokRR, NULL);
    if (!isfinite(vFL) || !isfinite(vFR) || !isfinite(vRL) || !isfinite(vRR)) return;

    if (estopAtivo) {
        // Emergencia: descarta. Ao liberar, so anda com comando novo.
        roboParado = true;
        ultimoVFL = ultimoVFR = ultimoVRL = ultimoVRR = 0.0f;
        return;
    }

    ultimoComandoValido = HAL_GetTick();

    if (fabsf(vFL - ultimoVFL) > EPSILON_VEL || fabsf(vFR - ultimoVFR) > EPSILON_VEL ||
        fabsf(vRL - ultimoVRL) > EPSILON_VEL || fabsf(vRR - ultimoVRR) > EPSILON_VEL || roboParado) {

        if (vFL == 0.0f && vFR == 0.0f && vRL == 0.0f && vRR == 0.0f) {
            Parar_Robo(); roboParado = true;
        } else {
            const float v[4] = {vFL, vFR, vRL, vRR};
            Mov_Comando(&mov, v);
            for (int k = 0; k < 4; k++) dbg.cmd[k] = v[k];
            dbg.comandos++;
            roboParado = false;
        }
        ultimoVFL = vFL; ultimoVFR = vFR; ultimoVRL = vRL; ultimoVRR = vRR;
    }
}

static void Processar_Comando(char* linha) {
    if (strncmp(linha, "BATCFG:", 7) == 0) {
        char* p = linha + 7;
        char* fim;
        float escala = strtof(p, &fim);
        if (*fim != ',') return;
        float baixa = strtof(fim + 1, &fim);
        if (*fim != ',') return;
        float ok = strtof(fim + 1, &fim);
        if (!isfinite(escala) || !isfinite(baixa) || !isfinite(ok) ||
            escala < 0.0f || escala > 1000.0f || ok < baixa) return;
        batEscala = escala; batBaixaV = baixa; batOkV = ok;
        batCfgRecebida = true;
        return;
    }
    if (strncmp(linha, "BUZZ:", 5) == 0) {
        char* fim;
        long ms = strtol(linha + 5, &fim, 10);
        long hz = BUZZER_HZ_PADRAO;
        if (*fim == ',') hz = strtol(fim + 1, NULL, 10);
        if (ms < 0) ms = 0;
        if (ms > 2000) ms = 2000;
        if (hz < 0) hz = 0;
        if (hz > 10000) hz = 10000;
        if (hz != 0 && hz < 100) hz = 100;
        buzzerMeioPeriodoTeste = hz == 0 ? 0 : (uint16_t)((25000 + hz / 2) / hz);
        buzzerTesteMs = (uint32_t)ms;
        return;
    }
    Processar_Velocidades(linha);
}

/* ---------------------------------------------------------------- main */
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  USB_Forcar_Reenumeracao();
  MX_USB_DEVICE_Init();

  Motores_Init();
  Mov_Init(&mov);
  estopAtivo = HAL_GPIO_ReadPin(ESTOP_PORT, ESTOP_PIN) == GPIO_PIN_SET;
  estopMudou = true;
  buzzerTesteMs = 80;                   // bipe curto: firmware novo iniciou
  DWT_Init();
  controleAtivo = true;                 // SysTick passa a rodar rampa/emergencia/LED
  HAL_TIM_Base_Start_IT(&htim3);

  uint32_t last_status_time = HAL_GetTick();
  uint32_t last_estop_time = 0;
  uint32_t last_bat_read = 0;
  uint32_t last_bat_pub = 0;
  bool estopEnviado = false;            // ultimo valor efetivamente enviado
  bool estopPendente = true;
  uint32_t voltasLoop = 0;              // voltas do loop principal (STATUS loop_hz)

  while (1)
  {
    uint32_t now = HAL_GetTick();

    if (flag_comando_recebido) {
        char linha[RX_BUFFER_SIZE];
        __disable_irq();
        memcpy(linha, linha_pronta, sizeof(linha));
        flag_comando_recebido = false;
        __enable_irq();
        linha[RX_BUFFER_SIZE - 1] = '\0';
        Processar_Comando(linha);
    }

    // Tempo desde o ultimo comando com o relogio ATUAL e com sinal: 'now' foi lido antes de processar o comando, e
    // ultimoComandoValido (HAL_GetTick() ao processar) podia ficar 1 ms a frente; now - ultimo (sem sinal) virava
    // ~4e9 e parava o robo 1-3 vezes por segundo mesmo com comandos chegando a 15 Hz (26/11: roda presa em ~920
    // passos/s com alvo 2546, robo lento e oscilando). Existia tambem no firmware de 23/11.
    if (!roboParado && (int32_t)(HAL_GetTick() - ultimoComandoValido) > (int32_t)SERIAL_TIMEOUT_MS) {
        Parar_Robo(); roboParado = true;
        ultimoVFL = 0.0f; ultimoVFR = 0.0f; ultimoVRL = 0.0f; ultimoVRR = 0.0f;
    }

    // Emergencia: publica na mudanca (ate conseguir) e periodicamente
    if (estopMudou) {
        estopMudou = false;
        estopPendente = true;
        if (estopAtivo) {
            roboParado = true;
            ultimoVFL = 0.0f; ultimoVFR = 0.0f; ultimoVRL = 0.0f; ultimoVRR = 0.0f;
        }
    }
    if (estopPendente || now - last_estop_time >= ESTOP_REPUBLICAR_MS) {
        bool estado = estopAtivo;
        if (Publicar_Estop_USB(estado)) {
            estopEnviado = estado;
            estopPendente = (estopEnviado != estopAtivo);
            last_estop_time = now;
        }
    }

    if (now - last_bat_read >= BAT_PERIODO_LEITURA_MS) {
        last_bat_read = now;
        Bateria_Atualizar(now);
    }
    if (now - last_bat_pub >= BAT_PERIODO_PUBLICA_MS) {
        last_bat_pub = now;
        Publicar_Bateria_USB();
    }

    voltasLoop++;
    if (now - last_status_time >= 1000 && USB_Livre()) {
        uint32_t janela_ms = now - last_status_time;
        last_status_time = now;
        // Carga em % de CPU (72 MHz) na ultima janela; zera os acumuladores
        __disable_irq();
        uint32_t ps = isrPassosSoma, pm = isrPassosMax, ts = tickSoma, tm = tickMax, voltas = voltasLoop;
        isrPassosSoma = isrPassosMax = tickSoma = tickMax = 0;
        float briga = mov.briga_max, briga_cmd = mov.briga_cmd_max;
        uint32_t sat = mov.saturacoes;
        mov.briga_max = mov.briga_cmd_max = 0.0f;
        mov.saturacoes = 0;
        voltasLoop = 0;
        __enable_irq();
        uint32_t ciclos_janela = janela_ms * (SystemCoreClock / 1000U);
        unsigned long carga_passos = (unsigned long)((uint64_t)ps * 1000U / ciclos_janela);  // em 0,1 %
        unsigned long carga_tick = (unsigned long)((uint64_t)ts * 1000U / ciclos_janela);
        char escala[16];
        if (!Formatar_Valor_Fixo(escala, sizeof(escala), batEscala, 10000U, 4U)) strcpy(escala, "?");
        static char msg[224];
        int len = snprintf(msg, sizeof(msg),
                           "STATUS:pul_max=%lu,pul_cpu=%lu.%lu%%,tick_max=%lu,tick_cpu=%lu.%lu%%,loop_hz=%lu,"
                           "briga_mm_s=%lu,briga_cmd_mm_s=%lu,sat=%lu,"
                           "estop_pin=%d,bat_mv=%ld,bat_escala=%s,batcfg=%d,buz_pin=%d\n",
                           (unsigned long)pm, carga_passos / 10, carga_passos % 10,
                           (unsigned long)tm, carga_tick / 10, carga_tick % 10,
                           (unsigned long)((uint64_t)voltas * 1000U / janela_ms),
                           (unsigned long)lroundf(briga * 1000.0f / STEPS_POR_METRO),
                           (unsigned long)lroundf(briga_cmd * 1000.0f / STEPS_POR_METRO),
                           (unsigned long)sat,
                           HAL_GPIO_ReadPin(ESTOP_PORT, ESTOP_PIN) == GPIO_PIN_SET ? 1 : 0,
                           (long)lroundf(batPinoMv), escala, batCfgRecebida ? 1 : 0,
                           HAL_GPIO_ReadPin(BUZZER_PORT, BUZZER_PIN) == GPIO_PIN_SET ? 1 : 0);
        Enviar_Linha(msg, len);
    }
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_ADC;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;   // 12 MHz (max 14)
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) Error_Handler();
}

static void MX_ADC1_Init(void)
{
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();
  HAL_ADCEx_Calibration_Start(&hadc1);
}

static void MX_TIM3_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19;                       // 72 MHz / 72 / 20 = 50 kHz
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK) Error_Handler();
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  // LED da placa (PC13)
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
  g.Pin = GPIO_PIN_13;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &g);

  // Motores: PUL/DIR
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 |
                           GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);
  g.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 |
          GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &g);

  // LED externo (PB1)
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
  g.Pin = LED_PIN;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_PORT, &g);

  // Buzzer (PA4)
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
  g.Pin = BUZZER_PIN;
  HAL_GPIO_Init(BUZZER_PORT, &g);

  // Botao de emergencia NF (PA7) com pull-up
  g.Pin = ESTOP_PIN;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ESTOP_PORT, &g);
  // ADC: pino configurado no stm32f1xx_hal_msp.c
}

// Segura D+ (PA12) em 0 V um instante: o PC ve desconexao e re-enumera
// a porta depois de um reset/gravacao, sem precisar tirar o cabo.
static void USB_Forcar_Reenumeracao(void)
{
  GPIO_InitTypeDef g = {0};
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
  g.Pin = GPIO_PIN_12;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &g);
  HAL_Delay(20);
  HAL_GPIO_DeInit(GPIOA, GPIO_PIN_12);
}

void Error_Handler(void)
{
  __disable_irq();
  // Para os motores: com IRQ desligada o TIM3 nao gera mais pulsos
  GPIOB->BRR = GPIO_PIN_3 | GPIO_PIN_6 | GPIO_PIN_13 | GPIO_PIN_15;
  while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file; (void)line;
}
#endif
