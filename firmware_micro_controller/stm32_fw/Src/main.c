/**
  ******************************************************************************
  * @file    main.c
  * @brief   Micky - STM32F103C8T6 (base)
  *
  *   - 4 motores de passo (PUL/DIR em PB3..PB6, PB12..PB15)
  *   - IMU dianteira: I2C1 remap PB8 (SCL) / PB9 (SDA)
  *   - IMU traseira:  I2C2 PB10 (SCL) / PB11 (SDA)
  *   - Botao de emergencia NF: PA7 (outro terminal no GND, pull-up interno)
  *   - Medida da bateria (ADC): PB0 (ADC12_IN8), 0..3,3 V
  *   - LED: PB1  -> aceso = emergencia; piscando = bateria baixa
  *   - Buzzer: PA4 (DESATIVADO: BUZZER_HABILITADO 0; o alarme toca no PC) -> bipa com bateria baixa (onda quadrada ~2,5 kHz: serve
  *     para buzzer passivo; para ativo, BUZZER_PASSIVO 0)
  *
  * Protocolo USB CDC (motors_controller/inverse_kinematic.py):
  *   ROS -> STM : "vFL,vFR,vRL,vRR\n"                      velocidades (m/s)
  *                "BATCFG:escala,baixa_V,ok_V\n"           calibracao da bateria
  *                "BUZZ:ms[,hz]\n"                         bipe de teste (max 2000 ms);
  *                                                         hz=0 liga o pino direto (sem tom)
  *   STM -> ROS : "IMU_F:qx,qy,qz,qw,gx,gy,gz,ax,ay,az;\n" (50 Hz)
  *                "IMU_R:..."                              (50 Hz)
  *                "ESTOP:0\n" / "ESTOP:1\n"                (na mudanca + a cada 200 ms)
  *                "BAT:volts,estado,pino_mV\n"             (2 Hz) estado: 0 ok, 1 baixa,
  *                                                         2 desconectada (< BAT_AUSENTE_V)
  *                "STATUS:...\n"                           (1 Hz, so log)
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

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <stdbool.h>

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;
TIM_HandleTypeDef htim3;
ADC_HandleTypeDef hadc1;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_ADC1_Init(void);
static void USB_Forcar_Reenumeracao(void);

/* ---------------------------------------------------------------- MPU6050 */
#define MPU6050_ADDR         0xD0 // Endereço padrão (AD0 = GND)
#define SMPLRT_DIV_REG       0x19
#define CONFIG_REG           0x1A
#define GYRO_CONFIG_REG      0x1B
#define ACCEL_CONFIG_REG     0x1C
#define PWR_MGMT_1_REG       0x6B
#define ACCEL_XOUT_H_REG     0x3B
#define WHO_AM_I_REG         0x75

typedef struct {
    I2C_HandleTypeDef* hi2c;
    uint8_t i2c_addr;
    float ax, ay, az;
    float gx, gy, gz;
    float gyro_z_bias;
    float roll, pitch, yaw;
    uint8_t whoami;
    uint32_t falhas;
    const char* prefix;
} MPU_State;

MPU_State imuFront = {.hi2c = &hi2c1, .i2c_addr = MPU6050_ADDR, .prefix = "IMU_F"};
MPU_State imuRear  = {.hi2c = &hi2c2, .i2c_addr = MPU6050_ADDR, .prefix = "IMU_R"};

uint32_t imu_recuperacoes = 0;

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
#define PULSOS_POR_REV 1600.0f
#define VELOCIDADE_MAX 4000.0f
#define ACELERACAO 600.0f
#define ACELERACAO_PARADA 2000.0f
#define RAIO_RODA 0.05f
#define PI 3.14159265359f
#define STEPS_POR_METRO (PULSOS_POR_REV / (2.0f * PI * RAIO_RODA))
#define FREQ_TIMER 50000.0f
#define FASE_POR_HZ (4294967296.0f / FREQ_TIMER)

typedef struct {
    GPIO_TypeDef* port_pul; uint16_t pin_pul;
    GPIO_TypeDef* port_dir; uint16_t pin_dir;
    float target_speed, current_speed, acceleration;
    uint32_t step_phase; volatile uint32_t step_increment;
    int direction; bool invert_dir;
} StepperMotor;

StepperMotor motorFL, motorFR, motorRL, motorRR;
StepperMotor* const motores[4] = {&motorFL, &motorFR, &motorRL, &motorRR};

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

void Aplicar_Movimento(StepperMotor* motor, float velocidade_linear) {
    float vel_passos = velocidade_linear * STEPS_POR_METRO;
    if (vel_passos > VELOCIDADE_MAX) vel_passos = VELOCIDADE_MAX;
    if (vel_passos < -VELOCIDADE_MAX) vel_passos = -VELOCIDADE_MAX;

    if ((vel_passos * motor->current_speed < 0) || vel_passos == 0) {
        motor->acceleration = ACELERACAO_PARADA;
    } else {
        motor->acceleration = ACELERACAO;
    }
    motor->target_speed = vel_passos;
}

void Parar_Robo(void) {
    for (int i = 0; i < 4; i++) Aplicar_Movimento(motores[i], 0.0f);
}

// Parada imediata (emergencia): zera tudo sem rampa. Chamado na interrupcao.
static void Parar_Motores_Agora(void) {
    for (int i = 0; i < 4; i++) {
        StepperMotor* m = motores[i];
        m->target_speed = 0.0f;
        m->current_speed = 0.0f;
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

// Processamento de rampas (1 kHz)
void Processar_Rampas_1kHz(void) {
    const float dt = 0.001f;

    for (int i = 0; i < 4; i++) {
        StepperMotor* m = motores[i];
        float max_delta = m->acceleration * dt;

        if (fabsf(m->target_speed - m->current_speed) <= max_delta) {
            m->current_speed = m->target_speed;
        } else if (m->target_speed > m->current_speed) {
            m->current_speed += max_delta;
        } else {
            m->current_speed -= max_delta;
        }

        if (m->current_speed > 0.0f) {
            if (m->direction != 1) {
                HAL_GPIO_WritePin(m->port_dir, m->pin_dir, m->invert_dir ? GPIO_PIN_RESET : GPIO_PIN_SET);
                m->direction = 1;
            }
        } else if (m->current_speed < 0.0f) {
            if (m->direction != -1) {
                HAL_GPIO_WritePin(m->port_dir, m->pin_dir, m->invert_dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
                m->direction = -1;
            }
        } else {
            m->direction = 0;
        }

        m->step_increment = (uint32_t)(fabsf(m->current_speed) * FASE_POR_HZ);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM3) {
        GPIOB->BRR = GPIO_PIN_3 | GPIO_PIN_6 | GPIO_PIN_13 | GPIO_PIN_15;

        for (int i = 0; i < 4; i++) {
            StepperMotor* m = motores[i];
            uint32_t anterior = m->step_phase;
            m->step_phase = anterior + m->step_increment;
            if (m->step_phase < anterior) {
                m->port_pul->BSRR = m->pin_pul;
            }
        }

#if BUZZER_PASSIVO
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

        static uint8_t divisor_rampa = 0;
        if (++divisor_rampa >= 50) {
            divisor_rampa = 0;
            Processar_Rampas_1kHz();
            Estop_Tick_1kHz();       // depois da rampa: com emergencia, zera o que a rampa calculou
            Sinalizacao_Tick_1kHz();
        }
    }
}

// Recuperação Inteligente de Barramento I2C
void I2C_Recuperar_Barramento(MPU_State* imu) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    uint16_t pin_scl, pin_sda;
    I2C_TypeDef* i2c_inst;

    if (imu->hi2c->Instance == I2C1) {
        pin_scl = GPIO_PIN_8; pin_sda = GPIO_PIN_9;
        i2c_inst = I2C1;
        __HAL_RCC_I2C1_CLK_ENABLE();
    } else {
        pin_scl = GPIO_PIN_10; pin_sda = GPIO_PIN_11;
        i2c_inst = I2C2;
        __HAL_RCC_I2C2_CLK_ENABLE();
    }

    HAL_I2C_DeInit(imu->hi2c);
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Pinos como saída open-drain para pulso manual
    HAL_GPIO_WritePin(GPIOB, pin_scl | pin_sda, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = pin_scl | pin_sda;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    
    for (volatile int j = 0; j < 200; j++) {}

    // 9 pulsos de clock para liberar o SDA
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, pin_scl, GPIO_PIN_RESET); for (volatile int j = 0; j < 200; j++) {}
        HAL_GPIO_WritePin(GPIOB, pin_scl, GPIO_PIN_SET);   for (volatile int j = 0; j < 200; j++) {}
    }

    // START + STOP manual
    HAL_GPIO_WritePin(GPIOB, pin_sda, GPIO_PIN_RESET); for (volatile int j = 0; j < 200; j++) {}
    HAL_GPIO_WritePin(GPIOB, pin_scl, GPIO_PIN_RESET); for (volatile int j = 0; j < 200; j++) {}
    HAL_GPIO_WritePin(GPIOB, pin_scl, GPIO_PIN_SET);   for (volatile int j = 0; j < 200; j++) {}
    HAL_GPIO_WritePin(GPIOB, pin_sda, GPIO_PIN_SET);   for (volatile int j = 0; j < 200; j++) {}

    // Retorna pinos para Alternate Function Open Drain
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    i2c_inst->CR1 |= I2C_CR1_SWRST; 
    for (volatile int j = 0; j < 200; j++) {}
    i2c_inst->CR1 &= ~I2C_CR1_SWRST;
    
    HAL_I2C_Init(imu->hi2c);
    imu_recuperacoes++;
}

bool MPU6050_Configurar(MPU_State* imu) {
    uint8_t d[2];
    if (HAL_I2C_Mem_Read(imu->hi2c, imu->i2c_addr, WHO_AM_I_REG, 1, &imu->whoami, 1, 50) != HAL_OK) {
        imu->whoami = 0;
        return false;
    }

    d[0] = PWR_MGMT_1_REG; d[1] = 0x00; HAL_I2C_Master_Transmit(imu->hi2c, imu->i2c_addr, d, 2, 50);
    d[0] = SMPLRT_DIV_REG; d[1] = 0x07; HAL_I2C_Master_Transmit(imu->hi2c, imu->i2c_addr, d, 2, 50);
    d[0] = CONFIG_REG;     d[1] = 0x03; HAL_I2C_Master_Transmit(imu->hi2c, imu->i2c_addr, d, 2, 50);
    d[0] = GYRO_CONFIG_REG;d[1] = 0x08; HAL_I2C_Master_Transmit(imu->hi2c, imu->i2c_addr, d, 2, 50);
    d[0] = ACCEL_CONFIG_REG;d[1]= 0x08; HAL_I2C_Master_Transmit(imu->hi2c, imu->i2c_addr, d, 2, 50);
    return true;
}

void MPU6050_Calibrar(MPU_State* imu) {
    if (imu->whoami == 0) return;  // IMU nao respondeu: nao perde ~5 s em timeouts no boot
    float sum_gz = 0.0f;
    uint8_t raw[14];
    int amostras = 0;
    for (int i = 0; i < 200; i++) {
        uint8_t reg = ACCEL_XOUT_H_REG;
        if (HAL_I2C_Master_Transmit(imu->hi2c, imu->i2c_addr, &reg, 1, 20) == HAL_OK &&
            HAL_I2C_Master_Receive(imu->hi2c, imu->i2c_addr, raw, 14, 20) == HAL_OK) {
            int16_t gz_raw = (int16_t)(raw[12] << 8 | raw[13]);
            sum_gz += (gz_raw / 65.5f) * (PI / 180.0f);
            amostras++;
        }
        HAL_Delay(5);
    }
    imu->gyro_z_bias = amostras > 0 ? sum_gz / amostras : 0.0f;
}

void MPU6050_Init(void) {
    HAL_Delay(100);
    
    if (!MPU6050_Configurar(&imuFront)) { I2C_Recuperar_Barramento(&imuFront); MPU6050_Configurar(&imuFront); }
    if (!MPU6050_Configurar(&imuRear))  { I2C_Recuperar_Barramento(&imuRear);  MPU6050_Configurar(&imuRear); }

    MPU6050_Calibrar(&imuFront);
    MPU6050_Calibrar(&imuRear);
}

bool MPU6050_Read(MPU_State* imu, float dt) {
    uint8_t raw[14];
    uint8_t reg = ACCEL_XOUT_H_REG;
    
    if (HAL_I2C_Master_Transmit(imu->hi2c, imu->i2c_addr, &reg, 1, 5) != HAL_OK ||
        HAL_I2C_Master_Receive(imu->hi2c, imu->i2c_addr, raw, 14, 5) != HAL_OK) {
        
        imu->gx = 0.0f; imu->gy = 0.0f; imu->gz = 0.0f;
        imu->falhas++;

        if (imu->falhas >= 25) {
            imu->falhas = 0;
            I2C_Recuperar_Barramento(imu);
            MPU6050_Configurar(imu);
        }
        return false;
    }

    imu->falhas = 0;

    imu->ax = ((int16_t)(raw[0] << 8 | raw[1]) / 8192.0f) * 9.80665f;
    imu->ay = ((int16_t)(raw[2] << 8 | raw[3]) / 8192.0f) * 9.80665f;
    imu->az = ((int16_t)(raw[4] << 8 | raw[5]) / 8192.0f) * 9.80665f;
    imu->gx = ((int16_t)(raw[8] << 8 | raw[9]) / 65.5f) * (PI / 180.0f);
    imu->gy = ((int16_t)(raw[10] << 8 | raw[11]) / 65.5f) * (PI / 180.0f);
    imu->gz = (((int16_t)(raw[12] << 8 | raw[13]) / 65.5f) * (PI / 180.0f)) - imu->gyro_z_bias;

    imu->roll = atan2f(imu->ay, imu->az);
    imu->pitch = atan2f(-imu->ax, sqrtf(imu->ay * imu->ay + imu->az * imu->az));

    imu->yaw += imu->gz * dt;
    if (imu->yaw > PI) imu->yaw -= 2.0f * PI;
    else if (imu->yaw < -PI) imu->yaw += 2.0f * PI;

    return true;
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

void Publicar_Status_IMU_USB(void) {
    if (!USB_Livre()) return;

    static char msg[128];
    int len = snprintf(msg, sizeof(msg),
                       "STATUS:F_who=0x%02X,F_fail=%lu,R_who=0x%02X,R_fail=%lu,rec=%lu\n",
                       imuFront.whoami, (unsigned long)imuFront.falhas,
                       imuRear.whoami, (unsigned long)imuRear.falhas,
                       (unsigned long)imu_recuperacoes);
    if (len > 0 && (size_t)len < sizeof(msg)) CDC_Transmit_FS((uint8_t*)msg, (uint16_t)len);
}

void Publicar_IMU_USB(MPU_State* imu) {
    if (!USB_Livre()) return;

    float cy = cosf(imu->yaw * 0.5f);
    float sy = sinf(imu->yaw * 0.5f);
    float cp = cosf(imu->pitch * 0.5f);
    float sp = sinf(imu->pitch * 0.5f);
    float cr = cosf(imu->roll * 0.5f);
    float sr = sinf(imu->roll * 0.5f);

    float qw = cr * cp * cy + sr * sp * sy;
    float qx = sr * cp * cy - cr * sp * sy;
    float qy = cr * sp * cy + sr * cp * sy;
    float qz = cr * cp * sy - sr * sp * cy;

    const float valores[10] = {qx, qy, qz, qw, imu->gx, imu->gy, imu->gz, imu->ax, imu->ay, imu->az};
    char campos[10][16];
    for (unsigned int i = 0; i < 10; i++) {
        uint32_t escala = i < 7 ? 10000U : 100U;
        unsigned int casas_decimais = i < 7 ? 4U : 2U;
        if (!Formatar_Valor_Fixo(campos[i], sizeof(campos[i]), valores[i],
                                 escala, casas_decimais)) {
            return;
        }
    }

    static char msg[128];
    int len = snprintf(msg, sizeof(msg),
                       "%s:%s,%s,%s,%s,%s,%s,%s,%s,%s,%s;\n",
                       imu->prefix, campos[0], campos[1], campos[2], campos[3], campos[4],
                       campos[5], campos[6], campos[7], campos[8], campos[9]);
    if (len > 0 && (size_t)len < sizeof(msg)) {
        CDC_Transmit_FS((uint8_t*)msg, (uint16_t)len);
    }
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
    int len = snprintf(msg, sizeof(msg), "BAT:%s,%d,%lu\n", volts, batAusente ? 2 : (batBaixa ? 1 : 0),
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
            Aplicar_Movimento(&motorFL, vFL);
            Aplicar_Movimento(&motorFR, vFR);
            Aplicar_Movimento(&motorRL, vRL);
            Aplicar_Movimento(&motorRR, vRR);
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
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_ADC1_Init();
  USB_Forcar_Reenumeracao();
  MX_USB_DEVICE_Init();

  Motores_Init();
  estopAtivo = HAL_GPIO_ReadPin(ESTOP_PORT, ESTOP_PIN) == GPIO_PIN_SET;
  estopMudou = true;
  buzzerTesteMs = 80;                   // bipe curto: firmware novo iniciou
  HAL_TIM_Base_Start_IT(&htim3);        // emergencia/LED/buzzer ja funcionam durante a calibracao das IMUs

  MPU6050_Init();

  uint32_t last_imu_time = HAL_GetTick();
  uint32_t last_status_time = HAL_GetTick();
  uint32_t last_estop_time = 0;
  uint32_t last_bat_read = 0;
  uint32_t last_bat_pub = 0;
  bool estopEnviado = false;            // ultimo valor efetivamente enviado
  bool estopPendente = true;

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

    if (!roboParado && (now - ultimoComandoValido > SERIAL_TIMEOUT_MS)) {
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

    if (now - last_imu_time >= 20) {
        float dt = (now - last_imu_time) / 1000.0f;
        if (dt > 0.1f) dt = 0.02f;
        last_imu_time = now;

        if (MPU6050_Read(&imuFront, dt)) {
            Publicar_IMU_USB(&imuFront);
        }
        HAL_Delay(1); // Breve delay para a porta serial (CDC) liberar
        if (MPU6050_Read(&imuRear, dt)) {
            Publicar_IMU_USB(&imuRear);
        }
    }

    if (now - last_status_time >= 1000 && USB_Livre()) {
        last_status_time = now;
        char escala[16];
        if (!Formatar_Valor_Fixo(escala, sizeof(escala), batEscala, 10000U, 4U)) strcpy(escala, "?");
        static char msg[160];
        int len = snprintf(msg, sizeof(msg),
                           "STATUS:F_who=0x%02X,F_fail=%lu,R_who=0x%02X,R_fail=%lu,rec=%lu,"
                           "estop_pin=%d,bat_mv=%ld,bat_escala=%s,batcfg=%d,buz_pin=%d\n",
                           imuFront.whoami, (unsigned long)imuFront.falhas,
                           imuRear.whoami, (unsigned long)imuRear.falhas,
                           (unsigned long)imu_recuperacoes,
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

static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
}

static void MX_I2C2_Init(void)
{
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK) Error_Handler();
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
  // I2C e ADC: pinos configurados no stm32f1xx_hal_msp.c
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
