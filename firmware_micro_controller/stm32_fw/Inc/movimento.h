/**
 * Movimento da base mecanum: rampa sincronizada das 4 rodas.
 *
 * Nao usa HAL: compila no STM32 e no PC (teste em test/test_movimento.py, "make test").
 *
 * Por que sincronizada: a mecanum tem 4 rodas e 3 graus de liberdade (vx, vy, wz). As 4
 * velocidades so formam um movimento possivel se vFL + vFR = vRL + vRR. Se cada roda tem a
 * sua rampa, as rodas chegam ao alvo em tempos diferentes e no meio do caminho essa igualdade
 * quebra: um par de rodas empurra contra o outro e os roletes sao obrigados a escorregar
 * (carga extra, perda de passo). Aqui as 4 rodas andam em linha reta do valor atual ate o
 * alvo e chegam juntas; como a cinematica e linear, todo ponto intermediario continua valido.
 *
 * Ordem das rodas em todos os vetores: FL, FR, RL, RR. Velocidades em passos/s, sinal do
 * ROS (antes do invert_dir de cada driver).
 */
#ifndef MOVIMENTO_H
#define MOVIMENTO_H

#include <stdint.h>
#include <stdbool.h>

#define MOV_RODAS 4

#define PULSOS_POR_REV     1600.0f
#define VELOCIDADE_MAX     2600.0f    // passos/s por roda (0,51 m/s com roda de 5 cm). 26/11: com uma roda a
                                      // ~3200 passos/s (0,63 m/s) no movimento combinado o robo parava; acima disto
                                      // as quatro rodas sao reduzidas na mesma proporcao
/* SEM RAMPA (26/11, a pedido): a placa vai direto ao comando e para na hora; quem limita a aceleracao e o
 * planejador/teleop. Valores enormes = o alvo e atingido no mesmo tick de 1 kHz. Para voltar a ter rampa: 600
 * (0,118 m/s^2) e 2000 na parada. A briga continua zero (as 4 rodas saltam juntas para uma combinacao valida). */
#define ACELERACAO       1.0e9f       // passos/s^2: sem rampa
#define ACELERACAO_PARADA 1.0e9f     // sem rampa tambem na parada: comando zero para na hora
#define RAIO_RODA             0.05f
#define MOV_PI          3.14159265359f
#define STEPS_POR_METRO (PULSOS_POR_REV / (2.0f * MOV_PI * RAIO_RODA))

typedef struct {
    float alvo[MOV_RODAS];        // passos/s
    float atual[MOV_RODAS];       // passos/s (o que esta saindo nos pinos)
    float aceleracao;             // passos/s^2 da roda com a maior variacao
    float briga_max;              // max |FL+FR-RL-RR|/4 das velocidades atuais (passos/s)
    float briga_cmd_max;          // o mesmo para os comandos recebidos
    uint32_t saturacoes;          // comandos que passaram de VELOCIDADE_MAX (reduzidos)
} Movimento;

void Mov_Init(Movimento* m);

/* Novo alvo em m/s (vindo do ROS). Se alguma roda passa de VELOCIDADE_MAX, as quatro sao
 * reduzidas na mesma proporcao (mantem a direcao do movimento). Loop principal. */
void Mov_Comando(Movimento* m, const float v_m_s[MOV_RODAS]);

/* Para com rampa (ACELERACAO_PARADA). Loop principal. */
void Mov_Parar(Movimento* m);

/* Para na hora, sem rampa (emergencia). Pode ser chamada de interrupcao. */
void Mov_Parada_Imediata(Movimento* m);

/* Avanca a rampa (chamar a 1 kHz com dt = 0,001). */
void Mov_Tick(Movimento* m, float dt);

/* |FL + FR - RL - RR| / 4: zero para qualquer combinacao possivel das rodas. */
float Mov_Briga(const float v[MOV_RODAS]);

/* Para o teste no PC (ctypes). */
int Mov_Tamanho(void);
void Mov_Ler_Atual(const Movimento* m, float out[MOV_RODAS]);

#endif
