#include "movimento.h"
#include <math.h>
#include <string.h>

/* Mov_Comando/Mov_Parar rodam no loop principal e Mov_Tick no SysTick. O novo alvo e
 * calculado fora e copiado com as interrupcoes desligadas (~1 us), para o tick nunca ver
 * metade do alvo novo e metade do antigo. */
#ifdef MOV_HOST
#define SECAO_INICIO()
#define SECAO_FIM()
#else
#include "stm32f1xx.h"
#define SECAO_INICIO() uint32_t primask_ = __get_PRIMASK(); __disable_irq()
#define SECAO_FIM() __set_PRIMASK(primask_)
#endif

void Mov_Init(Movimento* m) {
    memset(m, 0, sizeof(*m));
    m->aceleracao = ACELERACAO;
}

float Mov_Briga(const float v[MOV_RODAS]) {
    return fabsf(v[0] + v[1] - v[2] - v[3]) * 0.25f;
}

static void Definir_Alvo(Movimento* m, const float alvo[MOV_RODAS], float aceleracao) {
    SECAO_INICIO();
    for (int i = 0; i < MOV_RODAS; i++) m->alvo[i] = alvo[i];
    m->aceleracao = aceleracao;
    SECAO_FIM();
}

void Mov_Comando(Movimento* m, const float v_m_s[MOV_RODAS]) {
    float alvo[MOV_RODAS];
    float maior = 0.0f;
    for (int i = 0; i < MOV_RODAS; i++) {
        alvo[i] = v_m_s[i] * STEPS_POR_METRO;
        float a = fabsf(alvo[i]);
        if (a > maior) maior = a;
    }
    if (maior > VELOCIDADE_MAX) {
        float k = VELOCIDADE_MAX / maior;
        for (int i = 0; i < MOV_RODAS; i++) alvo[i] *= k;
        m->saturacoes++;
    }
    float b = Mov_Briga(alvo);
    if (b > m->briga_cmd_max) m->briga_cmd_max = b;
    Definir_Alvo(m, alvo, ACELERACAO);
}

void Mov_Parar(Movimento* m) {
    const float zero[MOV_RODAS] = {0};
    Definir_Alvo(m, zero, ACELERACAO_PARADA);
}

void Mov_Parada_Imediata(Movimento* m) {
    for (int i = 0; i < MOV_RODAS; i++) {
        m->alvo[i] = 0.0f;
        m->atual[i] = 0.0f;
    }
}

void Mov_Tick(Movimento* m, float dt) {
    float delta[MOV_RODAS];
    float maior = 0.0f;
    for (int i = 0; i < MOV_RODAS; i++) {
        delta[i] = m->alvo[i] - m->atual[i];
        float a = fabsf(delta[i]);
        if (a > maior) maior = a;
    }
    if (maior > 0.0f) {
        float passo = m->aceleracao * dt;
        if (maior <= passo) {
            for (int i = 0; i < MOV_RODAS; i++) m->atual[i] = m->alvo[i];
        } else {
            // A roda que mais muda anda 'passo'; as outras andam na mesma proporcao
            float k = passo / maior;
            for (int i = 0; i < MOV_RODAS; i++) m->atual[i] += delta[i] * k;
        }
    }
    float b = Mov_Briga(m->atual);
    if (b > m->briga_max) m->briga_max = b;
}

int Mov_Tamanho(void) { return (int)sizeof(Movimento); }

void Mov_Ler_Atual(const Movimento* m, float out[MOV_RODAS]) {
    for (int i = 0; i < MOV_RODAS; i++) out[i] = m->atual[i];
}
