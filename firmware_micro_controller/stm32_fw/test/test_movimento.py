#!/usr/bin/env python3
"""Teste da rampa das rodas no PC, com o MESMO movimento.c que vai para o STM32.

  make test        (compila build/host/libmovimento.so e roda este script)

Cada cenario manda twists a 20 Hz pelo mesmo caminho do robo:
  twist -> cinematica do inverse_kinematic.py (L = 0,41) -> "%.3f" -> deteccao de mudanca
  do firmware -> rampa a 1 kHz
e compara a rampa antiga (cada roda com a sua, copiada do firmware ate 2026-11-26) com a
nova (movimento.c, sincronizada).

briga = |vFL + vFR - vRL - vRR| / 4. Zero = as 4 rodas formam um movimento possivel.
Diferente de zero = um par de rodas empurra contra o outro e os roletes escorregam.
"""
import ctypes
import math
import os
import random
import re
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(AQUI, "..", "build", "host", "libmovimento.so")

def _ler_define(nome):
    """Le um #define de Inc/movimento.h (o teste sempre usa os valores do firmware)."""
    with open(os.path.join(AQUI, "..", "Inc", "movimento.h")) as f:
        m = re.search(r"#define\s+%s\s+([0-9.]+(?:[eE][+-]?[0-9]+)?)f?" % nome, f.read())
    return float(m.group(1))


PULSOS_POR_REV = _ler_define("PULSOS_POR_REV")
VELOCIDADE_MAX = _ler_define("VELOCIDADE_MAX")
ACELERACAO = _ler_define("ACELERACAO")
ACELERACAO_PARADA = _ler_define("ACELERACAO_PARADA")
RAIO_RODA = _ler_define("RAIO_RODA")
ACELERACAO_ANTIGA = 600.0   # firmware ate 2026-11-26 (rampa por roda)
SPM = PULSOS_POR_REV / (2 * math.pi * RAIO_RODA)
EPSILON_VEL = 0.001
DT = 0.001

# tolerancia da briga na rampa nova: o "%.3f" do ROS ja tira ate 0,5 mm/s de cada roda
BRIGA_TOL_MM_S = 0.6


def ik_ros(vx, vy, wz):
    """inverse_kinematic.py (o no inverte vy e wz e as formulas; o resultado e este)."""
    L = 0.41
    return (vx - vy - L * wz, vx + vy + L * wz, vx + vy - L * wz, vx - vy + L * wz)


def briga(v):
    return abs(v[0] + v[1] - v[2] - v[3]) / 4


# ---------------------------------------------------------------- rampa antiga (por roda)
class RampaAntiga:
    nome = "antiga"

    def __init__(self):
        self.alvo = [0.0] * 4
        self.atual = [0.0] * 4
        self.acc = [ACELERACAO_ANTIGA] * 4

    def comando(self, v):
        for i, x in enumerate(v):
            vp = max(-VELOCIDADE_MAX, min(VELOCIDADE_MAX, x * SPM))
            self.acc[i] = ACELERACAO_PARADA if (vp * self.atual[i] < 0 or vp == 0) else ACELERACAO_ANTIGA
            self.alvo[i] = vp

    def parar(self):
        self.comando([0.0] * 4)

    def parada_imediata(self):
        self.alvo = [0.0] * 4
        self.atual = [0.0] * 4

    def tick(self):
        for i in range(4):
            d = self.acc[i] * DT
            if abs(self.alvo[i] - self.atual[i]) <= d:
                self.atual[i] = self.alvo[i]
            elif self.alvo[i] > self.atual[i]:
                self.atual[i] += d
            else:
                self.atual[i] -= d

    def rodas(self):
        return list(self.atual)


# ---------------------------------------------------------------- rampa nova (movimento.c)
class RampaNova:
    nome = "nova"

    def __init__(self, lib):
        self.lib = lib
        self.buf = ctypes.create_string_buffer(lib.Mov_Tamanho())
        lib.Mov_Init(self.buf)

    def comando(self, v):
        self.lib.Mov_Comando(self.buf, (ctypes.c_float * 4)(*v))

    def parar(self):
        self.lib.Mov_Parar(self.buf)

    def parada_imediata(self):
        self.lib.Mov_Parada_Imediata(self.buf)

    def tick(self):
        self.lib.Mov_Tick(self.buf, ctypes.c_float(DT))

    def rodas(self):
        out = (ctypes.c_float * 4)()
        self.lib.Mov_Ler_Atual(self.buf, out)
        return list(out)


def carregar_lib():
    lib = ctypes.CDLL(LIB)
    lib.Mov_Tamanho.restype = ctypes.c_int
    for f in ("Mov_Init", "Mov_Comando", "Mov_Parar", "Mov_Parada_Imediata", "Mov_Tick", "Mov_Ler_Atual"):
        getattr(lib, f).restype = None
    return lib


# ---------------------------------------------------------------- cenarios (twist no tempo)
def degraus(*trechos):
    """trechos: (duracao_s, (vx, vy, wz)); depois do ultimo, zero."""
    def f(t):
        acc = 0.0
        for dur, tw in trechos:
            acc += dur
            if t < acc:
                return tw
        return (0.0, 0.0, 0.0)
    return f


def limitado(f, ax=0.12, ay=0.12, az=0.3):
    """Limites de aceleracao por eixo do MPPI (micky_nav2_dual.yaml)."""
    estado = [0.0, 0.0, 0.0]

    def g(t):
        alvo = f(t)
        for i, lim in enumerate((ax, ay, az)):
            d = max(-lim / 20, min(lim / 20, alvo[i] - estado[i]))
            estado[i] += d
        if all(abs(a) < 1e-9 for a in alvo) and all(abs(e) < 0.005 for e in estado):
            estado[:] = [0.0, 0.0, 0.0]
        return tuple(estado)
    return g


def mppi_ruidoso(seed):
    rnd = random.Random(seed)
    ruido = [0.0, 0.0, 0.0]
    base = (rnd.uniform(0.1, 0.35), rnd.uniform(-0.1, 0.1), rnd.uniform(-0.45, 0.45))

    def f(t):
        if t >= 8:
            return (0.0, 0.0, 0.0)
        for i, s in enumerate((0.05, 0.04, 0.12)):
            ruido[i] = 0.6 * ruido[i] + rnd.gauss(0, s)
        return (max(-0.3, min(0.4, base[0] + ruido[0])), max(-0.2, min(0.2, base[1] + ruido[1])),
                max(-0.5, min(0.5, base[2] + ruido[2])))
    return limitado(f)


CENARIOS = {
    "reto": (limitado(degraus((6, (0.3, 0, 0)))), 9),
    "giro no lugar": (limitado(degraus((6, (0, 0, 0.5)))), 9),
    "curva vx+wz": (limitado(degraus((6, (0.3, 0, 0.4)))), 9),
    "curva + lateral": (limitado(degraus((6, (0.3, 0.1, 0.4)))), 9),
    "troca de curva": (limitado(degraus((3, (0.3, 0, 0.4)), (3, (0.3, 0.1, -0.4)), (3, (0.2, -0.15, 0.3)))), 12),
    "degrau sem limite (joystick)": (degraus((2, (0.3, 0.15, 0.5)), (2, (-0.2, 0.1, -0.5))), 7),
    "saturacao (roda > max)": (degraus((4, (0.5, 0.2, 0.6))), 7),
}
for s in range(1, 21):
    CENARIOS["mppi ruidoso #%d" % s] = (mppi_ruidoso(s), 10)


# ---------------------------------------------------------------- simulacao
def simular(rampa, twist_de_t, duracao, parada_imediata_em=None):
    """Mesmo fluxo de Processar_Velocidades no firmware."""
    ultimo = [0.0] * 4
    parado = True
    passos_cmd = 50  # 20 Hz
    briga_max = 0.0
    briga_soma = 0.0
    acel_max = 0.0
    acel_max_movendo = 0.0
    vel_max = 0.0
    ant = [0.0] * 4
    n = int(duracao / DT)
    alvo_final = None
    parou_em = None
    for k in range(n):
        t = k * DT
        if parada_imediata_em is not None and abs(t - parada_imediata_em) < DT / 2:
            rampa.parada_imediata()
            parado = True
            ultimo = [0.0] * 4
            twist_de_t = lambda _t: (0.0, 0.0, 0.0)  # noqa: E731
        if k % passos_cmd == 0:
            v = [float("%.3f" % x) for x in ik_ros(*twist_de_t(t))]
            mudou = any(abs(a - b) > EPSILON_VEL for a, b in zip(v, ultimo)) or parado
            if mudou:
                if all(x == 0.0 for x in v):
                    rampa.parar()
                    parado = True
                else:
                    rampa.comando(v)
                    parado = False
                ultimo = v
            alvo_final = v
        rampa.tick()
        r = rampa.rodas()
        b = briga(r)
        briga_max = max(briga_max, b)
        briga_soma += b
        a = max(abs(x - y) for x, y in zip(r, ant)) / DT
        acel_max = max(acel_max, a)
        if not parado:
            acel_max_movendo = max(acel_max_movendo, a)
        vel_max = max(vel_max, max(abs(x) for x in r))
        movendo = any(abs(x) > 1e-3 for x in r)
        if movendo:
            parou_em = None
        elif parou_em is None:
            parou_em = t
        ant = r
    return {
        "parou_em": parou_em,
        "briga_max": 1000 * briga_max / SPM,
        "briga_media": 1000 * briga_soma / n / SPM,
        "acel_max": acel_max,
        "acel_max_movendo": acel_max_movendo,
        "vel_max": vel_max,
        "final": ant,
        "alvo_final": alvo_final,
    }


def main():
    lib = carregar_lib()
    falhas = []

    print("%-30s | %22s | %22s | %-16s | %s" % ("cenario", "antiga: briga max/med", "nova: briga max/med",
                                                  "parou (ant/nova)", "nova: acel max (passos/s2)"))
    print("-" * 130)
    pior_antiga = 0.0
    for nome, (f, dur) in CENARIOS.items():
        dur += 8  # folga: o limitador do MPPI e a rampa de 600 passos/s2 levam alguns segundos para parar
        a = simular(RampaAntiga(), f, dur)
        # os cenarios guardam estado (limitador, ruido): recria para a rampa nova
        f2, _ = recriar(nome)
        n = simular(RampaNova(lib), f2, dur)
        pior_antiga = max(pior_antiga, a["briga_max"])
        print("%-30s | %10.1f / %6.1f mm/s | %10.2f / %6.2f mm/s | %5.1f / %5.1f s  | %6.0f (movendo %4.0f)" % (
            nome, a["briga_max"], a["briga_media"], n["briga_max"], n["briga_media"],
            a["parou_em"] or -1, n["parou_em"] or -1, n["acel_max"], n["acel_max_movendo"]))

        if n["briga_max"] > BRIGA_TOL_MM_S:
            falhas.append("%s: briga %.2f mm/s na rampa nova" % (nome, n["briga_max"]))
        if n["acel_max_movendo"] > ACELERACAO * 1.001:
            falhas.append("%s: roda acelerou %.0f passos/s2 andando (max %.0f)" % (nome, n["acel_max_movendo"], ACELERACAO))
        if n["acel_max"] > ACELERACAO_PARADA * 1.001:
            falhas.append("%s: roda acelerou %.0f passos/s2 (max %.0f)" % (nome, n["acel_max"], ACELERACAO_PARADA))
        if n["vel_max"] > VELOCIDADE_MAX * 1.0001:
            falhas.append("%s: roda a %.0f passos/s (max %.0f)" % (nome, n["vel_max"], VELOCIDADE_MAX))
        if any(abs(x) > 1e-3 for x in n["final"]):
            falhas.append("%s: nao parou no fim (%s)" % (nome, n["final"]))

    # Saturacao: as quatro rodas reduzidas na mesma proporcao (direcao do movimento mantida)
    lib2 = RampaNova(lib)
    cmd = ik_ros(0.5, 0.2, 0.6)
    lib2.comando([float("%.3f" % x) for x in cmd])
    for _ in range(int(1000 * VELOCIDADE_MAX / ACELERACAO) + 1000):   # tempo para chegar a VELOCIDADE_MAX
        lib2.tick()
    r = lib2.rodas()
    k = VELOCIDADE_MAX / max(abs(x) * SPM for x in cmd)
    esperado = [x * SPM * k for x in cmd]
    erro = max(abs(a - b) for a, b in zip(r, esperado))
    print("\nsaturacao: comando %s m/s -> rodas %s passos/s (esperado %s)" % (
        ["%.3f" % x for x in cmd], ["%.0f" % x for x in r], ["%.0f" % x for x in esperado]))
    if erro > 2.0:
        falhas.append("saturacao nao proporcional (erro %.1f passos/s)" % erro)

    # Emergencia no meio de uma curva: zera na hora
    n = simular(RampaNova(lib), limitado(degraus((6, (0.3, 0.1, 0.4)))), 6, parada_imediata_em=3.0)
    print("emergencia aos 3 s: rodas no fim = %s" % ["%.0f" % x for x in n["final"]])
    if any(x != 0.0 for x in n["final"]):
        falhas.append("emergencia nao zerou as rodas")

    print("\npior briga da rampa antiga: %.1f mm/s" % pior_antiga)
    if falhas:
        print("\nFALHOU:")
        for f in falhas:
            print("  -", f)
        sys.exit(1)
    print("OK: rampa nova sem briga (< %.1f mm/s), aceleracao e velocidade dentro dos limites" % BRIGA_TOL_MM_S)


def recriar(nome):
    """Recria o cenario (mesma seed) para a segunda rampa partir do mesmo estado."""
    if nome.startswith("mppi ruidoso #"):
        return mppi_ruidoso(int(nome.split("#")[1])), None
    tabela = {
        "reto": limitado(degraus((6, (0.3, 0, 0)))),
        "giro no lugar": limitado(degraus((6, (0, 0, 0.5)))),
        "curva vx+wz": limitado(degraus((6, (0.3, 0, 0.4)))),
        "curva + lateral": limitado(degraus((6, (0.3, 0.1, 0.4)))),
        "troca de curva": limitado(degraus((3, (0.3, 0, 0.4)), (3, (0.3, 0.1, -0.4)), (3, (0.2, -0.15, 0.3)))),
        "degrau sem limite (joystick)": degraus((2, (0.3, 0.15, 0.5)), (2, (-0.2, 0.1, -0.5))),
        "saturacao (roda > max)": degraus((4, (0.5, 0.2, 0.6))),
    }
    return tabela[nome], None


if __name__ == "__main__":
    main()
