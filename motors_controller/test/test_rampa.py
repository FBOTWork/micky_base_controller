"""Testes da rampa do corpo (motors_controller/rampa.py), sem ROS:  python3 -m pytest test/test_rampa.py"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from motors_controller.rampa import RampaCorpo  # noqa: E402

DT = 0.02
L = 0.41


def rodar(r, alvo, s):
    out = []
    for _ in range(int(round(s / DT))):
        out.append(r.passo(*alvo, DT))
    return out


def rodas(vx, vy, wz):
    return vx + vy + wz * L, vx - vy - wz * L, vx - vy + wz * L, vx + vy - wz * L


def test_partida_respeita_aceleracao():
    r = RampaCorpo(accel_lin=0.5)
    v = [math.hypot(a, b) for a, b, _ in rodar(r, (0.5, 0.0, 0.0), 1.5)]
    assert max(b - a for a, b in zip([0.0] + v, v)) <= 0.5 * DT + 1e-9
    assert abs(v[int(0.5 / DT) - 1] - 0.25) < 0.02   # metade do caminho em 0,5 s
    assert v[-1] == 0.5


def test_parada_usa_decel():
    r = RampaCorpo(accel_lin=0.5, decel_lin=1.0)
    rodar(r, (0.5, 0.0, 0.0), 2.0)
    v = [x for x, _, _ in rodar(r, (0.0, 0.0, 0.0), 1.0)]
    n = next(i for i, x in enumerate(v) if x == 0.0)
    assert abs((n + 1) * DT - 0.5) < 0.03   # 0,5 m/s a 1 m/s^2: 0,5 s
    assert r.parado()


def test_inversao_freia_rapido_e_acelera_devagar():
    r = RampaCorpo(accel_lin=0.5, decel_lin=1.0)
    rodar(r, (0.4, 0.0, 0.0), 2.0)
    v = [x for x, _, _ in rodar(r, (-0.4, 0.0, 0.0), 2.0)]
    zero = next(i for i, x in enumerate(v) if x <= 0.0)
    assert abs((zero + 1) * DT - 0.4) < 0.03            # freia 0,4 m/s em 0,4 s
    chega = next(i for i, x in enumerate(v) if x <= -0.4 + 1e-9)
    assert abs((chega - zero) * DT - 0.8) < 0.05         # acelera 0,4 m/s em 0,8 s


def test_direcao_mantida_em_diagonal_com_giro():
    r = RampaCorpo()
    for vx, vy, wz in rodar(r, (0.3, 0.2, 0.6), 2.0):
        if abs(vx) > 1e-6:
            assert abs(vy / vx - 0.2 / 0.3) < 1e-6
            assert abs(wz / vx - 0.6 / 0.3) < 1e-6


def test_rodas_sempre_movimento_possivel_e_sem_degrau():
    random.seed(1)
    r = RampaCorpo(accel_lin=0.5, decel_lin=1.0, accel_ang=1.5, decel_ang=3.0)
    ant = rodas(0, 0, 0)
    pior = 0.0
    for _ in range(40):
        alvo = (random.uniform(-0.5, 0.5), random.uniform(-0.5, 0.5), random.uniform(-1, 1))
        for v in rodar(r, alvo, random.uniform(0.05, 1.0)):
            w = rodas(*v)
            assert abs(w[0] + w[1] - w[2] - w[3]) < 1e-9
            pior = max(pior, max(abs(a - b) for a, b in zip(w, ant)))
            ant = w
    # pior variacao de uma roda em 20 ms: linear + giro no limite de frear
    assert pior <= (1.0 * math.sqrt(2) + 3.0 * L) * DT + 1e-6


def test_curva_de_torque_acelera_menos_rapido():
    lin, cur = RampaCorpo(accel_lin=0.5), RampaCorpo(accel_lin=0.5, fator_acel_vmax=0.4, v_ref=0.5)
    vl = rodar(lin, (0.5, 0, 0), 3.0)
    vc = rodar(cur, (0.5, 0, 0), 3.0)
    assert vc[2][0] > 0.9 * vl[2][0]          # na partida quase igual
    i = next(k for k, v in enumerate(vl) if v[0] >= 0.5)
    assert vc[i][0] < 0.5                      # mas demora mais para chegar no maximo
    assert vc[-1][0] == 0.5
