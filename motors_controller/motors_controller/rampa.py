"""Rampa de velocidade do corpo (vx, vy, wz), antes da cinematica inversa. Sem ROS, para testar no PC.

Os motores de passo nao tem torque para ir de parado a velocidade maxima de uma vez: perdem passo. A rampa fica
aqui, e nao no firmware nem por roda, porque:
  - todo comando passa pelo inverse_kinematic (teleop, Nav2 + collision_monitor, scripts);
  - no corpo, vx, vy e wz andam juntos em linha reta ate o alvo (chegam no mesmo instante). A direcao do movimento
    se mantem e as 4 rodas continuam formando um movimento possivel (vFL + vFR = vRL + vRR): sem briga entre rodas.

Acelerar e frear tem limites separados. Frear vale quando o alvo e menor que a velocidade atual ou aponta para o
outro lado (inversao: freia ate zero com o limite de frear e depois acelera com o de acelerar).

fator_acel_vmax < 1 da a "curva" de torque: a aceleracao cai linearmente com a velocidade, do valor cheio parado ate
accel * fator_acel_vmax em v_ref (o motor de passo tem mais torque devagar). 1.0 = rampa linear (trapezio).
"""
import math


class RampaCorpo:
    def __init__(self, accel_lin=0.5, decel_lin=1.0, accel_ang=1.5, decel_ang=3.0, fator_acel_vmax=1.0, v_ref=0.5):
        self.accel_lin = accel_lin
        self.decel_lin = decel_lin
        self.accel_ang = accel_ang
        self.decel_ang = decel_ang
        self.fator_acel_vmax = fator_acel_vmax
        self.v_ref = v_ref
        self.vx = self.vy = self.wz = 0.0

    def zerar(self):
        self.vx = self.vy = self.wz = 0.0

    def parado(self):
        return self.vx == 0.0 and self.vy == 0.0 and self.wz == 0.0

    def _fator_torque(self, v):
        f = min(max(self.fator_acel_vmax, 0.05), 1.0)
        return 1.0 - (1.0 - f) * min(abs(v) / self.v_ref, 1.0) if self.v_ref > 0 else 1.0

    def passo(self, ax, ay, aw, dt):
        """Anda a velocidade atual em direcao ao alvo (ax, ay, aw) por dt segundos. @return (vx, vy, wz)."""
        if dt <= 0.0:
            return self.vx, self.vy, self.wz
        dx, dy, dw = ax - self.vx, ay - self.vy, aw - self.wz
        dlin = math.hypot(dx, dy)
        if dlin < 1e-9 and abs(dw) < 1e-9:
            self.vx, self.vy, self.wz = ax, ay, aw
            return self.vx, self.vy, self.wz

        v = math.hypot(self.vx, self.vy)
        freando_lin = (math.hypot(ax, ay) < v - 1e-9) or (self.vx * ax + self.vy * ay < 0.0)
        a_lin = self.decel_lin if freando_lin else self.accel_lin * self._fator_torque(v)
        freando_ang = abs(aw) < abs(self.wz) - 1e-9 or self.wz * aw < 0.0
        a_ang = self.decel_ang if freando_ang else self.accel_ang

        # tempo que cada parte levaria no seu limite; as duas andam juntas no ritmo da mais lenta
        t = max(dlin / a_lin if a_lin > 0 else 0.0, abs(dw) / a_ang if a_ang > 0 else 0.0)
        if t <= dt:
            self.vx, self.vy, self.wz = ax, ay, aw
        else:
            k = dt / t
            self.vx += dx * k
            self.vy += dy * k
            self.wz += dw * k
        return self.vx, self.vy, self.wz
