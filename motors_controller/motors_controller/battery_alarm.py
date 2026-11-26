#!/usr/bin/env python3
"""Sons da base no alto-falante do PC: aviso de base ligada e alarme de bateria baixa.

Base ligada: quando o STM32 comeca a mandar dados (/battery_voltage) depois de
`base_timeout_s` sem nada (no boot ou ao reconectar), toca 3 notas subindo.

Escuta /battery_low (publicado pelo inverse_kinematic a partir do STM32) e,
enquanto for true, toca 5 bipes a cada `beep_period_s` segundos.
O som e gerado uma vez em um .wav temporario e tocado com paplay
(cai para aplay se o paplay falhar).

Teste rapido do som:
  ros2 run motors_controller battery_alarm --ros-args -p test_on_start:=true
"""
import math
import os
import shutil
import struct
import subprocess
import tempfile
import wave

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, Float32


def gerar_wav(caminho, notas, volume, pausa_s=0.15, taxa=44100, silencio_inicial_s=0.3):
    """notas: lista de (freq_hz, duracao_s), separadas por pausa_s de silencio.

    silencio_inicial_s: o PulseAudio suspende a saida apos 5 s sem som (module-suspend-on-idle) e o comeco
    do som se perde enquanto ela volta; sem esse silencio os bipes curtos do alarme nao saiam."""
    amostras = bytearray(b"\x00\x00" * int(silencio_inicial_s * taxa))
    amp = int(32767 * max(0.0, min(1.0, volume)))
    rampa = int(0.005 * taxa)  # 5 ms de rampa: evita estalo
    for i, (freq_hz, dur_s) in enumerate(notas):
        n = int(dur_s * taxa)
        for k in range(n):
            env = min(1.0, k / rampa, (n - k) / rampa)
            amostras += struct.pack("<h", int(amp * env * math.sin(2 * math.pi * freq_hz * k / taxa)))
        if i < len(notas) - 1:
            amostras += b"\x00\x00" * int(pausa_s * taxa)
    with wave.open(caminho, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(taxa)
        w.writeframes(bytes(amostras))


class BatteryAlarm(Node):
    def __init__(self):
        super().__init__("battery_alarm_node")
        self.periodo = float(self.declare_parameter("beep_period_s", 5.0).value)
        freq = float(self.declare_parameter("beep_freq_hz", 2000.0).value)
        volume = float(self.declare_parameter("volume", 1.0).value)
        # antes de tocar: tira o mudo e poe a saida de audio do PC em 100%
        self.force_max_volume = bool(self.declare_parameter("force_max_volume", True).value)
        test_on_start = bool(self.declare_parameter("test_on_start", False).value)
        self.startup_sound = bool(self.declare_parameter("startup_sound", True).value)
        self.base_timeout = float(self.declare_parameter("base_timeout_s", 3.0).value)

        # 5 bipes (~1,7 s): caixas de som com economia de energia acordam com o som e perdiam um bipe curto isolado
        self.wav = self.criar_wav("alarme", [(freq, 0.2)] * 5, volume, 0.15)
        self.wav_inicio = self.criar_wav("inicio", [(1047, 0.12), (1319, 0.12), (1568, 0.25)], volume, 0.03)
        self.ultimo_dado_base = None

        self.players = [p for p in ("paplay", "aplay") if shutil.which(p)]
        if not self.players:
            self.get_logger().error("Nem paplay nem aplay encontrados: alarme sonoro desativado")
        self.proc = None
        self.silencio = None   # paplay tocando silencio enquanto o alarme esta ativo

        self.baixa = False
        self.volts = None
        self.create_subscription(
            Bool, "/battery_low", self.on_low,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float32, "/battery_voltage", self.on_volts, 10)
        self.create_timer(self.periodo, self.tick)

        if test_on_start:
            self.get_logger().info("Teste do alarme sonoro")
            self.tocar()

    @staticmethod
    def criar_wav(nome, notas, volume, pausa_s):
        fd, caminho = tempfile.mkstemp(prefix=f"micky_{nome}_", suffix=".wav")
        os.close(fd)
        gerar_wav(caminho, notas, volume, pausa_s)
        return caminho

    def on_volts(self, msg):
        self.volts = msg.data
        agora = self.get_clock().now()
        offline = (self.ultimo_dado_base is None or
                   (agora - self.ultimo_dado_base).nanoseconds / 1e9 > self.base_timeout)
        self.ultimo_dado_base = agora
        if offline:
            self.get_logger().info(f"Base conectada ({msg.data:.1f} V)")
            if self.startup_sound:
                self.tocar(self.wav_inicio)

    def on_low(self, msg):
        if msg.data and not self.baixa:
            v = f" ({self.volts:.1f} V)" if self.volts is not None else ""
            self.get_logger().warn(f"BATERIA BAIXA{v}: tocando alarme")
            self.baixa = True
            self.manter_audio_ligado(True)
            self.tocar()
        elif not msg.data and self.baixa:
            self.get_logger().info("Bateria ok: alarme desligado")
            self.baixa = False
            self.manter_audio_ligado(False)

    def manter_audio_ligado(self, ligar):
        """Toca silencio sem parar enquanto o alarme esta ativo. A placa de som do PC desliga o amplificador apos
        1 s sem som (snd_hda_intel power_save=1) e demora a religar: um bipe isolado a cada 5 s se perdia."""
        if ligar and self.silencio is None and shutil.which("paplay"):
            try:
                self.silencio = subprocess.Popen(
                    ["paplay", "--raw", "--format=s16le", "--rate=8000", "--channels=1", "/dev/zero"],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError as e:
                self.get_logger().warn(f"Nao consegui manter o audio ligado: {e}")
        elif not ligar and self.silencio is not None:
            self.silencio.terminate()
            self.silencio = None

    def tick(self):
        if self.baixa:
            self.tocar()

    def volume_maximo(self):
        if not self.force_max_volume or not shutil.which("pactl"):
            return
        for args in (["set-sink-mute", "@DEFAULT_SINK@", "0"],
                     ["set-sink-volume", "@DEFAULT_SINK@", "100%"]):
            try:
                subprocess.run(["pactl"] + args, timeout=2,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except (OSError, subprocess.SubprocessError):
                return

    def tocar(self, wav=None):
        if self.proc is not None and self.proc.poll() is None:
            return  # ainda tocando o anterior
        self.volume_maximo()
        while self.players:
            try:
                self.proc = subprocess.Popen(
                    [self.players[0]] + (["--volume=65536"] if self.players[0] == "paplay" else [])
                    + [wav or self.wav],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
            except OSError as e:
                self.get_logger().warn(f"{self.players[0]} falhou ({e}); tentando o proximo")
                self.players.pop(0)

    def destroy_node(self):
        self.manter_audio_ligado(False)
        for f in (self.wav, self.wav_inicio):
            try:
                os.remove(f)
            except OSError:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BatteryAlarm()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
