#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32
from rclpy.qos import QoSProfile, DurabilityPolicy
import serial
import os
import glob
import time
import math

from motors_controller.rampa import RampaCorpo


class InverseKinematic(Node):
    serial_erro = False

    def __init__(self):
        super().__init__("inverse_kinematic_node")

        self.CMD_TIMEOUT_S = 0.5
        self.last_cmd_time = self.get_clock().now()
        self.stop_sent = True

        distancia_entre_eixos = 0.41
        bitola = 0.41

        self.lx = distancia_entre_eixos / 2.0
        self.ly = bitola / 2.0
        self.L = self.lx + self.ly

        self.KP_YAW = 2.0
        self.KI_YAW = 0.1
        self.KD_YAW = 0.05
        self.YAW_INTEGRAL_LIMIT = 1.0
        self.VW_LOCK_THRESHOLD = 0.02
        self.VW_TURN_OVERRIDE_THRESHOLD = 0.25
        self.YAW_ERROR_DEADBAND = 0.015
        self.IMU_WARMUP_S = 2.0
        self.IMU_TIMEOUT_S = 0.25
        self.imu_first_sample_time = None
        self.last_imu_time = None
        self.imu_valid = False
        self.imu_rx_buffer = bytearray()
        self.IMU_RX_BUFFER_LIMIT = 2048
        self.imu_ultima_amostra = {"IMU_F": None, "IMU_R": None}
        self.imu_ultimo_tempo = {"IMU_F": None, "IMU_R": None}
        self.imu_nova_amostra = False

        self.current_yaw = 0.0
        self.target_heading = 0.0
        self.heading_locked = False
        self.yaw_integral = 0.0
        self.yaw_last_error = 0.0

        self.KP_VX = 0.8
        self.KI_VX = 0.3
        self.VX_INTEGRAL_LEAK = 0.95
        self.VX_INTEGRAL_LIMIT = 0.3
        self.VX_CORRECTION_LIMIT = 0.15
        self.VY_STRAFE_THRESHOLD = 0.05
        self.VX_INTENT_THRESHOLD = 0.02
        self.ACCEL_LOWPASS_ALPHA = 0.15
        self.BUMP_Z_THRESHOLD = 2.0
        self.GRAVITY = 9.81

        self.accel_x_filtered = 0.0
        self.vx_integral = 0.0
        self.strafe_locked = False

        self.calibrating_accel = True
        self.accel_calib_samples = []
        self.ACCEL_CALIB_SAMPLES_N = 50
        self.accel_x_bias = 0.0

        self.declare_parameter("motor_port", "/dev/stm_controller")
        self.declare_parameter("motor_baud", 115200)
        self.declare_parameter("imu_front_frame_id", "imu_front_link")
        self.declare_parameter("imu_rear_frame_id", "imu_rear_link")
        # bateria: V_bateria = V_pino_PB0 * battery_scale (calibrado: 40,2 V -> 1835 mV e 32,0 V -> 1487 mV no pino)
        self.declare_parameter("battery_scale", 21.70)
        self.declare_parameter("battery_low_v", 36.0)   # abaixo disso (por 5 s): buzzer + LED piscando
        self.declare_parameter("battery_ok_v", 37.0)    # acima disso (por 5 s): alarme desliga
        # rampa de velocidade do corpo (motors_controller/rampa.py), antes da cinematica inversa. Mudam com
        # ros2 param set /inverse_kinematic_node <nome> <valor>, sem reiniciar.
        self.declare_parameter("rampa_habilitada", True)
        self.declare_parameter("accel_lin", 0.5)    # m/s^2 acelerando (0 a 0,5 m/s em 1 s)
        self.declare_parameter("decel_lin", 1.0)    # m/s^2 freando (de 0,5 m/s para em ~12 cm)
        self.declare_parameter("accel_ang", 1.5)    # rad/s^2
        self.declare_parameter("decel_ang", 3.0)    # rad/s^2
        self.declare_parameter("fator_acel_vmax", 1.0)  # < 1: aceleracao cai com a velocidade (curva de torque)
        self.declare_parameter("rampa_hz", 50.0)

        motor_port = self.get_parameter("motor_port").get_parameter_value().string_value
        motor_baud = self.get_parameter("motor_baud").get_parameter_value().integer_value
        self.imu_frame_ids = {
            "IMU_F": self.get_parameter("imu_front_frame_id").get_parameter_value().string_value,
            "IMU_R": self.get_parameter("imu_rear_frame_id").get_parameter_value().string_value,
        }

        self.motor_serial = self.open_serial(self.find_serial_port(motor_port), motor_baud)
        self.get_logger().info(f"Motor (STM32) conectado em {self.motor_serial.port} a {motor_baud} bps")

        self.rampa = RampaCorpo()
        self.alvo = (0.0, 0.0, 0.0)   # ultimo /cmd_vel (vx, vy, wz no padrao ROS)
        self.last_tick_time = self.get_clock().now()
        self.subscription = self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_callback, 10)
        self.imu_publishers = {
            "IMU_F": self.create_publisher(Imu, "/imu/front/data_raw", 10),
            "IMU_R": self.create_publisher(Imu, "/imu/rear/data_raw", 10),
        }

        # transient_local: quem inscrever depois ja recebe o estado atual do botao
        self.estop = None
        self.estop_pub = self.create_publisher(
            Bool, "/emergency_stop", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # bateria medida pela STM (PB0): tensao em V e alarme (limites/histerese aplicados no firmware)
        self.battery_low = None
        self.battery_cfg = "BATCFG:{:.4f},{:.2f},{:.2f}\n".format(
            self.get_parameter("battery_scale").value,
            self.get_parameter("battery_low_v").value,
            self.get_parameter("battery_ok_v").value)
        self.battery_pub = self.create_publisher(Float32, "/battery_voltage", 10)
        self.battery_adc_pub = self.create_publisher(Float32, "/battery_adc_mv", 10)  # tensao crua no pino, para calibrar
        self.battery_low_pub = self.create_publisher(
            Bool, "/battery_low", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.watchdog_timer = self.create_timer(0.1, self.watchdog_check)
        self.rampa_timer = self.create_timer(1.0 / self.get_parameter("rampa_hz").value, self.rampa_tick)
        self.imu_read_timer = self.create_timer(0.02, self.read_imu_serial)
        # reenvia a calibracao da bateria (o STM perde ao resetar/reconectar)
        self.battery_cfg_timer = self.create_timer(2.0, self.send_battery_cfg)
        self.send_battery_cfg()

    def find_serial_port(self, preferred_port):
        self.get_logger().info(f"Aguardando a porta {preferred_port} conectar...")
        while rclpy.ok():
            if preferred_port and os.path.exists(preferred_port):
                return preferred_port
            time.sleep(1)
        raise SystemExit

    def open_serial(self, port, baud):
        while rclpy.ok():
            try:
                conn = serial.Serial(port, baud, timeout=0)
                conn.setDTR(False)
                conn.setRTS(False)
                time.sleep(2)
                conn.reset_input_buffer()
                return conn
            except Exception:
                time.sleep(1)
                port = self.find_serial_port(port)
        raise SystemExit

    def reconectar_serial(self):
        # STM32 re-enumerou na USB: reabre a porta em vez de derrubar o no
        port, baud = self.motor_serial.port, self.motor_serial.baudrate
        try:
            self.motor_serial.close()
        except Exception:
            pass
        self.imu_rx_buffer = bytearray()
        self.imu_valid = False
        self.get_logger().warn("Serial do STM32 caiu; reconectando...")
        self.motor_serial = self.open_serial(self.find_serial_port(port), baud)
        self.serial_erro = False
        self.get_logger().info(f"STM32 reconectado em {self.motor_serial.port}")

    def read_imu_serial(self):
        if self.serial_erro:
            self.reconectar_serial()
            return
        try:
            available = self.motor_serial.in_waiting
            if available:
                self.imu_rx_buffer.extend(self.motor_serial.read(available))

            while b"\n" in self.imu_rx_buffer:
                raw_line, _, remainder = self.imu_rx_buffer.partition(b"\n")
                self.imu_rx_buffer = bytearray(remainder)
                line = raw_line.decode("utf-8", errors="ignore").strip()
                if line:
                    self.process_imu_line(line)

            if self.imu_nova_amostra:
                self.imu_nova_amostra = False
                self.atualizar_yaw_fundido()

            if len(self.imu_rx_buffer) > self.IMU_RX_BUFFER_LIMIT:
                self.imu_rx_buffer.clear()
                self.get_logger().warn("Buffer serial da IMU excedeu o limite; dados descartados.")
        except (serial.SerialException, OSError) as exc:
            self.imu_valid = False
            self.get_logger().warn(f"Erro lendo IMU pela serial do STM32: {exc}", throttle_duration_sec=5.0)
            self.serial_erro = True

    def process_imu_line(self, line):
        if line.startswith("STATUS:"):
            self.get_logger().info(f"STM32 {line}", throttle_duration_sec=5.0)
            return

        if line.startswith("ESTOP:"):
            ativo = line.endswith("1")
            if ativo != self.estop:  # None no inicio: sempre publica o primeiro estado
                self.estop = ativo
                self.estop_pub.publish(Bool(data=ativo))
                self.get_logger().warn("EMERGENCIA ACIONADA" if ativo else "Emergencia liberada")
                self.heading_locked = False
            return

        if line.startswith("BAT:"):
            try:
                campos = line[4:].split(",")
                volts, alarme = campos[0], campos[1]
                self.battery_pub.publish(Float32(data=float(volts)))
                if len(campos) > 2:
                    self.battery_adc_pub.publish(Float32(data=float(campos[2])))
                estado = alarme.strip()
                baixa = estado == "1"
            except (ValueError, IndexError):
                self.get_logger().warn(f"Linha de bateria invalida: {line}", throttle_duration_sec=5.0)
                return
            if estado == "3":  # firmware com BATERIA_HABILITADA 0: sem medida, nunca baixa
                if not getattr(self, "battery_disabled", False):
                    self.battery_disabled = True
                    self.get_logger().info("Medidor de bateria desativado no firmware (BATERIA_HABILITADA 0)")
                    self.battery_low = False
                    self.battery_low_pub.publish(Bool(data=False))
                return
            ausente = estado == "2"  # STM le < 10 V: bateria desconectada (so USB)
            if ausente != getattr(self, "battery_absent", None):
                self.battery_absent = ausente
                if ausente:
                    self.get_logger().warn(f"Bateria desconectada ({volts} V no ADC)")
                else:
                    self.get_logger().info(f"Bateria conectada ({volts} V)")
            if baixa != self.battery_low:  # None no inicio: sempre publica o primeiro estado
                self.battery_low = baixa
                self.battery_low_pub.publish(Bool(data=baixa))
                if not ausente:
                    self.get_logger().warn(f"BATERIA BAIXA ({volts} V)" if baixa else f"Bateria ok ({volts} V)")
            return

        prefixo, separador, payload = line.partition(":")
        if not separador or prefixo not in self.imu_publishers:
            return

        parts = payload.replace(";", "").strip().split(",")
        if len(parts) != 10:
            self.get_logger().warn(f"Linha de IMU inválida: {line}", throttle_duration_sec=5.0)
            return

        try:
            data = [float(value) for value in parts]
        except ValueError:
            self.get_logger().warn(f"Valores inválidos na linha da IMU: {line}", throttle_duration_sec=5.0)
            return

        if not all(math.isfinite(value) for value in data):
            self.get_logger().warn(f"Valores não finitos na linha da IMU: {line}", throttle_duration_sec=5.0)
            return

        quaternion = self.normalizar_quaternion(*data[:4])
        if quaternion is None:
            return
        data[:4] = quaternion

        self.imu_ultima_amostra[prefixo] = data
        self.imu_ultimo_tempo[prefixo] = self.get_clock().now()
        self.imu_nova_amostra = True
        self.imu_publishers[prefixo].publish(self.montar_msg_imu(data, self.imu_frame_ids[prefixo]))

    def montar_msg_imu(self, data, frame_id):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = data[:4]
        msg.orientation_covariance = [
            0.05, 0.0, 0.0,
            0.0, 0.05, 0.0,
            0.0, 0.0, 0.30,
        ]
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = data[4:7]
        msg.angular_velocity_covariance = [
            0.02, 0.0, 0.0,
            0.0, 0.02, 0.0,
            0.0, 0.0, 0.02,
        ]
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = data[7:10]
        msg.linear_acceleration_covariance = [
            0.04, 0.0, 0.0,
            0.0, 0.04, 0.0,
            0.0, 0.0, 0.04,
        ]
        return msg

    def atualizar_yaw_fundido(self):
        # Média circular do yaw das IMUs com amostra recente; se uma cair, segue só com a outra
        now = self.get_clock().now()
        yaws = []
        for prefixo, tempo in self.imu_ultimo_tempo.items():
            if tempo is None or (now - tempo).nanoseconds / 1e9 > self.IMU_TIMEOUT_S:
                continue
            qx, qy, qz, qw = self.imu_ultima_amostra[prefixo][:4]
            yaws.append(math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy * qy + qz * qz),
            ))
        if not yaws:
            return

        self.current_yaw = math.atan2(
            sum(math.sin(yaw) for yaw in yaws),
            sum(math.cos(yaw) for yaw in yaws),
        )
        if self.imu_first_sample_time is None:
            self.imu_first_sample_time = now
        self.last_imu_time = now
        self.imu_valid = True

    @staticmethod
    def normalizar_angulo(angulo):
        return math.atan2(math.sin(angulo), math.cos(angulo))

    @staticmethod
    def normalizar_quaternion(qx, qy, qz, qw):
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if not math.isfinite(norm) or norm < 1e-9:
            return None
        return qx / norm, qy / norm, qz / norm, qw / norm

    def cinematica_inversa(self, vx, vy, vw):
        L = self.L
        v_fl = vx + vy + (vw * L)
        v_fr = vx - vy - (vw * L)
        v_rl = vx - vy + (vw * L)
        v_rr = vx + vy - (vw * L)
        return v_fl, v_fr, v_rl, v_rr

    def send_battery_cfg(self):
        if self.serial_erro:
            return
        try:
            self.motor_serial.write(self.battery_cfg.encode("utf-8"))
        except Exception as e:
            self.get_logger().warn(f"Erro enviando calibracao da bateria: {e}")
            self.serial_erro = True

    def send_serial(self, v_fl, v_fr, v_rl, v_rr):
        comando = f"{v_fl:.3f},{v_fr:.3f},{v_rl:.3f},{v_rr:.3f}\n"
        try:
            self.motor_serial.write(comando.encode("utf-8"))
        except Exception as e:
            self.get_logger().warn(f"Erro na serial do motor: {e}")
            self.serial_erro = True

    def calcular_correcao_heading(self, vw_comandado, dt):
        imu_pronta = (
            self.imu_first_sample_time is not None
            and self.last_imu_time is not None
            and (self.get_clock().now() - self.imu_first_sample_time).nanoseconds / 1e9 >= self.IMU_WARMUP_S
            and (self.get_clock().now() - self.last_imu_time).nanoseconds / 1e9 <= self.IMU_TIMEOUT_S
        )

        if not imu_pronta or not self.imu_valid:
            self.heading_locked = False
            self.yaw_integral = 0.0
            self.yaw_last_error = 0.0
            return vw_comandado

        if abs(vw_comandado) > self.VW_TURN_OVERRIDE_THRESHOLD:
            self.heading_locked = False
            self.yaw_integral = 0.0
            self.yaw_last_error = 0.0
            return vw_comandado

        if not self.heading_locked:
            self.target_heading = self.current_yaw
            self.heading_locked = True
            self.yaw_integral = 0.0
            self.yaw_last_error = 0.0

        erro = self.normalizar_angulo(self.current_yaw - self.target_heading)
        if abs(erro) < self.YAW_ERROR_DEADBAND:
            erro = 0.0

        self.yaw_integral += erro * dt
        self.yaw_integral = max(-self.YAW_INTEGRAL_LIMIT, min(self.YAW_INTEGRAL_LIMIT, self.yaw_integral))

        derivada = (erro - self.yaw_last_error) / dt if dt > 0 else 0.0
        self.yaw_last_error = erro

        return (self.KP_YAW * erro) + (self.KI_YAW * self.yaw_integral) + (self.KD_YAW * derivada)

    def cmd_vel_callback(self, msg):
        """So guarda o alvo; quem manda para a placa e o rampa_tick (50 Hz)."""
        if self.estop:
            return  # o STM32 ja parou e ignora comandos; nao acumula estado de heading
        self.last_cmd_time = self.get_clock().now()
        self.alvo = (msg.linear.x, msg.linear.y, msg.angular.z)

    def atualizar_rampa_params(self):
        p = self.get_parameter
        r = self.rampa
        r.accel_lin, r.decel_lin = p("accel_lin").value, p("decel_lin").value
        r.accel_ang, r.decel_ang = p("accel_ang").value, p("decel_ang").value
        r.fator_acel_vmax = p("fator_acel_vmax").value

    def rampa_tick(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick_time).nanoseconds / 1e9
        dt = dt if 0.0 < dt < 0.5 else 0.02
        self.last_tick_time = now

        if self.estop:
            # placa parada pelo botao: ao soltar, recomeca do zero
            self.rampa.zerar()
            self.alvo = (0.0, 0.0, 0.0)
            self.stop_sent = True
            self.heading_locked = False
            return

        if self.get_parameter("rampa_habilitada").value:
            self.atualizar_rampa_params()
            vx, vy, wz = self.rampa.passo(*self.alvo, dt)
        else:
            vx, vy, wz = self.alvo
            self.rampa.vx, self.rampa.vy, self.rampa.wz = vx, vy, wz

        if vx == 0.0 and vy == 0.0 and wz == 0.0:
            if self.stop_sent:
                return  # ja parado e avisado: nao fica mandando zero
            self.heading_locked = False
            self.stop_sent = True
            self.send_serial(0.0, 0.0, 0.0, 0.0)
            return

        self.stop_sent = False
        vw_effective = self.calcular_correcao_heading(-wz, dt)
        self.send_serial(*self.cinematica_inversa(vx, -vy, vw_effective))

    def watchdog_check(self):
        # /cmd_vel parou de chegar: alvo zero, a rampa freia (decel_lin). O timeout de 500 ms da placa so age se
        # este no travar, porque o rampa_tick segue mandando.
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if elapsed > self.CMD_TIMEOUT_S and self.alvo != (0.0, 0.0, 0.0):
            self.get_logger().warn("Watchdog: Sinal de /cmd_vel perdido. Freando ate parar.")
            self.alvo = (0.0, 0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = InverseKinematic()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_serial(0.0, 0.0, 0.0, 0.0)
        node.motor_serial.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()