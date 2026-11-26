# Firmware da base (STM32F103C8T6)

Projeto completo, compila sem CubeIDE. A descrição dos pinos e do protocolo serial está no topo de `Src/main.c`.

| Função | Pino |
|---|---|
| Botão de emergência NF (outro terminal no GND) | PA7 |
| Medida da bateria (ADC, 0 a 3,3 V) | PB0 |
| LED (aceso = emergência, piscando = bateria baixa) | PB1 |
| Buzzer (desativado: `BUZZER_HABILITADO 0`; o alarme toca no PC pelo nó `battery_alarm`) | PA4 |

Bateria abaixo de 10 V conta como desconectada (placa só no USB) e não dispara alarme.

O firmware não lê IMU: as duas MPU6050 (I2C1 em PB8/PB9 e I2C2 em PB10/PB11) foram retiradas em 2026-11-26, porque o hardware não respondia. A versão com IMU está salva em `~/micky_ws/stm32_dump/firmware_v2_com_imu_20261126.bin`.

## Tempo real e carga da CPU

| Onde | Frequência | Prioridade | O que faz |
|---|---|---|---|
| TIM3 | 50 kHz | 0 (mais alta) | Só os pulsos PUL (acumulador de fase, sem float, sem HAL) |
| SysTick | 1 kHz | mais baixa | Rampas, botão de emergência, LED/buzzer |
| Loop principal | livre | — | Comandos USB, bateria, envio das linhas |

A linha `STATUS` (1 Hz, aparece no log do `inverse_kinematic`) mostra a carga medida com o contador de ciclos (DWT):
`pul_max` = pior caso da interrupção de pulsos em ciclos de 72 MHz (precisa ficar bem abaixo de 1440 = 20 µs), `pul_cpu` e `tick_cpu` = % da CPU gasta em cada interrupção, `tick_max` = pior caso do tick de 1 kHz, `loop_hz` = voltas por segundo do loop principal, `briga_mm_s` = maior briga entre as rodas no último segundo (ver abaixo; deve ficar perto de 0), `briga_cmd_mm_s` = o mesmo nos comandos que chegaram do ROS, `sat` = comandos reduzidos por passar de `VELOCIDADE_MAX`.

## Rampa sincronizada (`Src/movimento.c`)

A mecanum tem 4 rodas e só 3 movimentos (vx, vy, wz). As 4 velocidades só formam um movimento possível se `vFL + vFR = vRL + vRR`. Quando cada roda tinha a sua rampa, as rodas chegavam ao alvo em tempos diferentes e, no meio do caminho, um par empurrava contra o outro (até 100 mm/s de escorregamento forçado nos roletes). Isso é carga extra no motor e causa perda de passo, principalmente em curva com movimento lateral.

Agora as 4 rodas mudam juntas: a roda com a maior variação usa `ACELERACAO` e as outras aceleram na proporção, para chegar ao alvo no mesmo instante. `ACELERACAO_PARADA` só vale na parada total (comando zero ou timeout). Se alguma roda passa de `VELOCIDADE_MAX`, as quatro são reduzidas na mesma proporção, o que mantém a direção do movimento.

`movimento.c` não usa HAL. O teste roda o mesmo arquivo no PC:

```bash
make test
```

O teste compara a rampa antiga com a nova em curvas, trocas de curva, degraus de joystick, saturação, emergência e 20 sequências com ruído parecido com o do MPPI. Ele falha se a rampa nova tiver briga, passar da aceleração ou da velocidade máxima, ou não parar.

## Dependências (uma vez, sem sudo)

```bash
mkdir -p ~/micky_ws/stm32_toolchain && cd ~/micky_ws/stm32_toolchain
curl -L https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/download/v15.2.1-1.1/xpack-arm-none-eabi-gcc-15.2.1-1.1-linux-x64.tar.gz | tar xz
git clone --depth 1 https://github.com/STMicroelectronics/stm32f1xx_hal_driver.git
git clone --depth 1 https://github.com/STMicroelectronics/cmsis_device_f1.git
git clone --depth 1 https://github.com/STMicroelectronics/stm32-mw-usb-device.git
git clone --depth 1 https://github.com/STMicroelectronics/cmsis-core.git
```

Para gravar, instale `stlink-tools` (`st-flash`).

## Compilar e gravar

```bash
make          # gera build/micky_base.bin
make flash    # grava pelo ST-Link
```

O número de série USB vem do UID do chip, igual ao do CubeMX. Assim a regra do udev para `/dev/stm_controller` continua funcionando.

## Calibrar a bateria

`V_bateria = V_pino × battery_scale`. O valor atual é 21,70, ajustado em dois pontos: 40,2 V com 1835 mV no pino e 32,0 V com 1487 mV. A leitura não é exatamente proporcional (o divisor tem um pequeno deslocamento), então sobra um erro de até 0,4 V nas pontas. Os parâmetros `battery_scale`, `battery_low_v` e `battery_ok_v` ficam em `motors_controller.launch.py`. O nó envia esses valores ao STM a cada 2 s, então não precisa regravar o firmware. Para calibrar, compare `/battery_adc_mv` com a tensão real medida no multímetro.
