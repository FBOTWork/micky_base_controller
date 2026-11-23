# Firmware da base (STM32F103C8T6)

Projeto completo, compila sem CubeIDE. A descrição dos pinos e do protocolo serial está no topo de `Src/main.c`.

| Função | Pino |
|---|---|
| Botão de emergência NF (outro terminal no GND) | PA7 |
| Medida da bateria (ADC, 0 a 3,3 V) | PB0 |
| LED (aceso = emergência, piscando = bateria baixa) | PB1 |
| Buzzer (desativado: `BUZZER_HABILITADO 0`; o alarme toca no PC pelo nó `battery_alarm`) | PA4 |

Bateria abaixo de 10 V conta como desconectada (placa só no USB) e não dispara alarme.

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

`V_bateria = V_pino × battery_scale`. O valor atual é 21,91, medido com 40,2 V na bateria e 1835 mV no pino. Os parâmetros `battery_scale`, `battery_low_v` e `battery_ok_v` ficam em `motors_controller.launch.py`. O nó envia esses valores ao STM a cada 2 s, então não precisa regravar o firmware. Para calibrar, compare `/battery_adc_mv` com a tensão real medida no multímetro.
