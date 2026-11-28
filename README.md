# Sistemas Embarcados para Veículos Aéreos

Este repositório contém o trabalho final da disciplina de Sistemas Embarcados para Veículos Aéreos da Escola de Engenharia de São Carlos (EESC-USP). O firmware de quadricóptero YMFC-AL (baseado em Arduino Uno com microcontrolador ATmega328P e sensor MPU-6050) foi utilizado como base para o desenvolvimento do projeto.

---

## Integrantes

| Integrante | Nº USP |
| --- | --- |
| Pedro Augusto Codognhoto dos Santos | 13679120 |
| Felipe da Silva Rimena | 15451206 |
| Gabriel Prager de Melo Vieira | 15453765 |
| Antonio Augusto dos Santos Daneze | 14558993 |

---

## Contribuições

| Área | Alterações e Melhorias |
| --- | --- |
| **Organização do projeto** | Cada sketch foi alocado em sua própria pasta, em conformidade com o padrão oficial da Arduino IDE e permitindo compilação direta via `arduino-cli`. |
| **Segurança e Failsafe** | Implementação de detecção de perda de sinal de rádio (timeout de 100 ms) com nivelamento automático (*auto-level*) e rampa suave de descida e desarme, além de bloqueio de arme sem sinal. |
| **Robustez do Barramento I²C** | Ativação do timeout na biblioteca `Wire`, checagem do retorno de `Wire.requestFrom()` e proteção contra laços bloqueantes infinitos, desarmando com segurança em caso de falha de sensor no ar. |
| **Controle de Voo (PID)** | Termo derivativo calculado sobre a medição (*Derivative on Measurement*) para eliminar o *derivative kick*, *Anti-windup* com *clamping* condicional e trava de integração no solo (*ground idle clamping*). |
| **Sistemas Embarcados de Baixo Nível** | Leitura atômica de 16 bits de variáveis compartilhadas com a interrupção `PCINT0_vect` contra *data tearing*, filtragem de pulsos válidos (900–2100 µs) e definição de constantes nomeadas com fundamentação física. |
| **Diagnóstico de Calibração (EEPROM)** | Criação de um sketch independente para validar integridade, limites dos canais, mapeamento de eixos e endereço do sensor gravados na EEPROM, validado com 9 cenários no emulador AVR8js. |
| **Estimativa de Atitude** | Comparação em bancada e simulação entre o Filtro Complementar original do YMFC-AL e um Filtro de Kalman Adaptativo com rejeição de acelerações espúrias. |

---

## Estrutura do Repositório

O projeto é composto por cinco sketches independentes para Arduino Uno:

- [`YMFC-AL_setup/`](YMFC-AL_setup/YMFC-AL_setup.ino): Mede os pulsos do transmissor de rádio, calibra o giroscópio e grava os dados na EEPROM.
- [`YMFC-AL_esc_calibrate/`](YMFC-AL_esc_calibrate/YMFC-AL_esc_calibrate.ino): Calibra os ESCs, verifica sentidos de rotação dos motores, mede vibrações e exibe atitude estimada.
- [`YMFC-AL_Flight_controller/`](YMFC-AL_Flight_controller/YMFC-AL_Flight_controller.ino): Controlador de voo em tempo real (PID a 250 Hz, auto-level, failsafe e proteções de hardware).
- [`YMFC-AL_eeprom_diagnostics/`](YMFC-AL_eeprom_diagnostics/YMFC-AL_eeprom_diagnostics.ino): Utilitário de diagnóstico que lê e audita a calibração da EEPROM via serial (57600 baud).
- [`YMFC-AL_attitude_benchmark/`](YMFC-AL_attitude_benchmark/YMFC-AL_attitude_benchmark.ino): Estudo comparativo entre o Filtro Complementar e o Filtro de Kalman Adaptativo com dados sintéticos.

---

## Compilação

Com cada sketch em sua respectiva pasta, os programas podem ser abertos e compilados diretamente na Arduino IDE ou pelo `arduino-cli`:

```sh
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_Flight_controller
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_setup
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_esc_calibrate
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_eeprom_diagnostics
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_attitude_benchmark
```

---

## Detalhamento das Melhorias no Controlador de Voo

### 1. Derivada sobre a Medição (*Derivative on Measurement*)
No controlador base do YMFC-AL, a parcela derivativa do PID era calculada sobre a variação do erro angular ($erro = gyro - setpoint$). Como o receptor de rádio atualiza seu quadro a cada ~20 ms (5 ciclos de 4 ms), qualquer deslocamento rápido nos sticks gerava um degrau instantâneo no *setpoint*, provocando um pico de derivada (*derivative kick*) que saturava a saída do PID ($\pm 400$) e causava trancos violentos nos motores.

A parcela derivativa de cada eixo foi refatorada para avaliar a variação da velocidade angular medida pelo giroscópio:
$$D = K_d \cdot (gyro - gyro_{\text{anterior}})$$
Além disso, no momento do arme dos motores (`start == 2`), a variável do estado anterior é inicializada com o valor atual lido pelo giroscópio (`gyro_*_input`), eliminando qualquer salto na partida.

### 2. Anti-Windup com Clamping e Trava no Solo (*Ground Idle Clamping*)
Dois problemas afetavam o termo integrativo da base:
1. **Acúmulo de erro no chão:** Com os motores armados e o acelerador em marcha lenta ($throttle < 1100\,\mu\text{s}$), o drone permanece apoiado no solo sem capacidade de resposta física. Caso o solo seja ligeiramente inclinado ou haja vento, o integrador acumulava erro até o valor máximo ($\pm 400$), provocando tombamentos bruscos na decolagem. O termo integral agora fica congelado enquanto $throttle < 1100\,\mu\text{s}$.
2. **Clamping na saturação:** Em manobras agressivas ou perturbações contínuas em que a saída total do PID já atinge a saturação ($\pm 400$), a integração é congelada condicionalmente se o erro persistir na mesma direção da saturação. Isso permite que o integrador se recupere imediatamente assim que o comando se inverte.

### 3. Failsafe por Perda de Sinal de Rádio
O código original não tratava a perda de comunicação: se o rádio fosse desligado ou saísse de alcance, os canais mantinham o último pulso indefinidamente.

A interrupção de pinos `ISR(PCINT0_vect)` passou a registrar o timestamp da última borda de descida válida (`receiver_last_edge_us`), rejeitando pulsos espúrios fora da faixa válida (900 a 2100 µs). No `loop()`, se o tempo sem recepção ultrapassar `RECEIVER_TIMEOUT_US` (100 ms):
- **Bloqueio de partida:** O drone não pode ser armado enquanto o sinal estiver ausente.
- **Modo de emergência:** Se o drone estiver no ar (`start == 2`), o controle de *roll*, *pitch* e *yaw* é travado em 1500 µs (mantendo o drone nivelado via *auto-level*); o acelerador parte de no máximo 1500 µs e executa uma rampa de descida suave (1 µs a cada 16 ms) até atingir 1100 µs, quando os motores são desligados com segurança no solo.

### 4. Proteção contra Travamentos I²C (MPU-6050)
No código base, a leitura I²C ocorria dentro da janela em que os pinos de saída dos ESCs (PORTD, pinos 4 a 7) já haviam sido colocados em nível alto. A leitura continha laços bloqueantes sem timeout (`while(Wire.available() < 14);`). Se ocorresse ruído elétrico ou mau contato no sensor, o microcontrolador travava com as quatro saídas em nível alto, acionando aceleração máxima incontrolável.

Foram introduzidas três camadas de proteção:
- Ativação do timeout de barramento nativo do Arduino AVR: `Wire.setWireTimeout(3000, true);`.
- Verificação do retorno de `Wire.requestFrom(gyro_address, 14)` e do `Wire.endTransmission()`.
- Em caso de falha de comunicação com os motores ligados, o sistema desarma os motores imediatamente (`start = 0`), acende o LED de alerta e não permite novo arme.

### 5. Atomicidade e Prevenção de Data Tearing
O ATmega328P é um processador de arquitetura de 8 bits. Variáveis do tipo `int` (16 bits) ocupam 2 bytes na memória e necessitam de duas instruções separadas de máquina para serem lidas. Se uma interrupção ocorrer no meio da leitura entre o byte baixo e o byte alto, o valor lido pelo laço principal se corrompe.
As variáveis de medição de pulso foram declaradas como `volatile`, e sua leitura na função `convert_receiver_channel()` é protegida de forma atômica por `noInterrupts()` e `interrupts()`.

### 6. Validação Estrita da EEPROM na Inicialização
A checagem da EEPROM no `setup()` foi atualizada para exigir a assinatura `'JMB'` e confirmar que o sensor configurado é estritamente o MPU-6050 (`eeprom_data[31] == 1`). Caso contrário, o programa sinaliza o erro pelo LED D12 e impede o funcionamento do quadricóptero.

### 7. Constantes Semânticas
Os números mágicos soltos no código foram substituídos por constantes computadas em tempo de compilação:
```c
#define LOOP_PERIOD_US          4000
#define GYRO_LSB_PER_DPS        65.5
#define GYRO_ANGLE_FACTOR       (LOOP_PERIOD_US / 1000000.0 / GYRO_LSB_PER_DPS)  // 0.0000610687
#define GYRO_ANGLE_FACTOR_RAD   (GYRO_ANGLE_FACTOR * 3.14159265 / 180.0)         // 0.0000010658
```

---

## Diagnóstico da Calibração (EEPROM)

O `YMFC-AL_setup` grava 36 bytes de calibração na EEPROM. Foi desenvolvido o sketch [`YMFC-AL_eeprom_diagnostics.ino`](YMFC-AL_eeprom_diagnostics/YMFC-AL_eeprom_diagnostics.ino), que lê esse registro e exibe um relatório detalhado no Monitor Serial (57600 baud):

- **Assinatura JMB:** Checa a presença da assinatura nos bytes 33–35.
- **Faixas do Receptor (`reportReceiverRanges`):** Confere se $0 < \text{mínimo} < \text{centro} < \text{máximo}$ e se o pulso máximo cabe em 16 bits.
- **Mapeamento de Canais e Eixos (`reportMapping`):** Confere integridade e unicidade dos canais e eixos, avaliando o bit 7 de inversão de sentido.
- **Compatibilidade do Giroscópio (`reportGyroscope`):** Checa se o endereço I²C é coerente com o sensor registrado.

### Testes da EEPROM no Emulador AVR8js
Utilizou-se o emulador AVR8js (v0.21.0) para executar os testes a partir do arquivo `.hex` gerado:

| Dados gravados | Resultado na serial |
| --- | --- |
| MPU-6050 com um canal e um eixo invertidos | Inversões reconhecidas e registro coerente |
| EEPROM apagada (`0xFF`) | Assinatura inválida |
| Máximo igual ao centro em um canal | Canal inválido |
| Pulso maior que 32.767 µs | Canal inválido |
| Canal do rádio inválido ou repetido | Atribuição sinalizada |
| Eixo repetido e outro fora da faixa | Eixos sinalizados |
| Endereço incompatível com o giroscópio | Sensor inválido |
| Tipo de giroscópio desconhecido | Sensor inválido |
| L3GD20H com endereço válido | Registro coerente, sensor diferente do MPU-6050 |

---

## Estimativa de Atitude: Complementar vs. Kalman Adaptativo

O filtro complementar clássico do YMFC-AL atribui peso `0,9996` ao giroscópio integrado e `0,0004` ao acelerômetro. Como proposta avançada de estimativa, foi desenvolvido e comparado em [`YMFC-AL_attitude_benchmark`](YMFC-AL_attitude_benchmark/YMFC-AL_attitude_benchmark.ino) um Filtro de Kalman Adaptativo (`AdaptiveKalmanFilter`), que estima simultaneamente os ângulos de rolagem/arfagem e o viés do giroscópio, além de modular dinamicamente a matriz de covariância da medição conforme a norma do vetor de aceleração se afasta de 1 g.

### Resultados Obtidos em Simulação

| Cenário | RMSE Complementar | RMSE Kalman | Pico Complementar | Pico Kalman |
| :--- | ---: | ---: | ---: | ---: |
| Placa parada (8 s), viés de 1,2°/s em roll e −0,7°/s em pitch | 3,430° | **0,008°** | 6,599° | **0,055°** |
| Inclinação conhecida (até 25° em roll e −18° em pitch) | **0,005°** | 0,006° | **0,011°** | 0,049° |
| Placa nivelada com pulso de aceleração linear de 1 s | 0,794° | **0,018°** | 1,539° | **0,102°** |

| Filtro | Tempo médio por atualização | Maior tempo medido |
| :--- | ---: | ---: |
| **Complementar** | **92,7 a 94,2 µs** | **108 µs** |
| **Kalman adaptativo** | **552,9 a 558,6 µs** | **580 µs** |

### Decisão de Engenharia Embarcada: Por que manter o Filtro Complementar no Voo?

> [!NOTE]
> **Impacto no Firmware de Voo:** O sketch `YMFC-AL_attitude_benchmark` é um programa de ensaio e validação **totalmente independente**. Ele não é compilado junto com o controlador de voo, não ocupando nenhum byte de Flash ou SRAM do Arduino Uno durante o voo real.

Embora o Filtro de Kalman Adaptativo tenha demonstrado precisão superior na compensação de viés e na rejeição de acelerações espúrias, a análise de **orçamento de tempo de processamento (*time budgeting*)** no microcontrolador ATmega328P (8 bits, 16 MHz, sem FPU por hardware) justificou a decisão de mantê-lo fora do laço crítico de voo:

1. **Janela rígida de tempo:** O laço de controle do YMFC-AL é executado a **250 Hz**, impondo um período estrito de **4.000 µs**. A equação de integração angular (`ângulo += leitura * 0.0000611`) depende matematicamente da exatidão desse intervalo; qualquer atraso contamina a estimativa de inclinação.
2. **Custo computacional:**
   - **Filtro Complementar:** ~**93 µs** (~2,3% do laço de 4 ms).
   - **Kalman Adaptativo:** ~**555 µs** (~13,9% do laço de 4 ms) — **quase 6 vezes mais lento**, devido às operações matriciais em ponto flutuante via software.
3. **Margem de segurança contra *timing jitter*:**
   Em cada ciclo de 4.000 µs, o processador precisa gerar pulsos de ESC (até 2.000 µs), ler 14 bytes via I²C a 400 kHz (~350 µs), computar os 3 eixos do PID, tratar failsafe e atender às interrupções de rádio (`PCINT0`).
   - Com o **filtro complementar**, resta uma margem segura de folga de processamento (> 1.200 µs).
   - Com o **Kalman**, essa margem diminuiria drasticamente, aumentando o risco de ultrapassar 4.000 µs em manobras rápidas e acionar o alarme de sobrecarga (LED D12).

**Conclusão do Grupo:** Para um microcontrolador de 8 bits como o Arduino Uno, o **filtro complementar otimizado é a solução ideal** por sua extrema leveza e determinismo temporal. O benchmark desenvolvido pelo grupo cumpre o papel de prova de conceito analítica, documentando o trade-off de ganho de precisão vs. custo computacional para futuras plataformas de 32 bits com ponto flutuante nativo (e.g., ARM Cortex-M / STM32).
