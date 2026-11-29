# Sistemas Embarcados para Veículos Aéreos

Trabalho da disciplina de Sistemas Embarcados para Veículos Aéreos da EESC-USP. O ponto de partida foi o YMFC-AL, firmware de quadricóptero para Arduino Uno com sensor MPU-6050.

## Integrantes

| Integrante | Nº USP |
| --- | --- |
| Pedro Augusto Codognhoto dos Santos | 13679120 |
| Felipe da Silva Rimena | 15451206 |
| Gabriel Prager de Melo Vieira | 15453765 |
| Antonio Augusto dos Santos Daneze | 14558993 |

## Contribuições

- No controlador de voo, foram acrescentados o tratamento de perda de rádio e de falhas no I²C, além de ajustes no PID e na leitura dos canais do receptor.
- Foi feito um sketch para conferir a calibração gravada na EEPROM. Na calibração dos ESCs, foi acrescentada uma checagem antes de calcular os ângulos pelo acelerômetro.
- O filtro complementar do YMFC-AL foi comparado com um Kalman adaptativo para medir o erro e o tempo de atualização de cada um.

## Compilação

Cada sketch fica em uma pasta com o mesmo nome do arquivo `.ino`. Na Arduino IDE, abra o sketch desejado e selecione **Arduino Uno**. Com o Arduino CLI, instale o pacote AVR se for a primeira compilação.

```sh
arduino-cli core update-index
arduino-cli core install arduino:avr
```

A partir da raiz do repositório, os sketches podem ser compilados separadamente.

```sh
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_setup
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_esc_calibrate
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_Flight_controller
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_eeprom_diagnostics
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_attitude_benchmark
```

| Sketch | Função | Flash (bytes) | SRAM estática (bytes) |
| --- | --- | ---: | ---: |
| [`YMFC-AL_setup`](YMFC-AL_setup/YMFC-AL_setup.ino) | Mede a calibração e grava a EEPROM. | 19.890 | 515 |
| [`YMFC-AL_esc_calibrate`](YMFC-AL_esc_calibrate/YMFC-AL_esc_calibrate.ino) | Calibra os ESCs e exibe dados dos sensores. | 13.190 | 1.114 |
| [`YMFC-AL_Flight_controller`](YMFC-AL_Flight_controller/YMFC-AL_Flight_controller.ino) | Executa o controlador de voo. | 13.378 | 503 |
| [`YMFC-AL_eeprom_diagnostics`](YMFC-AL_eeprom_diagnostics/YMFC-AL_eeprom_diagnostics.ino) | Confere a calibração gravada. | 2.874 | 188 |
| [`YMFC-AL_attitude_benchmark`](YMFC-AL_attitude_benchmark/YMFC-AL_attitude_benchmark.ino) | Compara os filtros com dados simulados. | 9.016 | 240 |

## Alterações no controlador

- **Rádio.** A interrupção registra o instante do último pulso válido em qualquer canal. Após 100 ms sem receber um pulso válido, o código bloqueia o arme. Se o controlador já estiver armado, aplica comandos neutros aos eixos e reduz o acelerador em rampa até desarmar. O desarme é determinado pelo valor do acelerador no fim da rampa.
- **Sensor.** Foi configurado um timeout de 3 ms no I²C. Na leitura do MPU-6050, o código verifica o retorno da comunicação e se recebeu os 14 bytes esperados. Se a leitura falhar enquanto o controlador está armado, o programa desarma e acende o LED D12.
- **PID.** O termo derivativo usa a variação medida pelo giroscópio para evitar o pico causado por uma mudança brusca no comando. A integral fica congelada abaixo de 1.100 µs de acelerador ou quando a saída do passo anterior já está saturada na direção do erro.
- **Leitura dos pulsos.** A cópia de cada valor de 16 bits é feita com as interrupções pausadas. Isso evita ler um byte antes e outro depois de uma atualização pelo receptor.

Na inicialização, o controlador verifica a assinatura `JMB` e exige que o sensor gravado na EEPROM seja um MPU-6050. Os fatores de conversão do giroscópio foram calculados a partir do período de 4 ms e da sensibilidade do sensor. Na calibração dos ESCs, os ângulos do acelerômetro só são recalculados quando a razão passada a `asin()` está dentro da faixa aceita pelo sketch.

## Diagnóstico da calibração

O `YMFC-AL_setup` grava 36 bytes na EEPROM. A assinatura `JMB` identifica o registro, mas pode estar correta mesmo com um valor errado. Por exemplo, se o mínimo de um canal for igual ao centro, a conversão do pulso pode dividir por zero.

O diagnóstico lê a EEPROM e mostra o resultado de cada checagem. `reportReceiverRanges()` confere se `0 < mínimo < centro < máximo` e se os valores cabem em um inteiro de 16 bits com sinal. `reportMapping()` procura índices inválidos ou repetidos nos canais e eixos. `reportGyroscope()` confere se o tipo de sensor bate com o endereço I²C gravado.

Carregue `YMFC-AL_eeprom_diagnostics` no Uno e abra o Monitor Serial a **57600 baud**. Aperte o botão de reset para ver o relatório desde o início.

### Testes da EEPROM

O Uno usa o ATmega328P, um chip da família AVR. O AVR8js 0.21.0 foi usado para emular esse chip no computador e rodar o arquivo `.hex` gerado na compilação.

Nos nove casos abaixo, a saída serial bateu com o esperado. O conteúdo da EEPROM ficou igual antes e depois de cada teste.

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

## Comparação dos filtros de atitude

O filtro complementar do YMFC-AL foi usado como referência. Ele combina a estimativa do giroscópio com peso `0,9996` e o ângulo do acelerômetro com peso `0,0004`. Os dois filtros receberam as mesmas amostras simuladas, com guinada zero e um passo de 4 ms.

Mesmo com a placa parada, o giroscópio pode indicar que ela está girando. Esse erro se acumula quando a leitura é integrada. O Kalman estima o ângulo e o viés do giroscópio. Como uma aceleração linear também pode alterar o ângulo calculado pelo acelerômetro, o filtro reduz o peso dessa leitura à medida que a norma da aceleração se afasta de 1 g. Uma aceleração que mantenha a norma perto de 1 g ainda pode interferir no ângulo. [Código dos filtros](YMFC-AL_attitude_benchmark/AttitudeFilters.h)

Para repetir o ensaio no Uno, carregue `YMFC-AL_attitude_benchmark` e pressione o botão de reset com o Monitor Serial aberto a **57600 baud**.

### Resultados no emulador

O arquivo `.hex` da comparação foi rodado duas vezes no AVR8js e deu o mesmo relatório. O RMSE é a raiz da média dos erros ao quadrado dos dois eixos. O pico é o maior erro absoluto em qualquer um deles.

| Cenário | RMSE complementar | RMSE Kalman | Pico complementar | Pico Kalman |
| --- | ---: | ---: | ---: | ---: |
| Placa parada por 8 s, com viés de 1,2°/s em rolagem e −0,7°/s em arfagem | 3,430° | 0,008° | 6,599° | 0,055° |
| Inclinação conhecida, até 25° em rolagem e −18° em arfagem | 0,005° | 0,006° | 0,011° | 0,049° |
| Placa nivelada, com um pulso de aceleração linear de 1 s | 0,794° | 0,018° | 1,539° | 0,102° |

O critério de recuperação foi manter o erro abaixo de 1° nos dois eixos por pelo menos 250 ms. O Kalman já estava nessa faixa no fim do pulso. O complementar ficou fora do critério nos 3 s seguintes.

| Filtro | Tempo médio por atualização | Maior tempo medido |
| --- | ---: | ---: |
| Complementar | 92,7 a 94,2 µs | 108 µs |
| Kalman adaptativo | 552,9 a 558,6 µs | 580 µs |

O Kalman teve menos erro com viés e aceleração linear, mas gastou cerca de seis vezes mais tempo por atualização. Na inclinação conhecida, a diferença de RMSE foi de 0,001° a favor do complementar.

Os tempos foram medidos com `micros()` no sketch de teste e cobrem só a atualização dos filtros no emulador. O controlador usa o filtro complementar no laço de 4 ms, que também inclui a leitura do sensor, o PID e a geração dos pulsos para os ESCs.
