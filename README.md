# Sistemas Embarcados para Veículos Aéreos

O YMFC-AL, firmware de um quadricóptero com Arduino Uno, foi usado como base para o trabalho da disciplina.

## Integrantes

| Integrante | Nº USP |
| --- | --- |
| Pedro Augusto Codognhoto dos Santos | 13679120 |
| Felipe da Silva Rimena | 15451206 |
| Gabriel Prager de Melo Vieira | 15453765 |
| Antonio Augusto dos Santos Daneze | 14558993 |

## Contribuições

| Área | Alteração |
| --- | --- |
| Organização do projeto | Os sketches com um único arquivo ficam na raiz. O ensaio de atitude reúne o sketch e o cabeçalho dos filtros em uma pasta própria. |
| Calibração | Foi criado um diagnóstico para identificar inconsistências nos parâmetros gravados na EEPROM. |
| Estimativa de atitude | O filtro complementar do YMFC-AL foi comparado com um filtro de Kalman adaptativo em um sketch de teste. |

## Compilação

Os cinco sketches foram compilados para o **Arduino Uno (ATmega328P)**. Instale o pacote de placas AVR com o Arduino CLI.

```sh
arduino-cli core update-index
arduino-cli core install arduino:avr
```

Na raiz do repositório, execute o trecho abaixo no PowerShell. Os arquivos `.ino` da raiz são copiados para pastas temporárias com o nome de cada sketch, como o Arduino exige para compilar cada programa separadamente.

```powershell
$temporario = Join-Path ([IO.Path]::GetTempPath()) ("ymfc-" + [guid]::NewGuid())
foreach ($arquivo in (Get-ChildItem -File -Filter '*.ino')) {
    $pasta = New-Item -ItemType Directory -Path (Join-Path $temporario $arquivo.BaseName) -Force
    Copy-Item -LiteralPath $arquivo.FullName -Destination $pasta.FullName
    arduino-cli compile --fqbn arduino:avr:uno $pasta.FullName
    if ($LASTEXITCODE -ne 0) { throw "Falha ao compilar $($arquivo.Name)." }
}
arduino-cli compile --fqbn arduino:avr:uno ./YMFC-AL_attitude_benchmark
```

| Sketch | Para que serve | Flash (bytes) | SRAM estática (bytes) |
| --- | --- | ---: | ---: |
| [`YMFC-AL_setup`](YMFC-AL_setup.ino) | Mede e salva a calibração. | 19.890 | 515 |
| [`YMFC-AL_esc_calibrate`](YMFC-AL_esc_calibrate.ino) | Calibra os ESCs. | 13.042 | 1.106 |
| [`YMFC-AL_Flight_controller`](YMFC-AL_Flight_controller.ino) | Executa o controlador de voo da base. | 12.374 | 495 |
| [`YMFC-AL_eeprom_diagnostics`](YMFC-AL_eeprom_diagnostics.ino) | Confere a calibração já gravada. | 2.874 | 188 |
| [`YMFC-AL_attitude_benchmark`](YMFC-AL_attitude_benchmark/YMFC-AL_attitude_benchmark.ino) | Compara os filtros com dados simulados. | 9.016 | 240 |

## Diagnóstico da calibração

O `YMFC-AL_setup` grava 36 bytes de calibração na EEPROM. Foi criado um sketch independente que lê esse registro e exibe o resultado de cada verificação no Monitor Serial.

A primeira checagem é a assinatura `JMB`. Se a EEPROM estiver apagada, o relatório para com a mensagem `assinatura JMB ausente ou invalida`.

- `reportReceiverRanges()` verifica se `0 < mínimo < centro < máximo` e se o pulso máximo cabe em um inteiro de 16 bits com sinal. Se o mínimo for igual ao centro, por exemplo, o divisor em `convert_receiver_channel()` pode ser zero.
- `reportMapping()` verifica se os índices de canal e de eixo são válidos e distintos. O bit 7 indica a inversão do sentido.
- `reportGyroscope()` verifica se o endereço I²C corresponde ao tipo de sensor gravado. O MPU-6050 e o L3G4200D aceitam `0x68` ou `0x69`. O L3GD20H aceita `0x6A` ou `0x6B`. O sketch de configuração reconhece os três, e o controlador de voo usa o MPU-6050.

Copie `YMFC-AL_eeprom_diagnostics.ino` para uma pasta chamada `YMFC-AL_eeprom_diagnostics` e abra essa cópia na Arduino IDE. Depois de carregar o sketch no Uno, abra o Monitor Serial a **57600 baud** e aperte o botão de reset. O relatório aparece assim que a placa reinicia.

A linha `Canal` mostra mínimo, centro e máximo em microssegundos. As linhas `Funcao RC` seguem a ordem rolagem, arfagem, acelerador e guinada. As linhas `Eixo do giro` seguem a ordem rolagem, arfagem e guinada.

### Testes da EEPROM

O ATmega328P, chip do Arduino Uno usado neste trabalho, faz parte da família AVR. O AVR8js é um emulador desse chip. Foi usada a versão 0.21.0 para executar no computador o arquivo `.hex` gerado na compilação e ler a saída serial.

Foram testados nove registros de calibração. Em todos os casos, a saída serial correspondeu ao resultado esperado e os dados da EEPROM foram preservados.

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

O filtro complementar da base foi usado como referência. Ele dá peso `0,9996` à estimativa que vem do giroscópio e `0,0004` ao ângulo do acelerômetro. Foram simulados movimentos de rolagem e arfagem com guinada zero e amostras a cada 4 ms. [Controlador YMFC-AL](YMFC-AL_Flight_controller.ino#L169)

Mesmo em repouso, o giroscópio pode indicar uma velocidade angular diferente de zero. Ao integrar essa leitura, o erro de ângulo se acumula. Por isso, `AdaptiveKalmanFilter` estima o ângulo e o viés do giroscópio em cada eixo.

Uma aceleração linear pode alterar a inclinação estimada pelo acelerômetro mesmo quando a placa mantém o mesmo ângulo. Para reduzir esse efeito, a variância da medição foi ajustada de acordo com o quadrado da diferença entre a norma da aceleração e 1 g. Assim, quanto maior essa diferença, menor o peso do acelerômetro. Uma aceleração que mantenha a norma perto de 1 g ainda pode afetar a estimativa. [Código dos filtros](YMFC-AL_attitude_benchmark/AttitudeFilters.h)

Para executar a comparação, carregue `YMFC-AL_attitude_benchmark` no Uno e pressione o botão de reset com o Monitor Serial aberto a **57600 baud**. O sketch gera as amostras e fornece a mesma sequência aos dois filtros. Cada amostra representa um passo de 4 ms no tempo simulado.

### Resultados no emulador

O arquivo `.hex` da comparação foi executado duas vezes no AVR8js. O relatório foi o mesmo nas duas execuções. O RMSE é a raiz da média dos erros ao quadrado, contando rolagem e arfagem. O pico é o maior erro absoluto em qualquer um dos eixos.

| Cenário | RMSE complementar | RMSE Kalman | Pico complementar | Pico Kalman |
| --- | ---: | ---: | ---: | ---: |
| Placa parada por 8 s, com viés de 1,2°/s em rolagem e −0,7°/s em arfagem | 3,430° | 0,008° | 6,599° | 0,055° |
| Inclinação conhecida, até 25° em rolagem e −18° em arfagem | 0,005° | 0,006° | 0,011° | 0,049° |
| Placa nivelada, com um pulso de aceleração linear de 1 s | 0,794° | 0,018° | 1,539° | 0,102° |

Depois do pulso, o filtro foi considerado recuperado quando o erro dos dois eixos ficou abaixo de 1° por pelo menos 250 ms. O Kalman já estava nessa faixa no fim do pulso. O complementar ficou fora do critério durante os 3 s de observação.

| Filtro | Tempo médio por atualização nos três cenários | Maior tempo medido |
| --- | ---: | ---: |
| Complementar | 92,7 a 94,2 µs | 108 µs |
| Kalman adaptativo | 552,9 a 558,6 µs | 580 µs |

Nos testes com viés e aceleração linear, o Kalman apresentou o menor erro e levou cerca de seis vezes mais tempo por atualização. Na inclinação conhecida, o filtro complementar teve o menor RMSE, e os dois ficaram abaixo de 0,01°. O tempo foi medido com `micros()` durante a atualização dos filtros no emulador. Os 4 ms do laço de voo também incluem a leitura do sensor e o controle.
