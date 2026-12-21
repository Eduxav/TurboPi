# TurboPi ESP32 — firmware V1.2 (correção de compilação)

Correção: SensorStatus::DISABLED foi renomeado para SensorStatus::SENSOR_DISABLED
em todos os cinco arquivos que o utilizavam, para evitar conflito com a macro
DISABLED do core Arduino ESP32 4.0.0. Protocolo e calibrações inalterados.
Validação adicional de sintaxe com a macro emulada; a compilação real ainda deve
ser feita no Arduino IDE com ESP32S3 Dev Module selecionado.

## O que foi corrigido

O sketch recebido era V1.0 e usava diretamente Wire, interrupções e vários
Serial.printf. Os arquivos em src já eram V1.1, mas não eram chamados pelo
sketch. Esta revisão integra os módulos existentes, com tarefas FreeRTOS,
supervisão de deadlines, inicialização sem espera pela porta USB, tentativas de
reinicialização I2C/INA226 e protocolo JSON por linha.

Não há controle direto dos motores no ESP32, interlock físico ou watchdog
personalizado instalado. O Raspberry deve implementar parada por perda de
telemetria, colisão, falha crítica e ausência de sensores necessários à navegação.
O firmware não é uma função de segurança certificada.

## Instalação

1. Faça backup da pasta ESP32/Firmware/TurboPi_ESP32 atual.
2. Copie a pasta ESP32 deste pacote sobre a pasta ESP32 do projeto, preservando
   o documento de arquitetura e outros arquivos que já existam.
3. Abra ESP32/Firmware/TurboPi_ESP32/TurboPi_ESP32.ino no Arduino IDE.
4. Use as configurações de ESP32-S3 que já permitiram gravar pelo USB nativo
   (USB CDC On Boot: Enabled; USB Mode: Hardware CDC and JTAG, quando o menu
   apresentar esses nomes). Selecione a porta identificada no PC.
5. Compile antes de gravar. Faça o teste físico com os motores desabilitados.
6. Teste no Monitor Serial a 115200; ele pode mostrar vários tipos de pacote.
   Sem receber HB, rasp_connected=false e stop_requested=true são esperados.

## Pinagem e calibração preservadas

| Função | GPIO ou parâmetro |
|---|---|
| SDA / SCL | 8 / 9 |
| INA226 | I2C 0x44 |
| Encoder esquerdo A/B | 1 / 2 |
| Encoder direito A/B | 4 / 12 |
| Switch esquerdo/direito | 5 / 6, ativos em LOW |
| Encoder | 4500 contagens por volta da roda, provisório |
| Diâmetro | 60 mm (arquivo modular; V1.0 usava 65 mm) |
| Shunt | 0,1 ohm (provisório, não confirmado) |
| BNO085 | desabilitado, sem driver funcional nesta versão |

Confirme o diâmetro físico, sentidos das rodas, resistor shunt e polaridade da
corrente antes de habilitar calibrações em src/Config/SystemConfig.h. A tensão
e shunt em mV são independentes da resistência estimada. Corrente/potência
não calibradas servem apenas para diagnóstico; SOC não deve ser usado enquanto
soc_valid=false. Se o ADC saturar, corrente/potência são nulas e a tensão do
shunt continua disponível. Nenhuma alteração elétrica é instruída pelo firmware.

## Protocolo para o Raspberry (V1)

USB nativo, 115200 configurado, JSON delimitado por LF. Cada pacote possui
type, id, ms, protocol=1, session_id, firmware. Tipos:
- fast, alvo 50 Hz: contagens acumuladas, velocidades e distâncias, dados de
  switches, colisão, validade, parada e heartbeat.
- energy, alvo 10 Hz: tensão, corrente, potência, saturação, estados e SOC.
- diagnostics, alvo 2 Hz: versão, falhas, memória, I2C e estatísticas USB.

As taxas são nominais e podem cair sob congestionamento. O transmissor nunca
sobrescreve um quadro parcial; se não houver progresso por 250 ms, descarta o
quadro e envia um delimitador antes dos próximos quadros. O leitor deve
descartar linhas incompletas, inválidas, muito longas e versões inesperadas.
Uma nova session_id significa uma reinicialização: resetar referências de
encoder e não integrar deltas de sessões distintas. IDs são incrementados
para todos os tipos; lacunas não identificam, sozinhas, o tipo de pacote perdido.
tx_packets conta quadros aceitos pelo driver USB, não confirmados pelo host.

A fonte de verdade para os encoders são enc_l e enc_r. delta_l/r referem-se à
diferença desde o último quadro fast inteiramente submetido ao USB; delta_ms
usa timestamps das amostras; delta_valid indica disponibilidade dessa referência.
sample_delta_l/r e enc_dt representam a aquisição local de ~5 ms; não somar
esses deltas como se fossem de 20 ms. Use flags de validade e idade. As
velocidades são as amostras locais; os campos com _f_ são filtrados.

Raspberry -> ESP32: enviar HB seguido de LF a cada 100 ms. Após 250 ms sem
heartbeat, comm_timeout=true e stop_requested=true. A perda de conexão exige
ação no Raspberry, que não deve depender de receber um último pacote.

Colisão: hit_l/r permanece retido; collision_event_id identifica o evento.
Somente após processar a colisão, enviar ACK:<session_id>:<event_id> seguido
de LF. A retenção é removida após confirmação válida e liberação física.
Nunca enviar ACK de outra sessão, nem iniciar navegação porque um ACK foi aceito.
Parada real é responsabilidade do Raspberry. system_ready diz respeito aos
sensores locais presentes, não significa que navegação está pronta. BNO085
e odometria permanecem desativados.

## Teste no Raspberry

Pare o servidor do robô e mantenha os motores desabilitados, de modo que
apenas este programa abra a porta serial. PySerial 3.5 já foi confirmado.

```bash
cd ~/RaspBot_V1.1
source .venv/bin/activate
python3 esp32_serial_test.py --port /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_90:DA:72:76:EB:7C-if00 --duration 30
```

Para testar confirmação de colisões na bancada, acrescente --ack-collisions.
Gire cada roda uma volta, pressione e solte cada switch, observe INA226.
Reinicie ESP32 e veja se o teste identifica uma nova sessão (caso a porta
desapareça na reinicialização, execute o teste de novo). O teste não controla
motores e não substitui a futura integração do robot_server.py.

## Validação realizada

- Verificação de sintaxe C++ de todos os módulos e do sketch com interfaces
  Arduino/ESP32 simuladas em host Linux.
- Simulação de escrita parcial, quadro interrompido, heartbeat perdido e
  restaurado, ACK incorreto/correto de colisão e delta de encoder.
- Não compilado com o core Arduino ESP32 real, porque o compilador/toolchain
  não está instalado no ambiente; é necessário compilar/gravar no Arduino IDE.
- Não testado com eletrônica real, nem garantidas taxas ou funcionamento sem
  reset manual. Os testes reais de USB e I2C ainda são necessários.
