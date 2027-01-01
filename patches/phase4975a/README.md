# TurboPi — 4.9.7.5a (revisão, não implantado)

Base: pacotes 4.9.3, 4.9.6, 4.9.7.1, 4.9.7.3, 4.9.7.4b e 4.9.7.5 recuperados dos arquivos gerados anteriormente. A branch development-v1.3 no GitHub não tem essas fases integradas em Raspberry/robot_server.py; este diretório é um patch isolado para a instalação de bancada 4.9.7.5 do usuário, não uma atualização pronta para mesclar no servidor antigo. Nenhum firmware, calibração ou hardware foi alterado.

## Comportamento
- Sem argumentos, abre checkpoint com lock e valida checksum/configuração; o estado antigo não é usado como SOC atual. O monitor espera janela contínua de 10 s com amostras válidas, STOP confirmado, tensão dentro da tabela, corrente em módulo <= 0,5 A, variação de tensão <= 30 mV e corrente <= 50 mA. Corrente positiva = descarga.
- OCV aproximada = V + I*R. R de 0,15 ohm é hipótese de engenharia, não resistência medida, não é o shunt; a curva OCV do pack é genérica. A referência é provisória de confiança baixa, sem confirmação de balanceamento ou de repouso real. Não extrapola a tabela, nem define 100% por corrente baixa. Se corrente elevada ou instável, aguarda. CV_CANDIDATE é apenas classificação experimental (V >= 8,35 V e I < -0,05 A); não confirma CV nem utiliza curva SOC x corrente não calibrada.
- Após obter referência válida, arquiva o checkpoint anterior byte a byte em arquivo protegido pelo lock, nomeado pelo SHA256. Recomeça integração local, mantém os totais anteriores observados no campo history_observed e guarda hash do arquivo anterior. A lacuna de desligamento e a janela de espera não são contabilizadas. Não inventa carga perdida. Histórico completo permanece nos arquivos de arquivo. SOE nominal reancorado, não energia útil medida.
- Checkpoint inválido ou ocupado: deixa SOC indisponível, não sobrescreve e não interrompe o restante do servidor por esse motivo. Depois de uma âncora ativa, mantém bloqueio/falha fechada original para perda de STOP, telemetria, sessão ou lacuna. Nova tentativa na próxima inicialização normal. Flags oficiais continuam falsas.
- As opções antigas ficam para diagnóstico explícito; --soc-resume ainda usa histórico e não deve ser usado após carga offline. Sem flags é a opção recomendada.
- SOH, capacidade real e curva CV não implementados nesta fase.

## Testes offline
Na pasta desta revisão:
```sh
python3 -m unittest discover -s tests -v
```
Resultado local: 22 testes passaram (8 regressões + 14 de recuperação automática), além de compilação Python e verificação do instalador em base reconstruída (marcadores de servidor sintéticos, dashboard de 4.9.6 atualizado pelos instaladores anteriores).

São usados pacotes de dependências copiados para reproduzir testes offline. Somente os módulos SOC alterados e a nova classe são instalados no Raspberry. O instalador testa identidade das dependências e marcadores de bancada e recusa divergências. Nenhum checkpoint real está incluído.

## Implantação após revisão
No Raspberry pare o servidor normalmente (Ctrl+C ou mecanismo de serviço correspondente). Faça backup do checkpoint e arquivos anteriores. Copie este diretório para o Raspberry (não sobrescreva o projeto); execute:
```sh
cd /home/pi/RaspBot_V1.3
python3 /caminho/phase4975a/apply_phase4975a.py --raspberry . --check
```
Somente com CHECK OK aplicar removendo --check. Depois:
```sh
python3 -u robot_server.py
```
No PC, com o programa fechado, o mesmo instalador aceita --windows CAMINHO/Windows --check e depois sem --check. Aplique somente após verificar a base.

Rollback: com processos encerrados, restaurar os .pre4975a.bak e manter os arquivos .history.*.json. Guardar checkpoint atual antes de downgrade, pois a versão antiga não conhece os metadados do novo histórico. Nunca apagar o histórico para forçar uma inicialização.

Não validado no Raspberry, no ESP32 físico ou na interface Windows em execução. A dependência de STOP de bancada permanece, logo não é liberação para operação com motores ativos. Próximas fases: caracterizar R do pack, coletar curva CC/CV real e temperatura, avaliar capacidade e energia útil, SOH.

## Revisão incremental 4.9.7.5a1 — ondulação observada em bancada
A amostra de 4 pontos recebida do Raspberry mostrou V=7,9462..8,0212 V e I=0,0794..0,1625 A. As amplitudes mínimas observadas de 75 mV e 83,1 mA excedem os limites iniciais 30 mV/50 mA; o trecho não demonstra todas as causas de bloqueio. A nova lógica mantém 10 s de janela contínua e critérios de pacotes/STOP/calibração, usa medianas de OCV compensada em três blocos temporais (deriva <=30 mV / corrente <=50 mA), com limite bruto adicional de 150 mV / 200 mA. São parâmetros experimentais, não limites de proteção. Rejeita transição entre carga e descarga e corrente acima de 0,5 A. Logs [SOC_AUTO] a cada 5 s mostram o bloqueio e métricas disponíveis, também em auto_diagnostic na telemetria. Amostra real repetida em teste sintético não equivale a validação real. O SOH e curva CV não são alterados. 26 testes unitários passaram.

Para uma instalação já atualizada à fase 4975a, pare o servidor normalmente, faça backup do checkpoint, copie o diretório atualizado e execute:
```sh
python3 /caminho/phase4975a/apply_phase4975a1.py --raspberry . --check
# Se CHECK OK, e servidor encerrado:
python3 /caminho/phase4975a/apply_phase4975a1.py --raspberry .
python3 -u robot_server.py
```
O instalador incremental modifica somente esp32_soc_auto.py e esp32_soc_live.py e guarda backups .pre4975a1.bak. Não instala Windows, não altera checkpoint. Se a interface antiga ainda estiver instalada, aplique a atualização Windows descrita acima. Não validado fisicamente.

## Revisão incremental 4.9.7.5a2 — filtro P10/P90
Resumo de 194 amostras observadas em 20 s: OCV compensada P10=7,9192 V, mediana=7,9608 V, P90=7,9826 V; corrente P10=0,0931 A, mediana=0,1418 A, P90=0,2237 A, média=0,15164 A, zero amostras de recarga (I < -0,05 A). O spread central de OCV foi 63,4 mV, e o de corrente 130,6 mA. Os parâmetros provisórios passam a usar P10–P90 de OCV <=90 mV e corrente <=180 mA; o envelope bruto continua limitado (300 mV / 450 mA) e as medianas de três blocos continuam limitadas (30 mV / 50 mA). Limites absolutos de corrente, tensão, janela, lacunas, STOP e validação dos registradores não mudam. Picos não são removidos do integrador. OCV aproximada e SOC são de confiança baixa; o intervalo P10/P90 não é erro certificado de SOC. O resumo de 20 s não comprova aprovação de cada janela de 10 s; os testes usam padrões sintéticos, não a sequência física completa. Diagnósticos exibem também os percentis mesmo se a janela falhar. 29 testes unitários offline passaram.

Na instalação já atualizada à 4975a1, encerre normalmente o servidor e execute:
```sh
python3 /caminho/phase4975a/apply_phase4975a2.py --raspberry . --check
# Somente após CHECK OK:
python3 /caminho/phase4975a/apply_phase4975a2.py --raspberry .
python3 -u robot_server.py
```
Modifica apenas esp32_soc_auto.py, com backup .pre4975a2.bak. Não altera o checkpoint, firmware, calibração oficial ou a interface Windows. Ainda não validado no hardware.
