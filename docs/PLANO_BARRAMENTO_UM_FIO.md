# Plano: servo e motor inteligentes no Paçoca (barramento de um fio)

Situação em 20/12/2026: etapa 1 feita (barramento.h, exemplo e teste do tempo dos bits); falta testar com as placas.

## 1. O que existe hoje

### As placas (ATtiny1616)

| | placaControleServo | placaControleMotor |
|---|---|---|
| Pasta | `Documents\Arduino\placaControleServo` | `Documents\Arduino\placaControleMotor` |
| Velocidade | 250000 baud, 8N1 | 250000 baud, 8N1 |
| Comando | 6 bytes `[ID, pos_H, pos_L, potência, zona morta, CRC]` | 6 bytes `[ID, modo, vel, giro_H, giro_L, CRC]` |
| Resposta | 6 bytes `[ID, pos_H, pos_L, potência, zona morta, CRC]` | 8 bytes `[ID, modo, estado, pulsos int32 BE, CRC]` |
| CRC | XOR dos bytes anteriores | XOR dos bytes anteriores |
| Broadcast | ID 254, sem resposta | ID 0 (modos duplos 20/21), resposta só se pedida |
| ID | byte do número de série do chip, ou o gravado na EEPROM | byte do número de série (0 vira 1); não tem troca de ID |
| Sem comando | 5 s: para o motor; 10 s: reinicia a placa | 5 s: para; 10 s mais watchdog: reinicia |
| Conector | J4: 1=UPDI, 2=sinal, 3=5V, 4=GND (100 Ω em série no sinal) | J1 JST-XH-5: 1=12V, 2=5V, 3=GND, 4=RX, 5=TX (pull-up de 10 k nos dois) |

As duas placas só ligam o TX para responder e depois voltam a alta impedância. Na placa do servo
TX e RX já estão juntos; na do motor, não (são juntados no cabo ou no adaptador).

Regras do motor para o mestre: no mínimo 500 µs de barramento livre antes de cada comando, e
2 ms de espera se uma resposta pedida não veio.

### Como o Mariola faz

Em Python (`bananaPiM4Zero\libs\placaControleServo.py` e `placaControleMotor.py`), por um CH340N a
250000 baud. Não controla direção: manda o comando, lê o próprio eco (6 bytes) e depois a resposta.
Três tentativas, 2 ms entre elas. A placa do Mariola tem TX e RX separados no conector, então a
junção é feita fora dela.

### O que o Paçoca tem

- A USART1 de hardware tem o **RXD1 no PB4 = D12**, que é o pino de sinal da porta de servo **S2**
  (pino 3 do conector: 1=GND, 2=5V, 3=sinal). O mesmo pino é o MISO do conector de gravação (ISP).
- O **TXD1 fica no PB3 = D11**, na S3, que também é o pino da voz e da música. Por isso o TX não
  vai pela USART: a ideia é usar só a S2.
- A brickSimples não usa a USART1 em lugar nenhum.

## 2. A ideia

Tudo pela S2, num fio só:

1. **Enviar:** o PB4 vira saída e o comando sai por software (bit a bit), a 250000 baud. A
   16 MHz isso dá exatamente 64 ciclos por bit. Um pacote de 6 bytes leva 240 µs, com as
   interrupções desligadas.
2. **Virar o fio:** logo depois do último bit de parada, o PB4 volta a entrada (com pull-up) e o
   receptor da USART1 é ligado. Leva menos de 1 µs.
3. **Receber:** a resposta chega pela USART1 de hardware a 250000 baud (UBRR1 = 3, sem erro de
   velocidade). A interrupção de recepção guarda os bytes num buffer de 16, em segundo plano.
   O Blockly compila para ATmega328P, cuja tabela de vetores só tem 26 entradas (até 0x64); o
   vetor da USART1 do 328PB é o 28 (0x70), que nesse caso cairia no meio do programa. Por isso o
   `barramento.h` acrescenta três entradas na seção `.vectors` (26 e 27 para `__bad_interrupt`,
   28 para a interrupção), que o ligador põe logo depois da tabela do 328P. Compilando para
   328PB (IDE) a tabela nativa já tem o vetor. O `inicializa()` confere na flash se o 0x70 tem o
   JMP para a interrupção; se não tiver (outra biblioteca mexeu na tabela), não liga a
   interrupção e a recepção vira consulta.

Uma transação completa leva por volta de 0,6 ms com o servo (6 + 6 bytes) e 0,7 ms com o motor
(6 + 8 bytes), mais o tempo que a placa demora para responder.

### Sem eco no mesmo pino

A ideia inicial era ler o eco do envio pela USART1. Não dá: com o receptor ligado, o pino RX vira
entrada à força (datasheet), então o receptor fica desligado durante o envio. No lugar disso:

- antes de enviar, a biblioteca confere se o fio está em nível alto (ninguém falando, sem curto);
- o tempo dos bits é conferido no PC por `ferramentas/teste_barramento/teste_tempo_bits.py`, que
  simula ciclo a ciclo o assembly do `barramento.h` para os 256 bytes e decodifica como a USART
  (pior borda a 2 ciclos do ideal, 3% de um bit; lê certo com o relógio da placa ±2%);
- na bancada, a prova final é a placa responder (ela só responde a pacote com CRC certo).

## 3. Hardware

Decidido em 20/12/2026: servos e motores **no mesmo fio**, como já é hoje no Mariola.

1. **Cabo da S2** (3 pinos: GND, 5V, sinal) para o fio das placas, todas em paralelo:
   - servo: J4 pino 2 (sinal), 3 (5V), 4 (GND);
   - motor: J1 pinos 4 e 5 (RX e TX) juntos no sinal, 2 (5V) e 3 (GND).
   Não existe um "adaptador one-wire" pronto: no Paçoca a junção do envio com a recepção é feita
   pelo próprio PB4, então basta o cabo.
2. **Pull-up:** cada placa de motor já tem 10 k para 5 V no RX e no TX (juntos dão 5 k). Com pelo
   menos um motor no fio, isso já segura o fio parado, inclusive durante o boot e a gravação do
   Paçoca, quando o PB4 fica solto. Com só servos no fio, vale colocar um pull-up de 4,7 k no cabo.
   O pull-up interno do PB4 (~35 k) fica ligado sempre, como reforço.
3. **Resistor de 220 a 330 Ω em série** no sinal, do lado do Paçoca (opcional, recomendado):
   protege se duas saídas brigarem, por exemplo o Paçoca enviando enquanto uma placa ainda responde.
   O servo já tem 100 Ω do lado dele.
4. **Energia:** por enquanto tudo pelo 5 V do Paçoca (boost MT3608 de uma célula), que também é a
   referência da lógica. Alimentação externa para os motores (pino 12 V do J1, hoje ligado ao 5 V
   pelo R2 de 0 Ω) não atrapalha, desde que o GND seja comum. Na etapa 3, medir a corrente no 5 V:
   motores puxando do boost podem derrubar a tensão e reiniciar o Paçoca.

## 4. Biblioteca (brickSimples)

Tudo dentro de `#define SUPORTE_BARRAMENTO` (nome a decidir), sem custo para quem não usa.

### 4.1 `barramento.h`: o fio

Feito na etapa 1 (`barramento.h`, objeto global `barramento`, `#define SUPORTE_BARRAMENTO`):

- `inicializa()`: PB4 entrada com pull-up, USART1 a 250000 só com recepção, interrupção de RX
  (depois de conferir o vetor na flash).
- `pedido(comando, n)` e `resposta(resp)`: em segundo plano. O comando sai e a função volta; a
  resposta chega pela interrupção e `resposta()` diz `AGUARDANDO` até terminar.
- `transacao(comando, resposta, n)`: espera o intervalo e a janela dos servos comuns
  (`esperaJanelaServo(300)`, já usada pelo DHT e pelo DS18B20), confere o fio, envia, vira o fio,
  recebe e confere o CRC e o ID. Devolve um `Resultado` (ok, sem resposta, erro de CRC...).
- `envia(comando)`: só envia (broadcast).
- `identifica(id)` e `procura()`: `[ID, 9, 0, 0, 0]` não mexe em nada nas duas placas (o motor lê o
  estado, o servo ignora a "posição" 2304) e o tamanho da resposta diz o tipo (6 servo, 8 motor).
- Contadores (enviados, ok, sem resposta, CRC, quadro) para a bancada.
- Falta (etapa 2 em diante): as três tentativas, como no Mariola, ficam nas classes dos
  dispositivos.
- Garante 2 ms de fio livre entre transações. Isso evita os problemas de enquadramento quando
  servos e motores dividem o fio: o motor pula 8 bytes depois de um comando para outro ID, e o
  servo enquadra de 6 em 6.
- Recusa os IDs 0 e 254: o servo com ID 0 obedeceria o broadcast dos motores, e o motor com
  ID 254 obedeceria o broadcast dos servos.

### 4.2 Classes dos dispositivos

Nomes em português, seguindo as bibliotecas do Mariola para o aluno reconhecer:

- `ServoInteligente servo(id)`: `move(posicao, potencia, zonaMorta)`, `posicao()`, `para()`,
  `defineId(novo)`, polaridade (`consultaPolaridade`, `definePolaridade`, `autodetectaPolaridade`),
  `configuraControle(...)`.
- `MotorInteligente motor(id)`: `moverPid(vel)`, `moverPwm(vel)`, `para()`, `pulsos()`,
  `angulo()`, `resetaAngulo()`, `freio(modo)`, `calibrar()`, `pwmMaximo(...)`, PID.
- Dois motores juntos pelo modo duplo (broadcast, ID 0): os dois mudam no mesmo instante. Precisa
  configurar o slot de cada placa uma vez (`MODO_SET_SLOT`).
- `brick.procuraDispositivos()`: varre os IDs e escreve no monitor serial quem respondeu e o que é.

### 4.3 Dentro do `brick.atualiza()`

- `brick.adiciona(servo)` e `brick.adiciona(motor)`.
- **Manter as placas vivas:** sem comando por 5 s elas param, e em 10 s reiniciam (o encoder volta
  a 0). O `atualiza()` reenvia o último comando de cada dispositivo a cada ~1 s.
- As leituras (posição do servo, pulsos do motor) vêm da última resposta. O aluno lê sem esperar
  o fio, como já acontece com os sensores.

### 4.4 Conflitos

- A S2 deixa de servir para servo comum, LED, buzzer e sensores de um fio.
- O envio desliga as interrupções por 240 µs por pacote:
  - servos comuns: resolvido com a janela de espera do Timer2;
  - voz e música (Timer2): um estalo a cada envio. Documentar, ou não enviar enquanto fala.
- ISP: tirar o cabo do barramento para gravar pelo ISP (a gravação pela USB não é afetada).
- Mapa de RAM e flash: a medir. A estimativa é pequena (buffer de RX de 8 a 16 bytes e as classes).

## 5. Etapas

1. **O fio** (feito): `barramento.h`, `exemplos/barramento_teste.ino` (procura as placas e mostra
   o estado de cada uma a cada 0,5 s, com o tempo de cada conversa e os erros) e os testes em
   `ferramentas/teste_barramento/` (tempo dos bits e vetor da USART1 nas duas placas). Compila na placa 328PB do IDE e na Nano/328P do Blockly. **Falta rodar com as placas**
   e, se houver, conferir no analisador lógico.
2. **Uma placa de servo:** mover, ler a posição, broadcast, troca de ID. Medir o atraso da
   resposta.
3. **Uma placa de motor:** PID, PWM, pulsos, calibração. Medir o consumo no 5 V do boost.
4. **Fio misto:** dois motores e dois servos, com o intervalo de 2 ms. Conferir que nenhum comando
   se perde e que ninguém executa o broadcast do outro.
5. **`brick.atualiza()`:** manter vivo, leituras em cache, procura de dispositivos.
6. **Simulador** (`bananaPiM4Zero\simuladorLine`): o `fake_hw\dispositivos.py` já modela as
   placas para o Mariola. Ligar esse modelo na `pacoca\ponte.py` e trocar o `barramento.h` no
   `pacoca\troca\`.
7. **Blockly:** categorias "Servo inteligente" e "Motor inteligente" no toolbox do Paçoca, com
   teste em `tests\`.
8. **Documentação e aula:** seção na documentação acessível e um exemplo em `exemplos\`.

## 6. Decisões e perguntas

Respondido em 20/12/2026:

- Adaptador: não existe; basta o cabo (seção 3).
- Energia: tudo pelo 5 V do Paçoca por enquanto; externa não atrapalha.
- Servos e motores no mesmo fio.
- Firmwares das placas: **não mexer agora**. A biblioteca do Paçoca contorna os problemas
  (intervalo de 2 ms, IDs 0 e 254 recusados). As sugestões ficam na seção 7 para depois.

Ainda em aberto: nome do `#define` e das classes.

## 7. Sugestões para os firmwares das placas (para depois)

Nenhuma é necessária para o Paçoca funcionar. Estão em ordem de prioridade.

1. **Servo: só renovar os tempos de segurança com pacote para ele.** Hoje qualquer bloco de 6
   bytes no fio (comando para outra placa, resposta de outra placa) renova os 5 s/10 s
   (`ultimaComunicacao`, no `loop` do `placaControleServo.ino`). Um servo esquecido pelo programa continua
   ligado enquanto houver tráfego para os outros. Mudança pequena: atualizar `ultimaComunicacao`
   só quando o ID for o dele (ou o broadcast) e o CRC estiver certo.
2. **Servo: ressincronizar como o motor.** O servo enquadra de 6 em 6 bytes. A resposta do motor
   tem 8, então sobram 2 bytes, que só são descartados depois de 1 ms sem nada no fio. Se o
   próximo comando chega antes, o servo lê um pacote torto. Copiar a janela deslizante do motor
   (procura um bloco com CRC certo, em vez de contar de 6 em 6) resolve, e não muda o protocolo.
3. **Motor: comando de troca de ID**, igual ao do servo (gravado na EEPROM). Hoje o ID do motor é
   o byte do número de série e não dá para trocar: duas placas com o mesmo byte não convivem.
4. **IDs proibidos de fábrica:** o motor já troca o ID 0 por 1. Ele também deveria trocar o 254,
   e o servo deveria trocar o 0 e o 254. Assim nenhuma placa nova obedece o broadcast da outra.
5. **Comando de identificação** (tipo da placa e versão do firmware) nas duas. Deixaria o
   `procuraDispositivos()` do Paçoca e o `buscar_*` do Mariola mais simples e seguros: hoje dá
   para confundir um servo com um motor pela resposta.
6. **CRC-8 no lugar do XOR** (mais tarde, numa versão nova do protocolo): o XOR não percebe dois
   bits trocados na mesma posição em bytes diferentes. Quebra a compatibilidade com o Mariola,
   então precisa de um número de versão e das bibliotecas atualizadas juntas.
7. **Motor com timeout configurável** já existe (`MODO_SET_TIMEOUT`). Vale o servo ganhar o mesmo,
   para o Paçoca não precisar mandar comando a cada segundo só para manter a placa viva.
