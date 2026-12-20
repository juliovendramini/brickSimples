# Testes do barramento de um fio (barramento.h)

Testes no PC do envio por software e do vetor da USART1. Não substituem o teste com as placas
(`exemplos/barramento_teste.ino`).

| Teste | O que confere | Precisa de |
|---|---|---|
| `teste_tempo_bits.py` | Simula ciclo a ciclo o assembly de `barramentoEnviaByte()` (lido do `barramento.h`) para os 256 bytes: cada borda a no máximo 3 ciclos do ideal de 64 por bit, e a decodificação como a USART do AVR (16 amostras por bit) com o relógio da placa a 98%, 100% e 102%. | Python 3 |
| `teste_vetor_usart1.py` | Compila o exemplo para ATmega328P (como o Blockly) e para ATmega328PB (como o IDE) e confere no `.elf` que o endereço 0x70 (vetor 28) tem um JMP para a interrupção do barramento. É o mesmo que o `Barramento::inicializa()` confere no chip. | arduino-cli e os núcleos (veja o começo do arquivo); sem eles, é pulado |

Rodar, na pasta da biblioteca:

```
python ferramentas/teste_barramento/teste_tempo_bits.py
python ferramentas/teste_barramento/teste_vetor_usart1.py
```

Mexeu no assembly do envio? Rode o `teste_tempo_bits.py`. Mexeu na tabela de vetores, na versão
do compilador ou em outra biblioteca que use interrupções? Rode o `teste_vetor_usart1.py`.
